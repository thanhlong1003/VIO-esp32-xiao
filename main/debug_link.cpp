#include "debug_link.h"

#include <atomic>
#include <cstring>

#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"

namespace dbglink {

namespace {

const char* TAG = "dbglink";
constexpr int kUdpPort = 14601;
constexpr int kChunk = 1200;  // image bytes per packet (fits one Wi-Fi frame, no IP fragmentation)

Snapshot g_snap;
std::atomic<bool> g_busy{false};
std::atomic<bool> g_reset{false};
TaskHandle_t g_task = nullptr;
int g_sock = -1;
sockaddr_in g_peer = {};
int64_t g_peerUs = 0;

uint16_t crc16(const uint8_t* p, size_t n) {
    uint16_t crc = 0xffff;
    for (size_t i = 0; i < n; ++i) {
        uint8_t t = p[i] ^ static_cast<uint8_t>(crc & 0xff);
        t ^= static_cast<uint8_t>(t << 4);
        crc = static_cast<uint16_t>((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4));
    }
    return crc;
}

template <typename T>
void put(uint8_t* p, size_t& o, T v) {
    std::memcpy(p + o, &v, sizeof(T));
    o += sizeof(T);
}

void emit(uint8_t type, const uint8_t* payload, size_t len) {
    static uint8_t pkt[8 + kChunk + 16];
    size_t o = 0;
    pkt[o++] = 0xA5;
    pkt[o++] = 0x5A;
    pkt[o++] = 'X';
    pkt[o++] = 'V';
    pkt[o++] = type;
    put<uint16_t>(pkt, o, static_cast<uint16_t>(len));
    std::memcpy(pkt + o, payload, len);
    o += len;
    put<uint16_t>(pkt, o, crc16(pkt + 4, 3 + len));
    // All-or-nothing into the USB ring buffer; dropped when no host is draining it.
    usb_serial_jtag_write_bytes(pkt, o, pdMS_TO_TICKS(20));
    if (g_sock >= 0 && g_peerUs && esp_timer_get_time() - g_peerUs < 5000000) {
        sendto(g_sock, pkt, o, 0, reinterpret_cast<sockaddr*>(&g_peer), sizeof(g_peer));
    }
}

void handleCommand(const char* buf, int n, const sockaddr_in* from) {
    for (int i = 0; i + 5 <= n; ++i) {
        if (std::memcmp(buf + i, "XVRST", 5) == 0) {
            g_reset = true;
            ESP_LOGI(TAG, "VO reset requested by viewer");
        } else if (std::memcmp(buf + i, "XVSUB", 5) == 0 && from) {
            if (g_peer.sin_addr.s_addr != from->sin_addr.s_addr || g_peer.sin_port != from->sin_port)
                ESP_LOGI(TAG, "UDP viewer at %s:%d", inet_ntoa(from->sin_addr), ntohs(from->sin_port));
            g_peer = *from;
            g_peerUs = esp_timer_get_time();
        }
    }
}

void pollCommands() {
    char buf[64];
    const int n = usb_serial_jtag_read_bytes(buf, sizeof(buf), 0);
    if (n > 0) handleCommand(buf, n, nullptr);
    if (g_sock >= 0) {
        sockaddr_in from = {};
        socklen_t fl = sizeof(from);
        const int m = recvfrom(g_sock, buf, sizeof(buf), MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&from), &fl);
        if (m > 0) handleCommand(buf, m, &from);
    }
}

void sendSnapshot(const Snapshot& s) {
    static uint8_t p[64 + kMaxFeatures * 5];
    size_t o = 0;
    put<uint32_t>(p, o, s.frame);
    put<uint32_t>(p, o, s.timeMs);
    put<uint8_t>(p, o, s.r.ok ? 1 : 0);
    put<uint8_t>(p, o, s.r.newKeyframe ? 1 : 0);
    put<uint8_t>(p, o, s.r.resetCounter);
    put<uint8_t>(p, o, static_cast<uint8_t>((s.attValid ? 1 : 0) | (s.distValid ? 2 : 0) | (s.r.recovered ? 4 : 0) |
                                            (s.r.mapHit ? 8 : 0) | ((s.r.mapSize > 15 ? 15 : s.r.mapSize) << 4)));
    put<float>(p, o, s.r.xM);
    put<float>(p, o, s.r.yM);
    put<float>(p, o, s.r.heightM);
    put<float>(p, o, s.r.yawRad);
    put<float>(p, o, s.r.meanAbsResidual);
    put<uint32_t>(p, o, s.voUs);
    put<uint16_t>(p, o, static_cast<uint16_t>(s.r.patches));
    put<uint16_t>(p, o, s.w);
    put<uint16_t>(p, o, s.h);
    put<uint16_t>(p, o, static_cast<uint16_t>(s.nFeat));
    for (int i = 0; i < s.nFeat; ++i) {
        const float u = s.feats[i].u < 0 ? 0 : s.feats[i].u, v = s.feats[i].v < 0 ? 0 : s.feats[i].v;
        put<uint16_t>(p, o, static_cast<uint16_t>(u * 8 > 65535 ? 65535 : u * 8));
        put<uint16_t>(p, o, static_cast<uint16_t>(v * 8 > 65535 ? 65535 : v * 8));
        put<uint8_t>(p, o, s.feats[i].state);
    }
    emit(1, p, o);

    static uint8_t c[8 + kChunk];
    const uint32_t total = static_cast<uint32_t>(s.w) * s.h;
    for (uint32_t off = 0; off < total; off += kChunk) {
        const uint32_t n = total - off < kChunk ? total - off : kChunk;
        size_t q = 0;
        put<uint32_t>(c, q, s.frame);
        put<uint32_t>(c, q, off);
        std::memcpy(c + q, s.img + off, n);
        emit(2, c, q + n);
    }
}

void senderTask(void*) {
    for (;;) {
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50))) {
            sendSnapshot(g_snap);
            g_busy = false;
        }
        pollCommands();
    }
}

}  // namespace

void start(bool udp) {
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    cfg.tx_buffer_size = 8192;
    cfg.rx_buffer_size = 512;
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&cfg));
    usb_serial_jtag_vfs_use_driver();  // logs now go through the same driver: no byte interleaving

    if (udp) {
        g_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        sockaddr_in addr = {};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(kUdpPort);
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
        if (bind(g_sock, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
            ESP_LOGW(TAG, "UDP bind failed, viewer over USB only");
            close(g_sock);
            g_sock = -1;
        }
    }
    xTaskCreatePinnedToCore(senderTask, "dbglink", 4096, nullptr, 3, &g_task, 0);
}

Snapshot* acquire() {
    if (!g_task || g_busy.load()) return nullptr;
    return &g_snap;
}

void commit() {
    g_busy = true;
    xTaskNotifyGive(g_task);
}

bool takeResetRequest() { return g_reset.exchange(false); }

}  // namespace dbglink
