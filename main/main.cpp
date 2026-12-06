// XIAO VO: semi-direct planar visual odometry on an ESP32-S3 camera board (Seeed XIAO ESP32-S3 Sense).
//
//   camera (QVGA gray) -> 2x2 bin (160x120) -> PlanarVo -> VISION_POSITION_ESTIMATE -> FC (UART)
//                                                   ^
//                         FC ATTITUDE + DISTANCE_SENSOR (UART)
//
// Core 1 runs camera + VO, core 0 runs the MAVLink receiver and Wi-Fi.
#include <cmath>
#include <cstdio>
#include <cstring>

#include "driver/uart.h"
#include "esp_camera.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "mavlink_lite/mavlink_lite.h"
#include "nvs_flash.h"
#include "debug_link.h"
#include "planar_vo/planar_vo.h"

static const char* TAG = "xiao_vo";

namespace {

// ------------------------------------------------------------------ camera pins (menuconfig: Camera board)

#if CONFIG_VO_BOARD_XIAO_S3_SENSE
constexpr int CAM_PIN_PWDN = -1, CAM_PIN_RESET = -1, CAM_PIN_XCLK = 10, CAM_PIN_SIOD = 40, CAM_PIN_SIOC = 39;
constexpr int CAM_PIN_D7 = 48, CAM_PIN_D6 = 11, CAM_PIN_D5 = 12, CAM_PIN_D4 = 14, CAM_PIN_D3 = 16, CAM_PIN_D2 = 18,
              CAM_PIN_D1 = 17, CAM_PIN_D0 = 15;
constexpr int CAM_PIN_VSYNC = 38, CAM_PIN_HREF = 47, CAM_PIN_PCLK = 13;
#elif CONFIG_VO_BOARD_ESP32S3_EYE
constexpr int CAM_PIN_PWDN = -1, CAM_PIN_RESET = -1, CAM_PIN_XCLK = 15, CAM_PIN_SIOD = 4, CAM_PIN_SIOC = 5;
constexpr int CAM_PIN_D7 = 16, CAM_PIN_D6 = 17, CAM_PIN_D5 = 18, CAM_PIN_D4 = 12, CAM_PIN_D3 = 10, CAM_PIN_D2 = 8,
              CAM_PIN_D1 = 9, CAM_PIN_D0 = 11;
constexpr int CAM_PIN_VSYNC = 6, CAM_PIN_HREF = 7, CAM_PIN_PCLK = 13;
#else
constexpr int CAM_PIN_PWDN = CONFIG_VO_CAM_PIN_PWDN, CAM_PIN_RESET = CONFIG_VO_CAM_PIN_RESET,
              CAM_PIN_XCLK = CONFIG_VO_CAM_PIN_XCLK, CAM_PIN_SIOD = CONFIG_VO_CAM_PIN_SIOD,
              CAM_PIN_SIOC = CONFIG_VO_CAM_PIN_SIOC;
constexpr int CAM_PIN_D7 = CONFIG_VO_CAM_PIN_D7, CAM_PIN_D6 = CONFIG_VO_CAM_PIN_D6, CAM_PIN_D5 = CONFIG_VO_CAM_PIN_D5,
              CAM_PIN_D4 = CONFIG_VO_CAM_PIN_D4, CAM_PIN_D3 = CONFIG_VO_CAM_PIN_D3, CAM_PIN_D2 = CONFIG_VO_CAM_PIN_D2,
              CAM_PIN_D1 = CONFIG_VO_CAM_PIN_D1, CAM_PIN_D0 = CONFIG_VO_CAM_PIN_D0;
constexpr int CAM_PIN_VSYNC = CONFIG_VO_CAM_PIN_VSYNC, CAM_PIN_HREF = CONFIG_VO_CAM_PIN_HREF,
              CAM_PIN_PCLK = CONFIG_VO_CAM_PIN_PCLK;
#endif

constexpr int CAPTURE_W = 320, CAPTURE_H = 240;  // FRAMESIZE_QVGA
constexpr uart_port_t FC_UART = UART_NUM_1;

// ------------------------------------------------------------------ shared FC state

struct FcState {
    int64_t attUs = 0;  // esp_timer time of the last ATTITUDE
    float roll = 0, pitch = 0, yaw = 0;
    int64_t distUs = 0;
    float distM = 0;
    bool distValid = false;
    uint8_t fcSys = 0;  // 0 until a HEARTBEAT from the autopilot arrives
    uint32_t attCount = 0, distCount = 0;
};

portMUX_TYPE g_fcLock = portMUX_INITIALIZER_UNLOCKED;
FcState g_fc;

portMUX_TYPE g_seqLock = portMUX_INITIALIZER_UNLOCKED;
uint8_t g_seq = 0;

void sendFrame(const uint8_t* buf, size_t len) { uart_write_bytes(FC_UART, buf, len); }

uint8_t nextSeq() {
    // Encoders bump a local copy; the shared counter is advanced once per frame under the lock.
    taskENTER_CRITICAL(&g_seqLock);
    const uint8_t s = g_seq++;
    taskEXIT_CRITICAL(&g_seqLock);
    return s;
}

// ------------------------------------------------------------------ camera

esp_err_t initCamera() {
    camera_config_t c = {};
    c.pin_pwdn = CAM_PIN_PWDN;
    c.pin_reset = CAM_PIN_RESET;
    c.pin_xclk = CAM_PIN_XCLK;
    c.pin_sccb_sda = CAM_PIN_SIOD;
    c.pin_sccb_scl = CAM_PIN_SIOC;
    c.pin_d7 = CAM_PIN_D7;
    c.pin_d6 = CAM_PIN_D6;
    c.pin_d5 = CAM_PIN_D5;
    c.pin_d4 = CAM_PIN_D4;
    c.pin_d3 = CAM_PIN_D3;
    c.pin_d2 = CAM_PIN_D2;
    c.pin_d1 = CAM_PIN_D1;
    c.pin_d0 = CAM_PIN_D0;
    c.pin_vsync = CAM_PIN_VSYNC;
    c.pin_href = CAM_PIN_HREF;
    c.pin_pclk = CAM_PIN_PCLK;
    c.xclk_freq_hz = 20000000;
    c.ledc_timer = LEDC_TIMER_0;
    c.ledc_channel = LEDC_CHANNEL_0;
    c.pixel_format = PIXFORMAT_GRAYSCALE;
    c.frame_size = FRAMESIZE_QVGA;
    c.jpeg_quality = 12;
    c.fb_count = 2;
    c.fb_location = CAMERA_FB_IN_PSRAM;
    c.grab_mode = CAMERA_GRAB_LATEST;  // always process the newest frame, never a queue
    esp_err_t err = esp_camera_init(&c);
    if (err != ESP_OK) return err;
    sensor_t* s = esp_camera_sensor_get();
    ESP_LOGI(TAG, "camera PID 0x%x", s->id.PID);
    // Short exposure against motion blur; the VO estimates a global brightness offset per frame.
    s->set_exposure_ctrl(s, 1);
    s->set_gain_ctrl(s, 1);
    s->set_whitebal(s, 0);
    s->set_lenc(s, 1);
    return ESP_OK;
}

// ------------------------------------------------------------------ MAVLink receive (core 0)

void mavlinkRxTask(void*) {
    mavlite::Parser parser;
    mavlite::Frame f;
    uint8_t buf[256];
    int64_t lastRequestUs = 0;
    for (;;) {
        const int n = uart_read_bytes(FC_UART, buf, sizeof(buf), pdMS_TO_TICKS(20));
        const int64_t now = esp_timer_get_time();
        for (int i = 0; i < n; ++i) {
            if (!parser.push(buf[i], f)) continue;
            mavlite::Attitude a;
            mavlite::DistanceSensor d;
            if (mavlite::decodeAttitude(f, a)) {
                taskENTER_CRITICAL(&g_fcLock);
                g_fc.attUs = now;
                g_fc.roll = a.roll;
                g_fc.pitch = a.pitch;
                g_fc.yaw = a.yaw;
                ++g_fc.attCount;
                taskEXIT_CRITICAL(&g_fcLock);
            } else if (mavlite::decodeDistanceSensor(f, d)) {
                if (d.orientation != 25) continue;  // MAV_SENSOR_ROTATION_PITCH_270 = pointing down
                taskENTER_CRITICAL(&g_fcLock);
                g_fc.distUs = now;
                g_fc.distM = d.currentCm / 100.f;
                g_fc.distValid = d.currentCm >= d.minCm && d.currentCm <= d.maxCm;
                ++g_fc.distCount;
                taskEXIT_CRITICAL(&g_fcLock);
            } else if (f.msgId == mavlite::MSG_HEARTBEAT && f.compId == 1) {
                const uint8_t autopilot = f.payload[5];
                if (autopilot != 8 /* MAV_AUTOPILOT_INVALID: a GCS or companion */) {
                    taskENTER_CRITICAL(&g_fcLock);
                    g_fc.fcSys = f.sysId;
                    taskEXIT_CRITICAL(&g_fcLock);
                }
            }
        }

        // Ask the FC for the streams we need until they arrive (also covers FC reboots).
        FcState s;
        taskENTER_CRITICAL(&g_fcLock);
        s = g_fc;
        taskEXIT_CRITICAL(&g_fcLock);
        if (s.fcSys && now - lastRequestUs > 3000000 && (now - s.attUs > 500000 || now - s.distUs > 1000000)) {
            lastRequestUs = now;
            uint8_t out[64];
            uint8_t seq = nextSeq();
            sendFrame(out, mavlite::encodeSetMessageInterval(CONFIG_VO_MAV_SYSID, CONFIG_VO_MAV_COMPID, seq, s.fcSys, 1,
                                                             mavlite::MSG_ATTITUDE, 50.f, out));
            seq = nextSeq();
            sendFrame(out, mavlite::encodeSetMessageInterval(CONFIG_VO_MAV_SYSID, CONFIG_VO_MAV_COMPID, seq, s.fcSys, 1,
                                                             mavlite::MSG_DISTANCE_SENSOR, 20.f, out));
            ESP_LOGI(TAG, "requested ATTITUDE/DISTANCE_SENSOR streams from sys %u", s.fcSys);
        }
    }
}

void initUart() {
    uart_config_t cfg = {};
    cfg.baud_rate = CONFIG_VO_UART_BAUD;
    cfg.data_bits = UART_DATA_8_BITS;
    cfg.parity = UART_PARITY_DISABLE;
    cfg.stop_bits = UART_STOP_BITS_1;
    cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_DEFAULT;
    ESP_ERROR_CHECK(uart_driver_install(FC_UART, 4096, 2048, 0, nullptr, 0));
    ESP_ERROR_CHECK(uart_param_config(FC_UART, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(FC_UART, CONFIG_VO_UART_TX_GPIO, CONFIG_VO_UART_RX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

// ------------------------------------------------------------------ Wi-Fi debug

int g_udpSock = -1;
sockaddr_in g_udpDst = {};

void initWifiDebug() {
#if CONFIG_VO_WIFI_DEBUG
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    wifi_config_t ap = {};
    std::strncpy(reinterpret_cast<char*>(ap.ap.ssid), CONFIG_VO_WIFI_SSID, sizeof(ap.ap.ssid));
    std::strncpy(reinterpret_cast<char*>(ap.ap.password), CONFIG_VO_WIFI_PASSWORD, sizeof(ap.ap.password));
    ap.ap.ssid_len = std::strlen(CONFIG_VO_WIFI_SSID);
    ap.ap.channel = CONFIG_VO_WIFI_CHANNEL;
    ap.ap.max_connection = 2;
    ap.ap.authmode = std::strlen(CONFIG_VO_WIFI_PASSWORD) >= 8 ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
    ESP_ERROR_CHECK(esp_wifi_start());

    g_udpSock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    int yes = 1;
    setsockopt(g_udpSock, SOL_SOCKET, SO_BROADCAST, &yes, sizeof(yes));
    g_udpDst.sin_family = AF_INET;
    g_udpDst.sin_port = htons(CONFIG_VO_UDP_PORT);
    g_udpDst.sin_addr.s_addr = inet_addr("192.168.4.255");
    ESP_LOGI(TAG, "debug AP '%s' up, CSV on udp/%d", CONFIG_VO_WIFI_SSID, CONFIG_VO_UDP_PORT);
#endif
}

void sendDebug(const char* line, int len) {
    if (g_udpSock >= 0) sendto(g_udpSock, line, len, 0, reinterpret_cast<sockaddr*>(&g_udpDst), sizeof(g_udpDst));
}

// ------------------------------------------------------------------ VO loop (core 1)

void voTask(void*) {
    const pvo::CameraModel capture =
        pvo::CameraModel::fromFov(CAPTURE_W, CAPTURE_H, CONFIG_VO_CAMERA_FOV_DIAG_DEG, true,
#if CONFIG_VO_CAMERA_FISHEYE
                                  true
#else
                                  false
#endif
        );
    pvo::Config cfg;
    cfg.cameraTiltDeg = CONFIG_VO_CAMERA_TILT_DEG;
    cfg.cameraRotationDeg = CONFIG_VO_CAMERA_ROTATION_DEG;
    cfg.initialHeightM = CONFIG_VO_DEFAULT_HEIGHT_CM / 100.f;
    // A tilted camera sees walls at the top of the image; skip that band (only when the top is "far").
    cfg.floorRoiTopFrac = CONFIG_VO_CAMERA_TILT_DEG < 70 && CONFIG_VO_CAMERA_ROTATION_DEG == 0 ? 0.15f : 0.f;
    static pvo::PlanarVo vo(capture.scaled(0.5f), cfg);
    static pvo::Image binned;
    uint32_t frameId = 0;

    int64_t lastHeartbeatUs = 0, statWindowUs = esp_timer_get_time();
    int frames = 0, okFrames = 0;
    int64_t voUsSum = 0;
    uint8_t out[300];
    char line[160];

    for (;;) {
        camera_fb_t* fb = esp_camera_fb_get();
        if (!fb) {
            ESP_LOGW(TAG, "camera frame timeout");
            continue;
        }
        const int64_t captureUs = esp_timer_get_time();  // ~end of readout; FC VISO_DELAY_MS covers the rest
        pvo::downsample2x(fb->buf, fb->width, fb->height, fb->width, binned);
        esp_camera_fb_return(fb);

        FcState s;
        taskENTER_CRITICAL(&g_fcLock);
        s = g_fc;
        taskEXIT_CRITICAL(&g_fcLock);
        pvo::Attitude att;
        att.valid = s.attUs > 0 && captureUs - s.attUs < 100000;
        att.rollRad = s.roll;
        att.pitchRad = s.pitch;
        att.yawRad = s.yaw;
        float height = -1;
        if (s.distValid && captureUs - s.distUs < 300000) {
            height = att.valid ? s.distM * std::cos(s.roll) * std::cos(s.pitch) : s.distM;
        }

        const int64_t t0 = esp_timer_get_time();
        if (dbglink::takeResetRequest()) vo.reset();
        const pvo::Result r = vo.process(binned.px.data(), binned.w, height, att);
        const int64_t voUs = esp_timer_get_time() - t0;
        ++frames;
        okFrames += r.ok;
        voUsSum += voUs;
        ++frameId;

        if (dbglink::Snapshot* snap = dbglink::acquire()) {
            snap->frame = frameId;
            snap->timeMs = static_cast<uint32_t>(captureUs / 1000);
            snap->r = r;
            snap->attValid = att.valid;
            snap->distValid = height > 0;
            snap->voUs = static_cast<uint32_t>(voUs);
            snap->w = static_cast<uint16_t>(binned.w);
            snap->h = static_cast<uint16_t>(binned.h);
            snap->nFeat = vo.debugFeatures(snap->feats, dbglink::kMaxFeatures);
            std::memcpy(snap->img, binned.px.data(), static_cast<size_t>(binned.w) * binned.h);
            dbglink::commit();
        }

        // Mission frame (x fwd, y left at start) -> local NED aligned with the FC's yaw at start.
        const float y0 = vo.startYawNed();
        const float north = r.xM * std::cos(y0) + r.yM * std::sin(y0);
        const float east = r.xM * std::sin(y0) - r.yM * std::cos(y0);
        const float yawNed = pvo::wrapPi(y0 - r.yawRad);
        if (r.ok && att.valid) {
            uint8_t seq = nextSeq();
            sendFrame(out, mavlite::encodeVisionPositionEstimate(CONFIG_VO_MAV_SYSID, CONFIG_VO_MAV_COMPID, seq, captureUs,
                                                                 north, east, -r.heightM, att.rollRad, att.pitchRad,
                                                                 yawNed, r.resetCounter, out));
        }
        if (captureUs - lastHeartbeatUs > 1000000) {
            lastHeartbeatUs = captureUs;
            uint8_t seq = nextSeq();
            sendFrame(out, mavlite::encodeHeartbeat(CONFIG_VO_MAV_SYSID, CONFIG_VO_MAV_COMPID, seq,
                                                    18 /* MAV_TYPE_ONBOARD_CONTROLLER */, out));
        }

        const int len = std::snprintf(line, sizeof(line), "%lld,%d,%.3f,%.3f,%.3f,%.1f,%d,%.1f,%d,%lld\n",
                                      static_cast<long long>(captureUs / 1000), r.ok ? 1 : 0, r.xM, r.yM, r.heightM,
                                      pvo::rad2deg(r.yawRad), r.patches, r.meanAbsResidual, r.newKeyframe ? 1 : 0,
                                      static_cast<long long>(voUs));
        sendDebug(line, len);

        if (captureUs - statWindowUs > 2000000) {
            const float secs = (captureUs - statWindowUs) / 1e6f;
            ESP_LOGI(TAG, "%.1f fps, VO %.1f ms, ok %d%% | x %.2f y %.2f h %.2f yaw %.1f | patches %d res %.1f | FC att %s dist %s",
                     frames / secs, voUsSum / 1000.f / frames, 100 * okFrames / frames, r.xM, r.yM, r.heightM,
                     pvo::rad2deg(r.yawRad), r.patches, r.meanAbsResidual, att.valid ? "ok" : "--", height > 0 ? "ok" : "--");
            statWindowUs = captureUs;
            frames = okFrames = 0;
            voUsSum = 0;
        }
    }
}

}  // namespace

extern "C" void app_main(void) {
    ESP_LOGI(TAG, "camera tilt %d deg, rotation %d deg, FOV %d deg%s, default height %d cm, FC UART tx %d rx %d @ %d",
             CONFIG_VO_CAMERA_TILT_DEG, CONFIG_VO_CAMERA_ROTATION_DEG, CONFIG_VO_CAMERA_FOV_DIAG_DEG,
#if CONFIG_VO_CAMERA_FISHEYE
             " fisheye",
#else
             "",
#endif
             CONFIG_VO_DEFAULT_HEIGHT_CM, CONFIG_VO_UART_TX_GPIO, CONFIG_VO_UART_RX_GPIO, CONFIG_VO_UART_BAUD);
    ESP_ERROR_CHECK(initCamera());
    initUart();
    initWifiDebug();
#ifdef CONFIG_VO_WIFI_DEBUG
    dbglink::start(true);
#else
    dbglink::start(false);
#endif
    xTaskCreatePinnedToCore(mavlinkRxTask, "mav_rx", 4096, nullptr, 5, nullptr, 0);
    xTaskCreatePinnedToCore(voTask, "vo", 16384, nullptr, 6, nullptr, 1);
}
