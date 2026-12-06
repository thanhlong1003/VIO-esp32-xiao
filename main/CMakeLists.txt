idf_component_register(
    SRCS main.cpp debug_link.cpp
    INCLUDE_DIRS .
    REQUIRES esp_driver_usb_serial_jtag planar_vo mavlink_lite driver esp_timer esp_wifi esp_netif esp_event nvs_flash lwip
)
