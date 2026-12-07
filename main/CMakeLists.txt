idf_component_register(SRCS "main.c" "rx_led.c" INCLUDE_DIRS "."
    REQUIRES driver esp_driver_gpio esp_driver_rmt esp_hal_usb)

target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-error=cpp)