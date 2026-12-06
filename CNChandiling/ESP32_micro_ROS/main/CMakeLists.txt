idf_component_register(SRCS "main.c" "painter_motors.c" "usb_transport.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES esp_driver_gpio esp_driver_ledc esp_driver_usb_serial_jtag esp_timer nvs_flash)
