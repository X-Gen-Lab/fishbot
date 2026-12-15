idf_component_register(
    SRCS "chassis.c" "control_loop.c" "mailbox.c" "mapping.c" "snapshot.c"
         "events.c" "telemetry.c" "diagnostics.c" "command.c" "serial.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "." "${FB_GENERATED_DIR}"
    REQUIRES common
    PRIV_REQUIRES board drive sensing control motion panel freertos esp_timer
                  esp_system esp_app_format heap log esp_hw_support mbedtls
                  esp_driver_uart
)
