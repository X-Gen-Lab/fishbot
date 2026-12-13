idf_component_register(
    SRCS "sensing.c" "sensors.c" "sonar.c" "battery.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "${FB_GENERATED_DIR}"
    REQUIRES common
    PRIV_REQUIRES board esp_driver_gpio esp_driver_rmt esp_adc
                  esp_rom esp_timer freertos
)
