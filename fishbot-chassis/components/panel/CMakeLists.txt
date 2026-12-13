idf_component_register(
    SRCS "panel.c" "render.c" "ssd1306.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "${FB_GENERATED_DIR}"
    REQUIRES common
    PRIV_REQUIRES board esp_timer freertos log
)
