idf_component_register(
    SRCS "board.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "${FB_GENERATED_DIR}"
    REQUIRES common
    PRIV_REQUIRES esp_driver_gpio esp_driver_i2c
    REQUIRED_IDF_TARGETS esp32s3
)
