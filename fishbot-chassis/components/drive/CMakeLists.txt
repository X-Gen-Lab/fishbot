idf_component_register(
    SRCS "drive.c" "observe.c" "permit.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "${FB_GENERATED_DIR}"
    REQUIRES common
    PRIV_REQUIRES
        board
        esp_driver_gpio
        esp_driver_mcpwm
        esp_driver_pcnt
        esp_timer
        esp_rom
    REQUIRED_IDF_TARGETS esp32s3
)

# IDF v6.1.1 PCNT accumulates into int in its ISR and in get_count().
# Specify two's-complement wrap in that component before reducing to uint32_t.
idf_component_get_property(pcnt_lib esp_driver_pcnt COMPONENT_LIB)
target_compile_options(${pcnt_lib} PRIVATE -fwrapv)
