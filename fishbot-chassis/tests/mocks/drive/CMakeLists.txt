set(components "${CMAKE_CURRENT_SOURCE_DIR}/../../../components")
set(shims "${CMAKE_CURRENT_BINARY_DIR}/idf")
foreach(
    header
    IN
    ITEMS
        driver/gpio
        driver/i2c_master
        driver/mcpwm_prelude
        driver/pulse_cnt
        esp_rom_sys
        esp_timer
        hal/mcpwm_ll
        hal/pcnt_ll
        sdkconfig
)
    file(
        GENERATE OUTPUT
        "${shims}/${header}.h"
        CONTENT "#include \"mock_idf.h\"\n"
    )
endforeach()

foreach(test IN ITEMS mock_drive mock_observe mock_off_events mock_off_limits)
    add_executable(
        ${test}
        "${test}.c"
        mock_idf.c
        "${components}/drive/permit.c"
    )
    if(test STREQUAL "mock_off_limits")
        # Include each source in a separate TU to seed its private count.
        target_sources(
            ${test}
            PRIVATE board_limits.c "${components}/drive/observe.c"
        )
        target_include_directories(${test} PRIVATE "${components}/board")
    else()
        target_sources(
            ${test}
            PRIVATE "${components}/board/board.c" "${components}/drive/drive.c"
        )
    endif()
    target_include_directories(
        ${test}
        PRIVATE
            .
            "${shims}"
            "${components}/board/include"
            "${components}/drive/include"
            "${components}/drive"
    )
    target_link_libraries(${test} PRIVATE common fb_config m)
    target_compile_options(${test} PRIVATE -UNDEBUG)
    add_test(NAME ${test} COMMAND ${test})
    set_tests_properties(${test} PROPERTIES LABELS mock)
endforeach()

# A second link checks the actual, non-configurable device interlock.
target_sources(mock_observe PRIVATE "${components}/drive/observe.c")

add_test(
    NAME mock_drive_negative
    COMMAND
        "${PYTHON}" -B "${CMAKE_CURRENT_SOURCE_DIR}/negative.py"
        "${CMAKE_C_COMPILER}" "${FB_GENERATED_DIR}" "${shims}"
)
set_tests_properties(mock_drive_negative PROPERTIES LABELS mock TIMEOUT 45)
