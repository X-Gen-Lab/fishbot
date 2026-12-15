set(chassis "${FB_ROOT}/components/chassis")
add_executable(mapping_test mapping_test.c "${chassis}/mapping.c")
target_include_directories(mapping_test PRIVATE "${chassis}")
target_link_libraries(mapping_test PRIVATE control fb_config)
add_test(NAME chassis.mapping COMMAND mapping_test)
set_tests_properties(chassis.mapping PROPERTIES LABELS host)

find_package(Threads REQUIRED)
set(shims "${CMAKE_CURRENT_BINARY_DIR}/idf")
foreach(
    header
    IN
    ITEMS
        driver/uart
        esp_timer
        esp_task_wdt
        esp_heap_caps
        esp_app_desc
        esp_log
        esp_mac
        esp_random
        freertos/FreeRTOS
        freertos/task
        psa/crypto
)
    file(
        GENERATE OUTPUT
        "${shims}/${header}.h"
        CONTENT "#include \"mock_sdk.h\"\n"
    )
endforeach()
add_executable(
    serial_test
    serial_test.c
    "${chassis}/command.c"
    "${chassis}/serial.c"
    "${chassis}/mailbox.c"
    "${chassis}/events.c"
    "${chassis}/snapshot.c"
    "${chassis}/mapping.c"
)
target_include_directories(
    serial_test
    PRIVATE
        .
        "${shims}"
        "${chassis}"
        "${chassis}/include"
        "${FB_ROOT}/components/drive/include"
)
target_link_libraries(serial_test PRIVATE fb_config control Threads::Threads)
add_test(NAME chassis.serial COMMAND serial_test)
set_tests_properties(chassis.serial PROPERTIES LABELS mock TIMEOUT 15)

add_executable(
    startup_test
    startup_test.c
    diagnostics_test.c
    "${FB_ROOT}/main/main.c"
    "${chassis}/chassis.c"
    "${chassis}/control_loop.c"
    "${chassis}/diagnostics.c"
    "${chassis}/events.c"
    "${chassis}/snapshot.c"
    "${chassis}/telemetry.c"
    "${chassis}/mailbox.c"
    "${chassis}/mapping.c"
    "${FB_ROOT}/components/panel/ssd1306.c"
)
set_source_files_properties(
    "${chassis}/diagnostics.c"
    PROPERTIES COMPILE_DEFINITIONS fwrite=fb_test_write
)
target_include_directories(
    startup_test
    PRIVATE
        .
        "${shims}"
        "${chassis}"
        "${chassis}/include"
        "${FB_ROOT}/components/board/include"
        "${FB_ROOT}/components/drive/include"
        "${FB_ROOT}/components/sensing/include"
)
target_link_libraries(
    startup_test
    PRIVATE fb_config control sensing panel_host Threads::Threads
)
foreach(
    fault
    IN
    ITEMS
        none
        board
        drive
        close
        i2c
        gpio
        prepare
        sensors
        worker
        cleanup
        diagnostics
        combined
        board-close
        probe
        init
        transfer
        timer-create
        timer-start
        timer-delete
        skipped
        timeout
        delay
        wdt-add
        wdt-reset
        off
        retry
        partial
        cycle-saturated
        publish-late
        late-rewind
        copy-late
        copy-rewind
        watchdog-retry
        slow-sensors
        late-callback
        histogram
        event-ring
        event-domains
        sensor-events
        late-retry
        zero
        missing0
        missing1
        missing2
        missing3
        missing4
        stale
        backlog
        retries
        overflow
        wrap
        sensor
        slow-uart
        short-write
        rx-start
        missing-id
        hash-init
        hash-failed
)
    add_test(NAME chassis.${fault} COMMAND startup_test ${fault})
    set_tests_properties(chassis.${fault} PROPERTIES LABELS mock TIMEOUT 15)
endforeach()
foreach(
    test
    IN
    ITEMS mailbox session race renew withdraw emergency publish-overlap
)
    add_test(NAME chassis.${test} COMMAND startup_test ${test})
    set_tests_properties(chassis.${test} PROPERTIES LABELS host TIMEOUT 30)
endforeach()
