cmake_minimum_required(VERSION 3.22)
project(fishbot_tests LANGUAGES C CXX)
enable_testing()
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(PYTHON "${Python3_EXECUTABLE}")
include(../../tools/configure.cmake)
set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
option(FB_SANITIZE "Run ASan and UBSan" ON)
add_compile_options(
    -Wall
    -Wextra
    -Werror
    -pedantic
    -UNDEBUG
)
if(FB_SANITIZE)
    add_compile_options(
        -fsanitize=address,undefined
        -fno-sanitize-recover=all
        -fno-omit-frame-pointer
        -fno-pie
    )
    add_link_options(-fsanitize=address,undefined -no-pie)
endif()

set(src "${FB_ROOT}/components")
add_library(common INTERFACE)
target_include_directories(common INTERFACE "${src}/common/include")
add_library(fb_config INTERFACE)
target_include_directories(fb_config INTERFACE "${FB_GENERATED_DIR}")

add_library(motion STATIC "${src}/motion/motion.c")
add_library(sensing STATIC "${src}/sensing/sensing.c")
add_library(
    control
    STATIC
    "${src}/control/control.c"
    "${src}/control/estimate.c"
)
foreach(lib motion sensing control)
    target_include_directories(${lib} PUBLIC "${src}/${lib}/include")
    target_link_libraries(${lib} PUBLIC common m)
endforeach()
target_link_libraries(control PUBLIC motion)

add_subdirectory(motion)
add_subdirectory(control)
add_subdirectory(panel)
add_subdirectory(../sil sil)
add_subdirectory(../mocks/drive mocks/drive)
add_subdirectory(../mocks/chassis mocks/chassis)
add_subdirectory(../mocks/sensing mocks/sensing)
add_test(
    NAME config
    COMMAND "${PYTHON}" -B "${CMAKE_CURRENT_SOURCE_DIR}/config_test.py"
)
add_test(
    NAME acceptance
    COMMAND "${PYTHON}" -B "${FB_ROOT}/tests/acceptance/check_bench.py"
)
set_tests_properties(config acceptance PROPERTIES LABELS host)

add_executable(command_test command_test.c "${src}/chassis/command.c")
target_include_directories(command_test PRIVATE "${src}/chassis")
add_test(NAME command.decode COMMAND command_test)
add_test(
    NAME station.host
    COMMAND "${PYTHON}" -B "${CMAKE_CURRENT_SOURCE_DIR}/station_test.py"
)
set_tests_properties(
    command.decode
    station.host
    PROPERTIES LABELS host TIMEOUT 90
)

set(accept "${FB_ROOT}/tests/acceptance")
foreach(test odometry motion_matrix)
    add_test(
        NAME commissioning.${test}
        COMMAND "${PYTHON}" -B "${accept}/check_${test}.py"
    )
    set_tests_properties(
        commissioning.${test}
        PROPERTIES LABELS host TIMEOUT 90
    )
endforeach()
add_test(
    NAME commissioning.imu_capture
    COMMAND "${PYTHON}" -B "${accept}/calibration/test_imu_capture.py"
)
set_tests_properties(
    commissioning.imu_capture
    PROPERTIES LABELS host TIMEOUT 90
)
find_program(FB_NODE NAMES node node.exe)
if(FB_NODE)
    foreach(test direction position)
        add_test(
            NAME station.${test}
            COMMAND "${FB_NODE}" "station_${test}_test.js"
            WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
        )
        set_tests_properties(station.${test} PROPERTIES LABELS host TIMEOUT 90)
    endforeach()
else()
    message(STATUS "Install Node.js 18+ to run the station UI tests")
endif()
add_executable(
    encoder_test
    "${accept}/telemetry/encoder_test.c"
    "${src}/chassis/telemetry.c"
)
target_include_directories(encoder_test PRIVATE "${src}/chassis")
target_link_libraries(encoder_test PRIVATE common m)
add_test(NAME telemetry.encoder COMMAND encoder_test)
add_test(
    NAME telemetry.vectors
    COMMAND
        "${PYTHON}" -B "${accept}/telemetry/check_vectors.py"
        "$<TARGET_FILE:encoder_test>"
)
add_test(
    NAME telemetry.e2e
    COMMAND
        "${PYTHON}" -B "${accept}/telemetry/test_e2e.py"
        "$<TARGET_FILE:startup_test>"
)
foreach(test protocol capture analysis session)
    add_test(
        NAME telemetry.${test}
        COMMAND "${PYTHON}" -B "${accept}/telemetry/test_${test}.py"
    )
    set_tests_properties(telemetry.${test} PROPERTIES LABELS host TIMEOUT 90)
endforeach()
add_test(
    NAME commissioning.calibration
    COMMAND "${PYTHON}" -B "${accept}/calibration/test_calibration.py"
)
add_test(
    NAME commissioning.hardware
    COMMAND "${PYTHON}" -B "${accept}/hardware/check_hardware.py"
)
set_tests_properties(
    telemetry.encoder
    telemetry.vectors
    commissioning.calibration
    commissioning.hardware
    PROPERTIES LABELS host TIMEOUT 90
)
set_tests_properties(telemetry.e2e PROPERTIES LABELS mock TIMEOUT 90)
