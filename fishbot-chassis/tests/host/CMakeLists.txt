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
