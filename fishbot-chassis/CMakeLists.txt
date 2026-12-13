cmake_minimum_required(VERSION 3.22)
set(PROJECT_VER "1.0.0")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
set_property(
    DIRECTORY
    APPEND
    PROPERTY
        CMAKE_CONFIGURE_DEPENDS
            tools/sdk.lock.json
            tools/idf-python.lock
            tools/sdk.py
            sdkconfig.defaults
            sdkconfig.defaults.esp32s3
)
execute_process(
    COMMAND "${PYTHON}" "${CMAKE_CURRENT_SOURCE_DIR}/tools/sdk.py"
    COMMAND_ERROR_IS_FATAL ANY
)
include(tools/configure.cmake)
project(fishbot_chassis)
if(NOT IDF_TARGET STREQUAL "esp32s3")
    message(FATAL_ERROR "FishBot V2 requires idf.py set-target esp32s3")
endif()
