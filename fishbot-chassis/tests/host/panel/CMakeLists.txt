set(panel_src "${CMAKE_CURRENT_LIST_DIR}/../../../components/panel")

add_library(panel_host STATIC "${panel_src}/panel.c" "${panel_src}/render.c")
target_include_directories(panel_host PUBLIC "${panel_src}/include")
target_link_libraries(panel_host PUBLIC common PRIVATE m)

add_executable(panel_test panel_test.c)
target_link_libraries(panel_test PRIVATE panel_host)
add_test(NAME panel.behavior COMMAND panel_test)

find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_executable(panel_preview preview.c)
target_link_libraries(panel_preview PRIVATE panel_host)
add_test(
    NAME panel.frames
    COMMAND
        "${Python3_EXECUTABLE}"
        "${CMAKE_CURRENT_LIST_DIR}/../../../tools/preview.py"
        "${CMAKE_BINARY_DIR}/preview" --exe "$<TARGET_FILE:panel_preview>"
)
set_tests_properties(panel.behavior panel.frames PROPERTIES LABELS host)
