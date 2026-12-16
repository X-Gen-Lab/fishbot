add_executable(control_test control_test.c)
target_link_libraries(control_test PRIVATE control sensing fb_config)
add_executable(estimate_test estimate_test.c)
target_link_libraries(estimate_test PRIVATE control)
add_executable(replay_estimate replay_estimate.c)
target_link_libraries(replay_estimate PRIVATE control fb_config)
add_test(
    NAME control.fusion_replay
    COMMAND
        "${PYTHON}" -B "${FB_ROOT}/tests/acceptance/check_fusion_replay.py"
        "$<TARGET_FILE:replay_estimate>"
)
set_tests_properties(control.fusion_replay PROPERTIES LABELS host TIMEOUT 90)
add_executable(virtual_time_test virtual_time_test.cpp)
target_include_directories(virtual_time_test PRIVATE ../../sil)
target_link_libraries(virtual_time_test PRIVATE control)
foreach(name IN ITEMS control estimate virtual_time)
    add_test(NAME control.${name} COMMAND ${name}_test)
    set_tests_properties(control.${name} PROPERTIES LABELS host)
endforeach()
