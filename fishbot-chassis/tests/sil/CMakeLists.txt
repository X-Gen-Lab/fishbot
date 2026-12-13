add_custom_command(
    OUTPUT model.h
    COMMAND
        "${PYTHON}" -B "${CMAKE_CURRENT_SOURCE_DIR}/model.py"
        "${CMAKE_CURRENT_BINARY_DIR}/model.h"
    DEPENDS
        model.py
        model.json
        ../../config/chassis.json
        ../../tools/configure.py
    VERBATIM
)

add_library(plant STATIC plant.c model.h)
target_include_directories(
    plant
    PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}"
    PRIVATE "${CMAKE_CURRENT_BINARY_DIR}"
)
target_link_libraries(plant PUBLIC control sensing PRIVATE fb_config)
add_executable(simulator runner.c)
target_link_libraries(simulator PRIVATE plant)

add_test(
    NAME sil.model
    COMMAND "${PYTHON}" -B "${CMAKE_CURRENT_SOURCE_DIR}/model.py" --check
)
add_executable(loaded_test ../host/control/loaded_test.c)
target_link_libraries(loaded_test PRIVATE plant)
add_test(NAME sil.loaded COMMAND loaded_test)
add_executable(plant_test plant_test.c)
target_link_libraries(plant_test PRIVATE plant)
add_test(NAME sil.plant COMMAND plant_test)

add_test(
    NAME sil.scenarios
    COMMAND
        "${PYTHON}" -B "${CMAKE_CURRENT_SOURCE_DIR}/run.py"
        "$<TARGET_FILE:simulator>" "${CMAKE_BINARY_DIR}/sil/traces"
)
add_test(
    NAME sil.low_speed
    COMMAND
        "${PYTHON}" -B "${CMAKE_CURRENT_SOURCE_DIR}/../host/low_speed.py"
        "$<TARGET_FILE:simulator>"
)
set_tests_properties(
    sil.model
    sil.loaded
    sil.plant
    sil.scenarios
    sil.low_speed
    PROPERTIES LABELS sil TIMEOUT 300
)
