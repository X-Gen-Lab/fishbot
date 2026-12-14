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

add_custom_target(sil_model DEPENDS model.h)
add_test(
    NAME sil.model
    COMMAND "${PYTHON}" -B "${CMAKE_CURRENT_SOURCE_DIR}/model.py" --check
)
set_tests_properties(sil.model PROPERTIES LABELS sil TIMEOUT 300)

foreach(baseline IN ITEMS OFF ON)
    set(prefix sil)
    set(traces traces)
    set(suffix "")
    set(options "")
    if(baseline)
        set(prefix sil.baseline)
        set(traces baseline-traces)
        set(suffix _baseline)
        set(options --baseline)
    endif()

    add_library(plant${suffix} STATIC plant.c)
    add_dependencies(plant${suffix} sil_model)
    if(baseline)
        target_compile_definitions(plant${suffix} PRIVATE FB_SIL_BASELINE)
    endif()
    target_include_directories(
        plant${suffix}
        PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}"
        PRIVATE "${CMAKE_CURRENT_BINARY_DIR}"
    )
    target_link_libraries(
        plant${suffix}
        PUBLIC control sensing
        PRIVATE fb_config
    )
    add_executable(simulator${suffix} runner.c)
    target_link_libraries(simulator${suffix} PRIVATE plant${suffix})
    add_executable(loaded_test${suffix} ../host/control/loaded_test.c)
    target_link_libraries(loaded_test${suffix} PRIVATE plant${suffix})
    add_test(NAME ${prefix}.loaded COMMAND loaded_test${suffix})
    add_executable(plant_test${suffix} plant_test.c)
    target_link_libraries(plant_test${suffix} PRIVATE plant${suffix})
    add_test(NAME ${prefix}.plant COMMAND plant_test${suffix})
    add_test(
        NAME ${prefix}.scenarios
        COMMAND
            "${PYTHON}" -B "${CMAKE_CURRENT_SOURCE_DIR}/run.py"
            "$<TARGET_FILE:simulator${suffix}>"
            "${CMAKE_CURRENT_BINARY_DIR}/${traces}" ${options}
    )
    add_test(
        NAME ${prefix}.low_speed
        COMMAND
            "${PYTHON}" -B "${CMAKE_CURRENT_SOURCE_DIR}/../host/low_speed.py"
            "$<TARGET_FILE:simulator${suffix}>" ${options}
    )
    set_tests_properties(
        ${prefix}.loaded
        ${prefix}.plant
        ${prefix}.scenarios
        ${prefix}.low_speed
        PROPERTIES LABELS sil TIMEOUT 300
    )
endforeach()
