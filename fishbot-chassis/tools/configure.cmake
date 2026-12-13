set(FB_GENERATED_DIR "${CMAKE_BINARY_DIR}/generated" CACHE INTERNAL "")
get_filename_component(FB_ROOT "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)
set(FB_INPUTS "${FB_ROOT}/tools/configure.py")
foreach(name board chassis calibration)
    list(
        APPEND
        FB_INPUTS
        "${FB_ROOT}/config/${name}.json"
        "${FB_ROOT}/config/schemas/${name}.schema.json"
    )
endforeach()
execute_process(
    COMMAND git rev-parse --absolute-git-dir
    WORKING_DIRECTORY "${FB_ROOT}"
    OUTPUT_VARIABLE git_dir
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
)
if(EXISTS "${git_dir}/HEAD")
    list(APPEND FB_INPUTS "${git_dir}/HEAD")
    file(READ "${git_dir}/HEAD" head)
    if(head MATCHES "ref: (refs/[^\n]+)")
        list(APPEND FB_INPUTS "${git_dir}/${CMAKE_MATCH_1}")
    endif()
endif()
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${FB_INPUTS})
execute_process(
    COMMAND
        "${PYTHON}" "${FB_ROOT}/tools/configure.py" --out "${FB_GENERATED_DIR}"
    COMMAND_ERROR_IS_FATAL ANY
)
