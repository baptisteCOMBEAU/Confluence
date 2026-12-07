# confluence_set_warnings(<target>)
# Applies the project's standard warning flags to a target.
function(confluence_set_warnings target)
    if (MSVC)
        target_compile_options(${target} PRIVATE /W4 /permissive-)
    else()
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endfunction()
