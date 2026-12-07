add_library(ConfluenceCore STATIC
    Types.h
    Version.h                   Version.cpp
)
add_library(Confluence::Core ALIAS ConfluenceCore)

# Lets code write #include "core/Types.h"
target_include_directories(ConfluenceCore PUBLIC ${PROJECT_SOURCE_DIR}/src)

target_link_libraries(ConfluenceCore PUBLIC glm::glm)

target_compile_definitions(ConfluenceCore
    PUBLIC  CONFLUENCE_DEBUG_BUILD=$<IF:$<CONFIG:Debug>,1,0>
    PRIVATE CONFLUENCE_VERSION="${PROJECT_VERSION}")

confluence_set_warnings(ConfluenceCore)
