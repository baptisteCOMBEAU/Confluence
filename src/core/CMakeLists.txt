find_package(Threads REQUIRED)

add_library(ConfluenceCore STATIC
    Types.h
    Version.h                   Version.cpp
    SafeQueue.h
    Barrier.h                   Barrier.cpp
    ThreadPool.hpp              ThreadPool.cpp
)
add_library(Confluence::Core ALIAS ConfluenceCore)

# Lets code write #include "core/Types.h"
target_include_directories(ConfluenceCore PUBLIC ${PROJECT_SOURCE_DIR}/src)

target_link_libraries(ConfluenceCore PUBLIC glm::glm PUBLIC Threads::Threads)

target_compile_definitions(ConfluenceCore
    PUBLIC  CONFLUENCE_DEBUG_BUILD=$<IF:$<CONFIG:Debug>,1,0>
    PRIVATE CONFLUENCE_VERSION="${PROJECT_VERSION}"
    PUBLIC GLM_ENABLE_EXPERIMENTAL=1)

confluence_set_warnings(ConfluenceCore)
