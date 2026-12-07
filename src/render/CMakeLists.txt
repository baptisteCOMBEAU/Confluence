add_library(ConfluenceRender STATIC
    Window.h                    Window.cpp
)
add_library(Confluence::Render ALIAS ConfluenceRender)

# Lets code write #include "render/Window.h"
target_include_directories(ConfluenceRender PUBLIC ${PROJECT_SOURCE_DIR}/src)

target_link_libraries(ConfluenceRender PUBLIC glm::glm PUBLIC raylib)

confluence_set_warnings(ConfluenceRender)
