add_executable(Confluence-2D-Playground main.cpp)

target_link_libraries(Confluence-2D-Playground PRIVATE Confluence::Core Confluence::Render Confluence::ParticleSim)

confluence_set_warnings(Confluence-2D-Playground)
