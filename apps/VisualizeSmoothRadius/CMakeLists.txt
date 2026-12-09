add_executable(Confluence-VisualizeSmoothRadius main.cpp)

target_link_libraries(Confluence-VisualizeSmoothRadius PRIVATE Confluence::Core Confluence::Render Confluence::ParticleSim)

confluence_set_warnings(Confluence-VisualizeSmoothRadius)
