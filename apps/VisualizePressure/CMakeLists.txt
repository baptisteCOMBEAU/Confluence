add_executable(Confluence-VisualizePressure main.cpp)

target_link_libraries(Confluence-VisualizePressure PRIVATE Confluence::Core Confluence::Render Confluence::ParticleSim)

confluence_set_warnings(Confluence-VisualizePressure)
