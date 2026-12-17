add_executable(Confluence-DensityTest main.cpp)

target_link_libraries(Confluence-DensityTest PRIVATE Confluence::Core Confluence::Render Confluence::ParticleSim)

confluence_set_warnings(Confluence-DensityTest)
