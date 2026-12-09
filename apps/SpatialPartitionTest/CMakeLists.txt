add_executable(Confluence-SpatialPartitionTest main.cpp)

target_link_libraries(Confluence-SpatialPartitionTest PRIVATE Confluence::Core Confluence::Render Confluence::ParticleSim)

confluence_set_warnings(Confluence-SpatialPartitionTest)
