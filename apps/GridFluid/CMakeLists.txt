add_executable(Confluence-GridFluid main.cpp)

target_link_libraries(Confluence-GridFluid PRIVATE Confluence::Core Confluence::Grid Confluence::Render)

confluence_set_warnings(Confluence-GridFluid)
