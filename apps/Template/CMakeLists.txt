add_executable(Confluence-Template main.cpp)

target_link_libraries(Confluence-Template PRIVATE Confluence::Core Confluence::Render)

confluence_set_warnings(Confluence-Template)
