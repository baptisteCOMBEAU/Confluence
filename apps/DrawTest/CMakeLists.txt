add_executable(Confluence-DrawTest main.cpp)

target_link_libraries(Confluence-DrawTest PRIVATE Confluence::Core Confluence::Render)

confluence_set_warnings(Confluence-DrawTest)
