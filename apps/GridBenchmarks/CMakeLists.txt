add_executable(Confluence-Bench-Grid main.cpp)

# AppConfig.h : le bench reprend les réglages de l'application
target_include_directories(Confluence-Bench-Grid PRIVATE ${PROJECT_SOURCE_DIR}/apps)

target_link_libraries(Confluence-Bench-Grid PRIVATE Confluence::Grid Confluence::Core)

confluence_set_warnings(Confluence-Bench-Grid)
