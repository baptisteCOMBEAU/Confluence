add_executable(Confluence-ParallelTests ParallelTests.cpp)

target_link_libraries(Confluence-ParallelTests PRIVATE Confluence::Core)

confluence_set_warnings(Confluence-ParallelTests)

add_test(NAME ParallelTests COMMAND Confluence-ParallelTests)
