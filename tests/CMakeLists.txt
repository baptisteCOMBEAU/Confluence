add_executable(Confluence-ParallelTests ParallelTests.cpp TestHarness.h)

target_link_libraries(Confluence-ParallelTests PRIVATE Confluence::Core)

confluence_set_warnings(Confluence-ParallelTests)

add_test(NAME ParallelTests COMMAND Confluence-ParallelTests)

add_executable(Confluence-GridTests GridTests.cpp TestHarness.h)

target_link_libraries(Confluence-GridTests PRIVATE Confluence::Grid)

confluence_set_warnings(Confluence-GridTests)

add_test(NAME GridTests COMMAND Confluence-GridTests)
