# Dossier bench/ : add_subdirectory(bench) depuis le CMakeLists racine
add_executable(ConfluenceBench Bench.cpp)
target_link_libraries(ConfluenceBench PRIVATE Confluence::Grid Confluence::Core)
target_compile_features(ConfluenceBench PRIVATE cxx_std_17)

# Test de non-régression rapide (nécessite enable_testing() à la racine)
add_test(NAME ConfluenceDeterminism COMMAND ConfluenceBench determinism --det-size 64 --steps 30)
