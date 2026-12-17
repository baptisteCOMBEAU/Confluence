add_library(ConfluenceParticleSim STATIC
    helpers.hpp
    Solver.h                    Solver.cpp
)
add_library(Confluence::ParticleSim ALIAS ConfluenceParticleSim)

# Lets code write #include "particle-sim/helpers.hpp"
target_include_directories(ConfluenceParticleSim PUBLIC ${PROJECT_SOURCE_DIR}/src)

target_link_libraries(ConfluenceParticleSim PUBLIC Confluence::Core)

confluence_set_warnings(ConfluenceParticleSim)
