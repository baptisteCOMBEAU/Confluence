# Header-only for now, so an INTERFACE library: nothing is compiled here, the headers are
# compiled by whoever links Confluence::ParticleSim.
# When the first .cpp is added, switch to the same pattern as src/core:
#   add_library(ConfluenceParticleSim STATIC helpers.hpp Foo.h Foo.cpp)
#   ...change INTERFACE to PUBLIC below, and add confluence_set_warnings(ConfluenceParticleSim)
add_library(ConfluenceParticleSim INTERFACE
    helpers.hpp
)
add_library(Confluence::ParticleSim ALIAS ConfluenceParticleSim)

# Lets code write #include "particle-sim/helpers.hpp"
target_include_directories(ConfluenceParticleSim INTERFACE ${PROJECT_SOURCE_DIR}/src)

target_link_libraries(ConfluenceParticleSim INTERFACE Confluence::Core)
