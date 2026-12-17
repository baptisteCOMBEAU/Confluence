# Shared code: the scenes and the windowed benchmark app
add_library(ConfluenceParticleBenchmarks STATIC
    Scenes.h        Scenes.cpp
    BenchmarkApp.h  BenchmarkApp.cpp
)
target_link_libraries(ConfluenceParticleBenchmarks PUBLIC Confluence::Core Confluence::Render Confluence::ParticleSim)
confluence_set_warnings(ConfluenceParticleBenchmarks)

# One executable per scene, launched with no arguments: <target name> -> <scene name in Scenes.cpp>
set(CONFLUENCE_BENCHMARKS
    "DamBreak:dam-break"
    "RestingPool:resting-pool"
    "HighGravity:high-gravity"
    "Stirring:stirring"
)

foreach(entry IN LISTS CONFLUENCE_BENCHMARKS)
    string(REPLACE ":" ";" parts "${entry}")
    list(GET parts 0 target_suffix)
    list(GET parts 1 scene)

    set(target Confluence-Bench-${target_suffix})
    add_executable(${target} main.cpp)
    target_compile_definitions(${target} PRIVATE BENCH_SCENE="${scene}")
    target_link_libraries(${target} PRIVATE ConfluenceParticleBenchmarks)
    confluence_set_warnings(${target})
endforeach()
