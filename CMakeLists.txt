cmake_minimum_required(VERSION 3.20)
project(Confluence VERSION 0.1.0 LANGUAGES C CXX)

# ---------------------------------------------------------------------------
# Global project settings
# ---------------------------------------------------------------------------
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Put every .exe/.dll in one folder so executables find their DLLs
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)

# ---------------------------------------------------------------------------
# Helpers and third-party dependencies (see cmake/)
# ---------------------------------------------------------------------------
list(APPEND CMAKE_MODULE_PATH ${CMAKE_CURRENT_SOURCE_DIR}/cmake)
include(CompilerWarnings)
include(Dependencies)

# ---------------------------------------------------------------------------
# Modules
# ---------------------------------------------------------------------------
add_subdirectory(src/core)
add_subdirectory(src/render)
add_subdirectory(src/particle-sim)
add_subdirectory(src/grid)

# ---------------------------------------------------------------------------
# Tests (run with: ctest --test-dir out/build/<preset>)
# ---------------------------------------------------------------------------
enable_testing()
add_subdirectory(tests)

# ---------------------------------------------------------------------------
# Applications
# ---------------------------------------------------------------------------
add_subdirectory(apps/Template)
add_subdirectory(apps/DrawTest)
add_subdirectory(apps/DensityTest)
add_subdirectory(apps/VisualizeSmoothRadius)
add_subdirectory(apps/SpatialPartitionTest)
add_subdirectory(apps/VisualizePressure)
add_subdirectory(apps/2D-Playground)
add_subdirectory(apps/ParticleBenchmarks)
add_subdirectory(apps/GridFluid)
add_subdirectory(apps/GridBenchmarks)
