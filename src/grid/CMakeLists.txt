add_library(ConfluenceGrid STATIC
    FluidGrid.h                 FluidGrid.cpp
    BandKernel.h
    BandDispatcher.h            BandDispatcher.cpp
    BoundaryConditions.h        BoundaryConditions.cpp
    Solver.h                    Solver.cpp
                                SolverAdvection.cpp
                                SolverDiffusion.cpp
                                SolverPressure.cpp
)
add_library(Confluence::Grid ALIAS ConfluenceGrid)

# Lets code write #include "grid/Solver.h"
target_include_directories(ConfluenceGrid PUBLIC ${PROJECT_SOURCE_DIR}/src)

target_link_libraries(ConfluenceGrid PUBLIC Confluence::Core)

confluence_set_warnings(ConfluenceGrid)
