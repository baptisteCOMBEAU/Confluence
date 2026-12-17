add_library(ConfluenceGrid STATIC
    FluidGrid.h                 FluidGrid.cpp
    BandDispatcher.h            BandDispatcher.cpp
    BoundaryConditions.h        BoundaryConditions.cpp
    PressureRow.h               PressureRow.cpp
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

# PressureRow.cpp utilise AVX sur x86, sa version scalaire ailleurs
if (CMAKE_SYSTEM_PROCESSOR MATCHES "^(AMD64|amd64|x86_64|X86|x86|i[3-6]86)$")
    set_source_files_properties(PressureRow.cpp PROPERTIES COMPILE_OPTIONS "$<IF:$<CXX_COMPILER_ID:MSVC>,/arch:AVX,-mavx>")
endif()
