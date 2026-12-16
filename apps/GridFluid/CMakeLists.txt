add_executable(Confluence-GridFluid
    main.cpp
    AppConfig.h
    DensityTexture.h            DensityTexture.cpp
    GridFluidApp.h              GridFluidApp.cpp
    MouseInput.h                MouseInput.cpp
    Panel.h                     Panel.cpp
    Scenes.h                    Scenes.cpp
    SimulationContext.h         SimulationContext.cpp
    StrouhalProbe.h             StrouhalProbe.cpp
    VelocityArrows.h            VelocityArrows.cpp
    Viewport.h                  Viewport.cpp
)

target_link_libraries(Confluence-GridFluid PRIVATE Confluence::Core Confluence::Grid Confluence::Render)

confluence_set_warnings(Confluence-GridFluid)
