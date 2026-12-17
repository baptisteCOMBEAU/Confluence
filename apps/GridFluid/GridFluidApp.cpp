#include "GridFluidApp.h"

#include <algorithm>
#include <chrono>
#include <string>
#include <utility>

#include <raylib.h>

#include "MouseInput.h"
#include "Scenes.h"
#include "VelocityArrows.h"
#include "core/Types.h"
#include "core/Version.h"
#include "grid/Solver.h"
#include "render/Draw.h"

namespace
{
    constexpr ivec2 kWindowSize = { 1280, 800 };
    constexpr int   kMaxStepsPerFrame = 4;
    constexpr float kTimingSmoothing = 0.05f;
}

GridFluidApp::GridFluidApp()
    : m_window(kWindowSize, std::string("Confluence Grid Fluid ") + GetVersionString())
    , m_scene(m_config.scene)
    , m_context(m_config)
    , m_grid(std::make_unique<FluidGrid>(m_config.CellsPerSide()))
    , m_texture(m_config.CellsPerSide())
{
    SetWindowState(FLAG_WINDOW_RESIZABLE);
    m_previousDens.Save(*m_grid);
}

void GridFluidApp::Run()
{
    while (!m_window.ShouldClose())
        RunFrame();
}

void GridFluidApp::RunFrame()
{
    ImGuiLayer::BeginFrame();
    PanelActions const actions = DrawPanel(m_config, m_stats);

    UpdateScene(actions);
    ApplyObstacleActions(actions);

    if (!m_context.Matches(m_config))
        m_context.Rebuild(m_config);

    Viewport const view = ComputeViewport();
    ApplyMouse(view);

    // Sans effet si rien n'a changé ; garde les stats et l'affichage cohérents même en pause
    m_grid->UpdateObstacles();

    float const frameTime = GetFrameTime();
    if (!m_config.paused)
        AdvanceSimulation(frameTime);

    UpdateStats(frameTime, actions.diagnosticsVisible);
    Render(view);
}

void GridFluidApp::UpdateScene(PanelActions const& _actions)
{
    if (m_grid->CellsPerSide() != m_config.CellsPerSide() || m_scene != m_config.scene)
    {
        RebuildGrid();
        RestartClock();
    }
    else if (_actions.reset)
    {
        m_grid->Clear();
        if (m_scene == Scene::VortexShedding)
            StartTunnelFlow(*m_grid, m_config.inflowSpeed);
        RestartClock();
    }

    // Réglable en direct
    if (m_grid->IsOpen())
        m_grid->SetInflowSpeed(m_config.inflowSpeed);
}

void GridFluidApp::RebuildGrid()
{
    bool const sceneChanged = m_scene != m_config.scene;
    m_scene = m_config.scene;

    auto rebuilt = std::make_unique<FluidGrid>(m_config.CellsPerSide());
    if (m_scene == Scene::VortexShedding)
        SetupVortexShedding(*rebuilt, m_config.inflowSpeed);
    else if (!sceneChanged)
        rebuilt->CopyObstaclesFrom(*m_grid); // nouvelle résolution : obstacles rééchantillonnés

    m_grid = std::move(rebuilt);
    m_texture.Resize(m_config.CellsPerSide());
}

void GridFluidApp::RestartClock()
{
    m_accumulator = 0.0f;
    m_previousDens.Save(*m_grid);
    m_probe.Reset();
}

void GridFluidApp::ApplyObstacleActions(PanelActions const& _actions)
{
    if (_actions.clearObstacles)
        m_grid->ClearObstacles();
    if (_actions.addCylinder)
        AddCylinderPreset(*m_grid);
    if (_actions.addWall)
        AddWallPreset(*m_grid);
}

void GridFluidApp::ApplyMouse(Viewport const& _view)
{
    // Les obstacles s'éditent aussi en pause ; les sources, elles, ne s'accumulent pas
    if (m_config.tool == Tool::Obstacle)
        ApplyObstacleInput(*m_grid, m_config, _view);
    else if (!m_config.paused)
        ApplyFluidInput(*m_grid, m_config, _view);
}

void GridFluidApp::AdvanceSimulation(float _frameTime)
{
    // Au-delà du plafond, le temps est abandonné (sinon chaque image prendrait plus de retard) :
    // c'est un vrai ralentissement de la simulation, on le compte
    float const tick = Tick();
    float const cap = tick * kMaxStepsPerFrame;
    float const wanted = m_accumulator + _frameTime;
    if (wanted > cap)
    {
        ++m_stats.lateFrames;
        m_stats.lostMs += (wanted - cap) * 1000.0f;
    }
    m_accumulator = std::min(wanted, cap);

    int const steps = static_cast<int>(m_accumulator / tick);
    for (int s = 0; s < steps; ++s)
    {
        // Seul l'état précédant le dernier pas sert à l'interpolation
        if (s == steps - 1)
            m_previousDens.Save(*m_grid);

        StepOnce();
        m_accumulator -= tick;
    }
}

void GridFluidApp::StepOnce()
{
    auto const start = std::chrono::steady_clock::now();
    m_context.GetSolver().Step(*m_grid, m_config.solver, m_config.dt);
    std::chrono::duration<float, std::milli> const elapsed = std::chrono::steady_clock::now() - start;

    if (m_grid->IsOpen())
        m_probe.Sample(*m_grid, m_config.dt);

    m_stats.stepMs += (elapsed.count() - m_stats.stepMs) * kTimingSmoothing;
    m_peakWindowMax = std::max(m_peakWindowMax, elapsed.count());
}

void GridFluidApp::UpdateStats(float _frameTime, bool _diagnosticsVisible)
{
    m_peakWindowTime += _frameTime;
    if (m_peakWindowTime >= 1.0f)
    {
        m_stats.stepMsPeak = m_peakWindowMax;
        m_peakWindowMax = 0.0f;
        m_peakWindowTime = 0.0f;
    }

    if (_diagnosticsVisible)
    {
        m_stats.mass = m_grid->TotalDensity();
        m_stats.maxDivergence = Solver::MaxDivergence(*m_grid, 2); // hors cellules contre les parois
    }

    m_stats.thinObstacleCells = m_grid->ThinObstacleCellCount();
    m_stats.strouhal = m_probe.Strouhal();
    m_stats.strouhalPeriods = m_probe.Periods();
}

void GridFluidApp::Render(Viewport const& _view)
{
    // En pause, on affiche le dernier état calculé
    float const alpha = m_config.paused ? 1.0f : std::clamp(m_accumulator / Tick(), 0.0f, 1.0f);
    m_texture.Upload(*m_grid, m_previousDens, alpha, m_config);
    if (m_config.showVelocity)
        SubmitVelocityArrows(*m_grid, _view);

    BeginDrawing();
    ClearBackground(Color{ 20, 20, 24, 255 });
    m_texture.Draw(_view);
    if (m_grid->IsOpen()) // position de la sonde
        DrawCircleLines(static_cast<int>(_view.origin.x + kProbeX * _view.size), static_cast<int>(_view.origin.y + 0.5f * _view.size), 4.0f, WHITE);
    Draw::Flush2D();
    ImGuiLayer::EndFrame();
    EndDrawing();
}
