#include <chrono>
#include <cmath>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

#include <imgui.h>
#include <raylib.h>

#include "core/Types.h"
#include "core/Version.h"
#include "particle-sim/Solver.h"
#include "render/Draw.h"
#include "render/ImGuiLayer.h"
#include "render/Window.h"

// Spatial partition test scene: particles scattered inside the solver bounds, bucketed by Solver::UpdateSpatialLookup.
// The grid cell size is the smoothing radius. Hover the mouse to query the lookup around the cursor:
//   green  = within the smoothing radius (what a density pass would actually use)
//   yellow = in one of the 3x3 cells around the cursor, but outside the radius
//   red    = returned only because its far-away cell hashes to the same key (hash collision)
// The panel checks the grid query against a brute-force search, for the cursor and for every particle.

namespace
{
    constexpr float kPixelsPerUnit  = 14.0f;
    constexpr float kParticleRadius = 3.0f; // px, display only

    constexpr Color kBackground = { 30, 30, 30, 255 };
    constexpr Color kIdle       = { 110, 110, 110, 255 };
    constexpr Color kInRadius   = { 0, 228, 48, 255 };
    constexpr Color kCandidate  = { 253, 249, 0, 255 };
    constexpr Color kCollision  = { 230, 41, 55, 255 };
    constexpr Color kGridLine   = { 255, 255, 255, 25 };
    constexpr Color kCellFill   = { 0, 121, 241, 45 };
    constexpr Color kRadius     = { 0, 121, 241, 255 };

    using Clock = std::chrono::steady_clock;
}

struct Settings
{
    int   particleCount   = 2000;
    int   seed            = 42;
    vec2  boundsSize      = { 80.0f, 45.0f };
    float smoothingRadius = 3.0f;
};

struct QueryStats
{
    bool hovering      = false;
    int  candidates    = 0;
    int  collisions    = 0;
    int  gridInRadius  = 0;
    int  bruteInRadius = 0;
};

static vec2 ToScreen(vec2 _world)
{
    vec2 const screenCenter = { static_cast<float>(GetScreenWidth()) * 0.5f, static_cast<float>(GetScreenHeight()) * 0.5f };
    return screenCenter + _world * kPixelsPerUnit;
}

static vec2 ToWorld(vec2 _screen)
{
    vec2 const screenCenter = { static_cast<float>(GetScreenWidth()) * 0.5f, static_cast<float>(GetScreenHeight()) * 0.5f };
    return (_screen - screenCenter) / kPixelsPerUnit;
}

static ImVec4 ToImGui(Color _c)
{
    return ImVec4(_c.r / 255.0f, _c.g / 255.0f, _c.b / 255.0f, _c.a / 255.0f);
}

static void Rebuild(ParticleSim::Solver& _solver, Settings const& _s)
{
    vec2 const half = _s.boundsSize * 0.5f;

    std::mt19937 rng(static_cast<unsigned>(_s.seed));
    std::uniform_real_distribution<float> x(-half.x, half.x);
    std::uniform_real_distribution<float> y(-half.y, half.y);

    std::vector<vec3> particles;
    particles.reserve(static_cast<std::size_t>(_s.particleCount));
    for (int i = 0; i < _s.particleCount; ++i)
        particles.push_back(vec3(x(rng), y(rng), 0.0f));

    _solver.Init(particles.size());
    _solver.SetBounds({ -half, half });
    _solver.AddParticles(particles);
}

static bool IsNeighbourCell(ivec2 _a, ivec2 _b)
{
    return std::abs(_a.x - _b.x) <= 1 && std::abs(_a.y - _b.y) <= 1;
}

// Brute-force reference: every particle within the radius of _sample
static int BruteForceInRadius(ParticleSim::Solver const& _solver, vec2 _sample)
{
    float const radiusSq = _solver.GetSmoothingRadius() * _solver.GetSmoothingRadius();

    int count = 0;
    for (vec2 const& p : _solver.Positions())
    {
        vec2 const d = vec2(p) - _sample;
        if (glm::dot(d, d) <= radiusSq)
            ++count;
    }
    return count;
}

static QueryStats QueryCursor(ParticleSim::Solver const& _solver, vec2 _cursor, std::vector<Color>& _colors)
{
    QueryStats stats;
    stats.hovering = true;

    std::vector<vec2> const& positions = _solver.Positions();
    float const radius   = _solver.GetSmoothingRadius();
    float const radiusSq = radius * radius;
    ivec2 const cursorCell = ParticleSim::PositionToCellCoordinates(_cursor, radius);

    _solver.ForEachCandidate(_cursor, [&](uint32_t _i)
    {
        ++stats.candidates;
        vec2 const p = vec2(positions[_i]);
        vec2 const d = p - _cursor;

        if (glm::dot(d, d) <= radiusSq)
        {
            ++stats.gridInRadius;
            _colors[_i] = kInRadius;
        }
        else if (IsNeighbourCell(ParticleSim::PositionToCellCoordinates(p, radius), cursorCell))
        {
            _colors[_i] = kCandidate;
        }
        else
        {
            ++stats.collisions;
            _colors[_i] = kCollision;
        }
    });

    stats.bruteInRadius = BruteForceInRadius(_solver, _cursor);
    return stats;
}

static bool DrawPanel(Settings& _s, ParticleSim::Solver const& _solver, QueryStats const& _query, double _lookupMs)
{
    ImGui::SetNextWindowPos(ImVec2(10.0f, 10.0f), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(290.0f, 0.0f), ImGuiCond_FirstUseEver);
    ImGui::Begin("Spatial Partition");

    bool rebuild = false;
    rebuild |= ImGui::DragInt("Particles", &_s.particleCount, 10.0f, 1, 20000);
    rebuild |= ImGui::DragInt("Seed", &_s.seed);
    rebuild |= ImGui::DragFloat2("Bounds", &_s.boundsSize.x, 0.5f, 5.0f, 200.0f, "%.0f u");
    ImGui::DragFloat("Smoothing Radius", &_s.smoothingRadius, 0.05f, 0.5f, 20.0f, "%.2f u");

    ImGui::Separator();
    ImGui::Text("UpdateSpatialLookup: %.3f ms", _lookupMs);

    ImGui::Separator();
    ImGui::Text("Candidates: %d", _query.candidates);
    ImGui::TextColored(ToImGui(kInRadius),  "In radius (grid):  %d", _query.gridInRadius);
    ImGui::Text("In radius (brute): %d", _query.bruteInRadius);
    ImGui::TextColored(ToImGui(kCollision), "Hash collisions:   %d", _query.collisions);

    bool const match = _query.gridInRadius == _query.bruteInRadius;
    ImGui::TextColored(ToImGui(match ? kInRadius : kCollision), match ? "Cursor query: OK" : "Cursor query: MISMATCH");

    ImGui::Separator();
    ImGui::Text("%d FPS", GetFPS());

    ImGui::End();
    return rebuild;
}

static void SubmitGrid(ParticleSim::Bounds const& _b, float _cellSize)
{
    int const x0 = static_cast<int>(std::ceil(_b.min.x / _cellSize));
    int const x1 = static_cast<int>(std::floor(_b.max.x / _cellSize));
    for (int k = x0; k <= x1; ++k)
    {
        float const x = static_cast<float>(k) * _cellSize;
        Draw::Line(ToScreen({ x, _b.min.y }), ToScreen({ x, _b.max.y }), kGridLine);
    }

    int const y0 = static_cast<int>(std::ceil(_b.min.y / _cellSize));
    int const y1 = static_cast<int>(std::floor(_b.max.y / _cellSize));
    for (int k = y0; k <= y1; ++k)
    {
        float const y = static_cast<float>(k) * _cellSize;
        Draw::Line(ToScreen({ _b.min.x, y }), ToScreen({ _b.max.x, y }), kGridLine);
    }
}

static void SubmitCursorCells(vec2 _cursor, float _cellSize)
{
    ivec2 const center = ParticleSim::PositionToCellCoordinates(_cursor, _cellSize);

    for (int dy = -1; dy <= 1; ++dy)
    {
        for (int dx = -1; dx <= 1; ++dx)
        {
            vec2 const cellCenter = (vec2(center + ivec2(dx, dy)) + 0.5f) * _cellSize;
            Draw::Rec(ToScreen(cellCenter), vec2(_cellSize * kPixelsPerUnit), kCellFill);
        }
    }

    Draw::CircleWF(ToScreen(_cursor), _cellSize * kPixelsPerUnit, kRadius, 2.0f);
}

int main()
{
    Window window({ 1280, 720 }, std::string("Confluence Spatial Partition Test ") + GetVersionString());
    ImGuiLayer::Init();

    Settings settings;
    QueryStats query;
    double lookupMs = 0.0;

    ParticleSim::Solver solver;
    Rebuild(solver, settings);

    std::vector<Color> colors;

    while (!window.ShouldClose())
    {
        ImGuiLayer::BeginFrame();
        if (DrawPanel(settings, solver, query, lookupMs))
            Rebuild(solver, settings);

        // Rebuilt every frame so radius changes and movement show up immediately, and to time it
        solver.SetSmoothingRadius(settings.smoothingRadius);
        Clock::time_point const t0 = Clock::now();
        solver.UpdateSpatialLookup();
        double const ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
        lookupMs = lookupMs * 0.9 + ms * 0.1; // smoothed so the number is readable

        std::vector<vec2> const& positions = solver.Positions();
        float const radius = solver.GetSmoothingRadius();

        colors.assign(positions.size(), kIdle);

        vec2 const cursor = ToWorld({ GetMousePosition().x, GetMousePosition().y });
        query = {};
        if (!ImGui::GetIO().WantCaptureMouse)
            query = QueryCursor(solver, cursor, colors);

        ParticleSim::Bounds const& bounds = solver.GetBounds();
        if (query.hovering)
            SubmitCursorCells(cursor, radius);
        SubmitGrid(bounds, radius);
        Draw::RecWF(ToScreen(bounds.Center()), bounds.Size() * kPixelsPerUnit, DARKGRAY, 2.0f);

        for (std::size_t i = 0; i < positions.size(); ++i)
            Draw::Circle(ToScreen(vec2(positions[i])), kParticleRadius, colors[i]);

        BeginDrawing();
        ClearBackground(kBackground);
        Draw::Flush2D();
        ImGuiLayer::EndFrame();
        EndDrawing();
    }

    ImGuiLayer::Shutdown();
    return 0;
}
