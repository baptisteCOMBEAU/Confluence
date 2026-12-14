#include <cmath>
#include <random>
#include <string>
#include <vector>

#include <imgui.h>
#include <raylib.h>

#include "core/Types.h"
#include "particle-sim/Solver.h"
#include "render/Draw.h"
#include "render/ImGuiLayer.h"
#include "render/Window.h"

// Pressure visualization scene: a user defined number of particles scattered inside user defined bounds,
// drawn over the spatial grid (cell size = smoothing radius).

namespace
{
    constexpr float kPixelsPerUnit  = 14.0f;
    constexpr float kParticleRadius = 3.0f; // px, display only

    constexpr Color kBackground = { 30, 30, 30, 255 };
    constexpr Color kParticle   = { 20, 20, 20, 255 };
}

struct Settings
{
    int   particleCount   = 6000;
    vec2  boundsSize      = { 80.0f, 45.0f };
    float smoothingRadius = 1.6f;
    float influenceRadius = 6.0f;
    float influenceStrength = 2.5f;
    
    float targetDensity       = 1.9f;
    float viscosity           = 0.15f;
    float pressureMultiplier  = 50.0f;
    float nearPressureMultiplier = 0.1f;
    
    bool  isPaused = true;
    float gravity = 0.0f;
    float maxVelocity = 25.0f;

    bool operator==(Settings const&) const = default;
};

struct ColourStop { float t; Color c; };

// Approximate "fluid" ramp: slow = deep blue, fast = red.
// If you have the original gradient, copy its stop colours from the Unity inspector.
constexpr ColourStop kRamp[] = {
    { 0.00f, {  20,  50, 200, 255 } },   // deep blue
    { 0.35f, {  60, 170, 240, 255 } },   // light blue
    { 0.55f, { 240, 240, 200, 255 } },   // pale yellow/white
    { 0.75f, { 250, 150,  40, 255 } },   // orange
    { 1.00f, { 230,  40,  30, 255 } },   // red
};

Color SpeedToColor(vec2 vel, Settings& _settings)
{
    float const t = glm::clamp(glm::length(vel) / _settings.maxVelocity, 0.0f, 1.0f);   // = saturate(speed / velocityMax)

    // Linear interpolation between the two surrounding stops, like a linear-clamp texture sample
    for (std::size_t i = 1; i < std::size(kRamp); ++i)
    {
        if (t <= kRamp[i].t)
        {
            ColourStop const& a = kRamp[i - 1];
            ColourStop const& b = kRamp[i];
            float const k = (t - a.t) / (b.t - a.t);
            return {
                static_cast<unsigned char>(a.c.r + (b.c.r - a.c.r) * k),
                static_cast<unsigned char>(a.c.g + (b.c.g - a.c.g) * k),
                static_cast<unsigned char>(a.c.b + (b.c.b - a.c.b) * k),
                255 };
        }
    }
    return kRamp[std::size(kRamp) - 1].c;
}

static vec2 ToScreen(vec2 _world)
{
    vec2 const screenCenter = { static_cast<float>(GetScreenWidth()) * 0.5f, static_cast<float>(GetScreenHeight()) * 0.5f };
    return screenCenter + _world * kPixelsPerUnit;
}

static vec2 ToWorld(vec2 _screen)
{
    vec2 const screenCenter = { GetScreenWidth() * 0.5f, GetScreenHeight() * 0.5f };
    return (_screen - screenCenter) / kPixelsPerUnit;
}

static int GridSide(int _count)
{
    return static_cast<int>(std::ceil(std::sqrt(static_cast<float>(_count))));
}

static void Rebuild(ParticleSim::Solver& _solver, Settings const& _s)
{
    int const side = GridSide(_s.particleCount);
    vec2 const half = _s.boundsSize * 0.5f;
    
    std::vector<vec3> particles;
    particles.reserve(static_cast<std::size_t>(_s.particleCount));
    
    for (int i = 0; i < _s.particleCount; ++i)
    {
        vec2 const cell = { static_cast<float>(i % side) - side * 0.5f, static_cast<float>(i / side) - side * 0.5f };
        particles.push_back(vec3(cell * 0.5f, 0.0f));
    }
    
    _solver.Init(particles.size());
    _solver.SetBounds({ -half, half });
    _solver.AddParticles(particles);
    _solver.SetPressureMultiplier(_s.pressureMultiplier * 1000);
    _solver.SetNearPressureMultiplier(_s.nearPressureMultiplier * 500.0f);
    _solver.SetViscosity(_s.viscosity);
    _solver.SetSmoothingRadius(_s.smoothingRadius);
    _solver.SetTargetDensity(_s.targetDensity);
}

static bool DrawPanel(Settings& _s, ParticleSim::Solver& _solver)
{
    ImGui::SetNextWindowPos(ImVec2(10.0f, 10.0f), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(290.0f, 0.0f), ImGuiCond_FirstUseEver);
    ImGui::Begin("Pressure");

    bool rebuild = false;
    rebuild |= ImGui::DragInt("Particles", &_s.particleCount, 10.0f, 1, 20000);
    rebuild |= ImGui::DragFloat2("Bounds", &_s.boundsSize.x, 0.5f, 5.0f, 200.0f, "%.0f u");
    if (ImGui::DragFloat("Smoothing Radius", &_s.smoothingRadius, 0.05f, 0.5f, 20.0f, "%.2f u"))
        _solver.SetSmoothingRadius(_s.smoothingRadius);
    ImGui::DragFloat("Influence Radius", &_s.influenceRadius, 0.1f, 1.0f, 30.0f, "%.1f u");
    ImGui::DragFloat("Influence Strength", &_s.influenceStrength, 0.1f, 1.0f, 30.0f, "%.1f u");

    ImGui::Separator();
    if (ImGui::DragFloat("Target Density", &_s.targetDensity, 0.01f, 0.01f, 20.000f, "%.2f"))
        _solver.SetTargetDensity(_s.targetDensity);
    if (ImGui::DragFloat("Viscosity", &_s.viscosity, 0.01f, 0.01f, 1.0f, "%.2f"))
        _solver.SetViscosity(_s.viscosity);
    if (ImGui::DragFloat("Pressure Multiplier", &_s.pressureMultiplier, 1.0f, 0.1f, 500.0f, "%1f"))
        _solver.SetPressureMultiplier(_s.pressureMultiplier * 1000);
    if (ImGui::DragFloat("Near Pressure Multiplier", &_s.nearPressureMultiplier, 0.1f, 0.1f, 500.0f, "%1f"))
        _solver.SetNearPressureMultiplier(_s.nearPressureMultiplier * 500.0f);
    
    float avg = 0.0f;
    for (float d : _solver.Densities()) avg += d;
    ImGui::Text("Avg density %.3f", avg / _solver.Densities().size());
    
    if (ImGui::DragFloat("Gravity", &_s.gravity, 0.1f, -5.0f, 5.0f, "%.1f"))
        _solver.SetGravity(_s.gravity * 10.0f);
    ImGui::DragFloat("Max velocity", &_s.maxVelocity, 1.0f, 1.0f, 100.0f, "%.1f u");
    
    if (_s.isPaused)
        _s.isPaused = !ImGui::Button("Run");
    else
        _s.isPaused = ImGui::Button("Pause");

    ImGui::Separator();
    ImGui::Text("%d FPS", GetFPS());

    ImGui::End();
    return rebuild;
}

int main()
{
    Window window({ 1280, 720 }, std::string("Confluence Visualize Pressure "));
    ImGuiLayer::Init();

    Settings settings;

    ParticleSim::Solver solver;
    Rebuild(solver, settings);

    float accumulator = 0.0f;
    constexpr float kMaxFrameDt = 1.0f / 30.0f;
    
    while (!window.ShouldClose())
    {
        ImGuiLayer::BeginFrame();
        if (DrawPanel(settings, solver))
            Rebuild(solver, settings);

        solver.SetSmoothingRadius(settings.smoothingRadius);
        
        Vector2 mousePos = GetMousePosition();
        vec2 mousePS = { mousePos.x, mousePos.y };
        vec2 mousePW = ToWorld(mousePS);
        
        bool const mouseFree = !ImGui::GetIO().WantCaptureMouse;
        
        if (settings.isPaused == false)
        {   
            ParticleSim::Interaction interaction{};
            interaction.pos    = mousePW;
            interaction.radius = settings.influenceRadius;
            interaction.strength = mouseFree && IsMouseButtonDown(MOUSE_BUTTON_LEFT)  ? -settings.influenceStrength   // push
                                 : mouseFree && IsMouseButtonDown(MOUSE_BUTTON_RIGHT) ?  settings.influenceStrength   // grab
                                 : 0.0f;
            solver.SetInteraction(interaction);
            
            accumulator += GetFrameTime();  
            accumulator = glm::clamp(accumulator, 0.0f, kMaxFrameDt);
            while (accumulator >= 0.016f)
            {
                solver.Update(0.016f);
                accumulator -= 0.016f;
            }
        }

        std::vector<vec2> const& positions = solver.Positions();
        std::vector<vec2> const& velocities = solver.Velocities();
        ParticleSim::Bounds const& bounds = solver.GetBounds();
        
        Draw::RecWF(ToScreen(bounds.Center()), bounds.Size() * kPixelsPerUnit, DARKGRAY, 2.0f);

        for (int i = 0; i < positions.size(); ++i)
        {
            vec2 pos = positions[i];
            vec2 vel = velocities[i];
            Draw::Circle(ToScreen(pos), kParticleRadius, SpeedToColor(vel, settings));
        }

        Draw::CircleWF(mousePS, settings.influenceRadius * kPixelsPerUnit, WHITE, 2.0f);
        
        BeginDrawing();
        ClearBackground(kBackground);

        Draw::Flush2D();
        ImGuiLayer::EndFrame();
        EndDrawing();
    }
    
    ImGuiLayer::Shutdown();
    return 0;
}
