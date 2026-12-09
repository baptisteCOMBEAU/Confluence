#include <random>
#include <string>
#include <vector>

#include <imgui.h>
#include <raylib.h>

#include "core/Types.h"
#include "core/Version.h"
#include "render/Draw.h"
#include "render/ImGuiLayer.h"
#include "render/Window.h"

// Visualize smooth radius scene: a fixed number of particles scattered at random inside a fixed zone.
// Each particle draws a gradient circle the size of the smoothing radius, so overlaps show where density is high.
// The simulation runs in world units; pixelsPerUnit converts to screen space only when drawing.

namespace
{
    constexpr int      kParticleCount  = 1000;
    constexpr vec2     kZoneSize       = { 80.0f, 45.0f };
    constexpr unsigned kSeed           = 42;

    constexpr float    kPixelsPerUnit  = 14.0f;
    constexpr float    kParticleRadius = 3.0f;    // px, display only
}

struct Settings
{
    float smoothingRadius = 3.0f;
    Color influenceInner  = { 0, 121, 241, 90 };
    Color influenceOuter  = { 0, 121, 241, 0 };
};

static std::vector<vec3> GenerateParticles(int _count, vec2 _zoneSize, unsigned _seed)
{
    std::mt19937 rng(_seed);
    std::uniform_real_distribution<float> x(-_zoneSize.x * 0.5f, _zoneSize.x * 0.5f);
    std::uniform_real_distribution<float> y(-_zoneSize.y * 0.5f, _zoneSize.y * 0.5f);

    std::vector<vec3> particles;
    particles.reserve(static_cast<size_t>(_count));
    for (int i = 0; i < _count; ++i)
    {
        particles.push_back(vec3(x(rng), y(rng), 0.0f));
    }
    return particles;
}

static vec2 ToScreen(vec2 _world)
{
    vec2 const screenCenter = { static_cast<float>(GetScreenWidth()) * 0.5f, static_cast<float>(GetScreenHeight()) * 0.5f };
    return screenCenter + _world * kPixelsPerUnit;
}

static void DrawPanel(std::vector<vec3> const& _particles, Settings& _s)
{
    ImGui::SetNextWindowPos(ImVec2(10.0f, 10.0f), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(260.0f, 0.0f), ImGuiCond_FirstUseEver);
    ImGui::Begin("Visualize Smooth Radius");

    ImGui::Text("Particles: %d", static_cast<int>(_particles.size()));
    ImGui::Text("Zone: %.0f x %.0f u", kZoneSize.x, kZoneSize.y);
    ImGui::Text("Seed: %u", kSeed);
    ImGui::Separator();

    ImGui::DragFloat("Smoothing Radius", &_s.smoothingRadius, 0.05f, 0.1f, 30.0f, "%.2f u");

    ImGui::Separator();
    ImGui::Text("%d FPS", GetFPS());

    ImGui::End();
}

static void SubmitParticles(std::vector<vec3> const& _particles, Settings const& _s)
{
    float const influenceRadius = _s.smoothingRadius * kPixelsPerUnit;
    
    for (vec3 const& p : _particles)
    {
        Draw::Circle(ToScreen(vec2(p)), influenceRadius, _s.influenceInner, _s.influenceOuter);
    }

    for (vec3 const& p : _particles)
    {
        Draw::Circle(ToScreen(vec2(p)), kParticleRadius, WHITE);
    }

    Draw::RecWF(ToScreen(vec2(0.0f)), kZoneSize * kPixelsPerUnit, DARKGRAY, 2.0f);
}

int main()
{
    Window window({ 1280, 720 }, std::string("Confluence Visualize Smooth Radius ") + GetVersionString());
    ImGuiLayer::Init();

    std::vector<vec3> const particles = GenerateParticles(kParticleCount, kZoneSize, kSeed);
    Settings settings;

    
    while (!window.ShouldClose())
    {
        ImGuiLayer::BeginFrame();
        DrawPanel(particles, settings);

        SubmitParticles(particles, settings);

        BeginDrawing();
        ClearBackground(Color{ 30, 30, 30, 255 });
        BeginBlendMode(BLEND_ADDITIVE);
        Draw::Flush2D();
        EndBlendMode();
        ImGuiLayer::EndFrame();
        EndDrawing();
    }

    ImGuiLayer::Shutdown();
    return 0;
}
