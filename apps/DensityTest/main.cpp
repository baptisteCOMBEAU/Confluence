#include <cmath>
#include <string>

#include <imgui.h>
#include <raylib.h>

#include "core/Types.h"
#include "core/Version.h"
#include "particle-sim/helpers.hpp"
#include "render/Draw.h"
#include "render/ImGuiLayer.h"
#include "render/Window.h"

// Density test scene: particles laid out on a square grid, centered on screen.

struct DensitySettings
{
    int   particleCount = 1000;
    float spacing       = 1.0f;
    float radius        = 4.0f;
    float pixelsPerUnit = 12.0f;

    float smoothRadius    = 3.0f;
    bool  visualizeRadius = false;
};

std::vector<vec3> particles;
float density = 0.0f;

// Smallest square grid that fits every particle: 1000 → 32 x 32, last row partly filled.
static int GridSide(int _count)
{
    return static_cast<int>(std::ceil(std::sqrt(static_cast<float>(_count))));
}

static void DrawPanel(DensitySettings& _s)
{
    ImGui::SetNextWindowPos(ImVec2(10.0f, 10.0f), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(300.0f, 0.0f), ImGuiCond_FirstUseEver);
    ImGui::Begin("Density Test");

    ImGui::DragInt("Particles", &_s.particleCount, 10.0f, 1, 20000);
    ImGui::DragFloat("Spacing", &_s.spacing, 0.01f, 0.1f, 10.0f, "%.2f u");
    ImGui::DragFloat("Radius", &_s.radius, 0.1f, 0.5f, 50.0f, "%.1f px");
    ImGui::DragFloat("Zoom", &_s.pixelsPerUnit, 0.1f, 1.0f, 100.0f, "%.1f px/u");

    ImGui::Separator();
    ImGui::DragFloat("Smoothing Radius", &_s.smoothRadius, 0.05f, 0.1f, 30.0f, "%.2f u");
    ImGui::Checkbox("Visualize Radius", &_s.visualizeRadius);

    int const side = GridSide(_s.particleCount);
    ImGui::Separator();
    ImGui::Text("Grid: %d x %d", side, side);
    ImGui::Text("Density: %.4f (expected ~%.4f)", density, 1.0f / (_s.spacing * _s.spacing));
    ImGui::Text("%d FPS", GetFPS());

    ImGui::End();
}

static void SubmitParticles(DensitySettings const& _s)
{
    int const   side   = GridSide(_s.particleCount);
    float const extent = static_cast<float>(side - 1) * _s.spacing;
    vec2 const  center = vec2(extent * 0.5f);
    
    vec2 const screenCenter = { static_cast<float>(GetScreenWidth()) * 0.5f, static_cast<float>(GetScreenHeight()) * 0.5f };
    auto const toScreen     = [&](vec2 _world) { return screenCenter + (_world - center) * _s.pixelsPerUnit; };

    particles.clear();
    for (int i = 0; i < _s.particleCount; ++i)
    {
        vec2 const cell = { static_cast<float>(i % side), static_cast<float>(i / side) };
        particles.push_back(vec3(cell * _s.spacing, 0.0f));
    }

    density = 0.0f;
    ParticleSim::Density(vec3(center, 0.0f), _s.smoothRadius, particles, density);

    for (vec3 const& p : particles)
    {
        vec2 const  pos = vec2(p);
        Color const c   = glm::distance(center, pos) < _s.smoothRadius ? SKYBLUE : GRAY;
        Draw::Circle(toScreen(pos), _s.radius, c);
    }

    float const screenRadius = _s.smoothRadius * _s.pixelsPerUnit;
    Draw::CircleWF(screenCenter, screenRadius, BLUE, 3.0f);

    if (_s.visualizeRadius)
    {
        Draw::Circle(screenCenter, screenRadius, WHITE, Color{ 0, 0, 0, 0 });
    }

    Draw::Text({ 350.0f, 50.0f }, std::to_string(density), ORANGE);
}

int main()
{
    Window window({ 1280, 720 }, std::string("Confluence Density Test ") + GetVersionString());
    ImGuiLayer::Init();

    DensitySettings settings;

    while (!window.ShouldClose())
    {
        ImGuiLayer::BeginFrame();
        DrawPanel(settings);

        SubmitParticles(settings);

        BeginDrawing();
        ClearBackground(Color{ 30, 30, 30, 255 });
        Draw::Flush2D();
        ImGuiLayer::EndFrame();
        EndDrawing();
    }

    ImGuiLayer::Shutdown();
    return 0;
}
