#include <cmath>
#include <string>

#include <imgui.h>
#include <raylib.h>

#include "core/Types.h"
#include "core/Version.h"
#include "render/Draw.h"
#include "render/ImGuiLayer.h"
#include "render/Window.h"

// Density test scene: particles laid out on a square grid, centered on screen.

struct DensitySettings
{
    int   particleCount = 1000;
    float spacing       = 12.0f;
    float radius        = 4.0f;
    
    float smoothRadius = 10.0f;
};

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
    ImGui::DragFloat("Spacing", &_s.spacing, 0.1f, 1.0f, 100.0f, "%.1f px");
    ImGui::DragFloat("Radius", &_s.radius, 0.1f, 0.5f, 50.0f, "%.1f px");

    ImGui::Separator();
    ImGui::DragFloat("Smoothing Radius", &_s.smoothRadius, 0.2f, 1.0f, 100.0f, "%.1f px");
    
    int const side = GridSide(_s.particleCount);
    ImGui::Separator();
    ImGui::Text("Grid: %d x %d", side, side);
    ImGui::Text("%d FPS", GetFPS());

    ImGui::End();
}

static void SubmitParticles(DensitySettings const& _s)
{
    int const   side   = GridSide(_s.particleCount);
    float const extent = static_cast<float>(side - 1) * _s.spacing;   // center of first to center of last
    vec2 const  screen = { static_cast<float>(GetScreenWidth()), static_cast<float>(GetScreenHeight()) };
    vec2 const  origin = (screen - vec2(extent)) * 0.5f;              // top-left particle, so the grid is centered

    for (int i = 0; i < _s.particleCount; ++i)
    {
        vec2 const cell = { static_cast<float>(i % side), static_cast<float>(i / side) };
        Draw::Circle(origin + cell * _s.spacing, _s.radius, GRAY);
    }
}

static void DrawSmoothRadius(DensitySettings const& _s)
{
    Vector2 mousePos = GetMousePosition();
    vec2 v = { mousePos.x, mousePos.y };
    float const radius = _s.smoothRadius;
    
    Draw::CircleWF(v, radius, BLUE, 3.0f);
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
        DrawSmoothRadius(settings);

        BeginDrawing();
        ClearBackground(Color{ 30, 30, 30, 255 });
        Draw::Flush2D();
        ImGuiLayer::EndFrame();
        EndDrawing();
    }

    ImGuiLayer::Shutdown();
    return 0;
}
