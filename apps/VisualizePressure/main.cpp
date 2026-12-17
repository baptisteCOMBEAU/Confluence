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

    constexpr Color kLowDensity    = { 0, 121, 241, 255 };   // blue: below target
    constexpr Color kTargetDensity = { 245, 245, 245, 255 }; // white: at target
    constexpr Color kHighDensity   = { 230, 41, 55, 255 };   // red: above target
}

struct Settings
{
    int   particleCount   = 500;
    int   seed            = 42;
    vec2  boundsSize      = { 80.0f, 45.0f };
    float smoothingRadius = 3.0f;
    
    float targetDensity       = 0.1f;
    float pressureMultiplier  = 50.0f;

    int   texelsPerUnit       = 10; // density texture resolution
    
    bool  isPaused = true;
    float gravity = 0.0f;

    bool operator==(Settings const&) const = default;
};

static ThreadPool& TexturePool()
{
    static ThreadPool texturePool;
    return texturePool;
}

static vec2 ToScreen(vec2 _world)
{
    vec2 const screenCenter = { static_cast<float>(GetScreenWidth()) * 0.5f, static_cast<float>(GetScreenHeight()) * 0.5f };
    return screenCenter + _world * kPixelsPerUnit;
}

static Color GetInterpolatedColor(Settings const& _s, float _density)
{
    float const target = _s.targetDensity;

    if (_density < target)
        return ColorLerp(kLowDensity, kTargetDensity, glm::clamp(_density / target, 0.0f, 1.0f));

    return ColorLerp(kTargetDensity, kHighDensity, glm::clamp((_density - target) / target, 0.0f, 1.0f));
}

static void BuildTexture(Settings const& _s, ParticleSim::Solver const& _solver, Texture& _texture)
{
    ParticleSim::Bounds const& bounds = _solver.GetBounds();
    vec2 const size = bounds.Size();

    int const width  = glm::max(1, static_cast<int>(std::ceil(size.x * static_cast<float>(_s.texelsPerUnit))));
    int const height = glm::max(1, static_cast<int>(std::ceil(size.y * static_cast<float>(_s.texelsPerUnit))));
    vec2 const resolution = { static_cast<float>(width), static_cast<float>(height) };

    std::vector<Color> pixels(static_cast<std::size_t>(width) * static_cast<std::size_t>(height));
    TexturePool().ParallelFor(0, static_cast<std::size_t>(height), [&](std::size_t row)
    {
        int y = static_cast<int>(row);
        for (int x = 0; x < width; ++x)
        {
            vec2 const uv     = (vec2(static_cast<float>(x), static_cast<float>(y)) + 0.5f) / resolution;
            vec2 const sample = bounds.min + uv * size;
            pixels[static_cast<std::size_t>(y * width + x)] = GetInterpolatedColor(_s, _solver.DensityAt(sample));
        }
    });

    if (_texture.id == 0 || _texture.width != width || _texture.height != height)
    {
        if (_texture.id != 0)
            UnloadTexture(_texture);

        Image const image = { pixels.data(), width, height, 1, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8 };
        _texture = LoadTextureFromImage(image);
        SetTextureFilter(_texture, TEXTURE_FILTER_BILINEAR);
    }
    else
    {
        UpdateTexture(_texture, pixels.data());
    }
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
    _solver.SetPressureMultiplier(_s.pressureMultiplier);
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
    rebuild |= ImGui::DragInt("Seed", &_s.seed);
    rebuild |= ImGui::DragFloat2("Bounds", &_s.boundsSize.x, 0.5f, 5.0f, 200.0f, "%.0f u");
    if (ImGui::DragFloat("Smoothing Radius", &_s.smoothingRadius, 0.05f, 0.5f, 20.0f, "%.2f u"))
        _solver.SetSmoothingRadius(_s.smoothingRadius);

    ImGui::Separator();
    if (ImGui::DragFloat("Target Density", &_s.targetDensity, 0.001f, 0.001f, 1.000f, "%.3f"))
        _solver.SetTargetDensity(_s.targetDensity);
    if (ImGui::DragFloat("Pressure Multiplier", &_s.pressureMultiplier, 1.0f, 0.1f, 500.0f, "%1f"))
        _solver.SetPressureMultiplier(_s.pressureMultiplier * 1000);
    ImGui::DragInt("Texels Per Unit", &_s.texelsPerUnit, 0.1f, 1, 16);
    
    if (ImGui::DragFloat("Gravity", &_s.gravity, 0.1f, -5.0f, 5.0f, "%.1f"))
        _solver.SetGravity(_s.gravity * 10.0f);
    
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

    Texture texture{};
    Settings builtSettings;
    bool textureDirty = true;

    float accumulator = 0.0f;
    
    solver.UpdateSpatialLookup();
    
    while (!window.ShouldClose())
    {
        ImGuiLayer::BeginFrame();
        if (DrawPanel(settings, solver))
            Rebuild(solver, settings);

        solver.SetSmoothingRadius(settings.smoothingRadius);
        
        if (settings.isPaused == false)
        {
            accumulator += GetFrameTime();  
            while (accumulator >= 0.016f)
            {
                solver.Update(0.016f);
                accumulator -= 0.016f;
            }
            textureDirty = true;
        }
        
        // Particles don't move in this scene: only resample the density when a setting changed
        if (textureDirty || settings != builtSettings)
        {
            BuildTexture(settings, solver, texture);
            builtSettings = settings;
            textureDirty  = false;
        }

        std::vector<vec2> const& positions = solver.Positions();
        ParticleSim::Bounds const& bounds = solver.GetBounds();
        
        Draw::RecWF(ToScreen(bounds.Center()), bounds.Size() * kPixelsPerUnit, DARKGRAY, 2.0f);

        for (vec2 const& p : positions)
            Draw::Circle(ToScreen(p), kParticleRadius, kParticle);

        BeginDrawing();
        ClearBackground(kBackground);

        // Under the particles: drawn before the queued 2D shapes are flushed
        vec2 const texPos  = ToScreen(bounds.min);
        vec2 const texSize = bounds.Size() * kPixelsPerUnit;
        DrawTexturePro(texture,
                       { 0.0f, 0.0f, static_cast<float>(texture.width), static_cast<float>(texture.height) },
                       { texPos.x, texPos.y, texSize.x, texSize.y },
                       { 0.0f, 0.0f }, 0.0f, WHITE);

        Draw::Flush2D();
        ImGuiLayer::EndFrame();
        EndDrawing();
    }

    UnloadTexture(texture);
    ImGuiLayer::Shutdown();
    return 0;
}
