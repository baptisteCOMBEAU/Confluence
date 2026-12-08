#include <algorithm>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <imgui.h>
#include <raylib.h>

#include "core/ThreadPool.h"
#include "core/Types.h"
#include "core/Version.h"
#include "grid/BandDispatcher.h"
#include "grid/FluidGrid.h"
#include "grid/Solver.h"
#include "render/Draw.h"
#include "render/ImGuiLayer.h"
#include "render/Window.h"

namespace
{
    constexpr ivec2 kWindowSize      = { 1280, 800 };
    constexpr int   kGridSizes[]     = { 64, 128, 256, 512 };
    constexpr char const* kGridNames = "64\0" "128\0" "256\0" "512\0";
    constexpr int   kMaxStepsPerFrame = 4;    // évite la spirale de la mort si un pas dépasse le budget
    constexpr float kTimingSmoothing  = 0.05f;

    // Parallélisme par défaut : chaque Run paie un coût fixe par bande (tâche, file, barrière) et un pas fait
    // ~200 Run. Avec tous les cœurs logiques × 4 bandes, ce coût dépasse le calcul jusqu'à N = 256 ; 4 threads
    // et 1 bande par thread est le meilleur compromis mesuré pour les grilles de l'app.
    constexpr int kDefaultThreads        = 4;
    constexpr int kDefaultBandsPerThread = 1;

    int HardwareThreads()
    {
        return static_cast<int>(std::max(1u, std::thread::hardware_concurrency()));
    }

    struct Config
    {
        int          gridIndex     = 1;
        float        dt            = 0.1f;    // temps simulé par pas
        float        stepsPerSec   = 60.0f;   // cadence réelle de l'horloge
        SolverParams solver        = {};
        bool         parallel      = true;
        int          threads       = std::min(kDefaultThreads, HardwareThreads());
        int          bandsPerThread = kDefaultBandsPerThread;
        float        force         = 5.0f;
        float        source        = 100.0f;
        int          brushRadius   = 2;
        bool         paused        = false;
        bool         showVelocity  = false;

        int CellsPerSide() const { return kGridSizes[gridIndex]; }
    };

    // Possède le pool, le dispatcher et le solveur
    class SimulationContext
    {
    public:
        explicit SimulationContext(Config const& _config) { Rebuild(_config); }

        void Rebuild(Config const& _config)
        {
            m_pool.reset();
            m_solver.reset();
            m_dispatcher.reset();

            m_parallel = _config.parallel;
            m_threads = _config.threads;
            m_bands = _config.parallel ? _config.threads * _config.bandsPerThread : 1;

            if (m_parallel)
                m_pool = std::make_unique<ThreadPool>(static_cast<std::size_t>(m_threads));

            m_dispatcher = std::make_unique<BandDispatcher>(m_pool.get(), m_bands);
            m_solver = std::make_unique<Solver>(*m_dispatcher);
        }

        bool Matches(Config const& _config) const
        {
            int const bands = _config.parallel ? _config.threads * _config.bandsPerThread : 1;
            return m_parallel == _config.parallel && m_threads == _config.threads && m_bands == bands;
        }

        Solver& GetSolver() { return *m_solver; }
        int Bands() const { return m_bands; }

    private:
        std::unique_ptr<BandDispatcher> m_dispatcher;
        std::unique_ptr<Solver>         m_solver;
        std::unique_ptr<ThreadPool>     m_pool;

        bool m_parallel = false;
        int  m_threads  = 0;
        int  m_bands    = 0;
    };

    // Carré centré dans la zone à droite du panneau ImGui.
    struct Viewport
    {
        vec2  origin;
        float size;

        float CellSize(int _cellsPerSide) const { return size / static_cast<float>(_cellsPerSide); }

        // Position écran → cellule (i, j) dans [1, N]
        ivec2 ToCell(vec2 _screen, int _cellsPerSide) const
        {
            vec2 const local = (_screen - origin) / CellSize(_cellsPerSide);
            return ivec2(static_cast<int>(local.x) + 1, static_cast<int>(local.y) + 1);
        }

        vec2 CellCenter(int _i, int _j, int _cellsPerSide) const
        {
            return origin + (vec2(static_cast<float>(_i), static_cast<float>(_j)) - 0.5f) * CellSize(_cellsPerSide);
        }
    };

    Viewport ComputeViewport()
    {
        constexpr float kPanelWidth = 340.0f;
        constexpr float kMargin = 10.0f;

        float const width  = static_cast<float>(GetScreenWidth()) - kPanelWidth - 2.0f * kMargin;
        float const height = static_cast<float>(GetScreenHeight()) - 2.0f * kMargin;
        float const size   = std::max(1.0f, std::min(width, height));

        return Viewport{ vec2(kPanelWidth + kMargin + (width - size) * 0.5f, kMargin + (height - size) * 0.5f), size };
    }

    // --- Input : souris → forces & sources de densité -------------------------

    void ApplyMouseInput(FluidGrid& _grid, Config const& _config, Viewport const& _view)
    {
        if (ImGui::GetIO().WantCaptureMouse)
            return;

        bool const addDensity = IsMouseButtonDown(MOUSE_BUTTON_LEFT);
        bool const addForce   = addDensity || IsMouseButtonDown(MOUSE_BUTTON_RIGHT);
        if (!addForce)
            return;

        int const   n     = _grid.CellsPerSide();
        Vector2 const m   = GetMousePosition();
        Vector2 const d   = GetMouseDelta();
        ivec2 const cell  = _view.ToCell(vec2(m.x, m.y), n);

        // Force exprimée en pixels de déplacement, comme dans la démo de Stam.
        vec2 const force = _config.force * vec2(d.x, d.y);
        int const  r     = _config.brushRadius;

        for (int dj = -r; dj <= r; ++dj)
        {
            for (int di = -r; di <= r; ++di)
            {
                if (di * di + dj * dj > r * r)
                    continue;

                _grid.AddVelocitySource(cell.x + di, cell.y + dj, force);
                if (addDensity)
                    _grid.AddDensitySource(cell.x + di, cell.y + dj, _config.source);
            }
        }
    }

    // --- Rendu ------------------------------------------------------------------

    Color DensityColor(float _density)
    {
        float const t = std::clamp(_density, 0.0f, 1.0f);
        // Dégradé bleu nuit → cyan → blanc
        auto channel = [t](float _low, float _mid, float _high) {
            float const value = t < 0.5f ? _low + (_mid - _low) * t * 2.0f : _mid + (_high - _mid) * (t - 0.5f) * 2.0f;
            return static_cast<unsigned char>(value * 255.0f);
        };
        return Color{ channel(0.02f, 0.10f, 1.0f), channel(0.03f, 0.65f, 1.0f), channel(0.08f, 0.85f, 1.0f), 255 };
    }

    class DensityTexture
    {
    public:
        explicit DensityTexture(int _cellsPerSide) { Resize(_cellsPerSide); }
        ~DensityTexture() { UnloadTexture(m_texture); }

        DensityTexture(DensityTexture const&) = delete;
        DensityTexture& operator=(DensityTexture const&) = delete;

        void Resize(int _cellsPerSide)
        {
            if (m_texture.id != 0)
                UnloadTexture(m_texture);

            m_cellsPerSide = _cellsPerSide;
            m_pixels.assign(static_cast<std::size_t>(_cellsPerSide) * static_cast<std::size_t>(_cellsPerSide), BLACK);
            Image const image = { m_pixels.data(), _cellsPerSide, _cellsPerSide, 1, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8 };
            m_texture = LoadTextureFromImage(image);
            SetTextureFilter(m_texture, TEXTURE_FILTER_BILINEAR);
        }

        void Upload(FluidGrid const& _grid)
        {
            for (int j = 1; j <= m_cellsPerSide; ++j)
                for (int i = 1; i <= m_cellsPerSide; ++i)
                    m_pixels[static_cast<std::size_t>(i - 1 + (j - 1) * m_cellsPerSide)] = DensityColor(_grid.dens[_grid.Index(i, j)]);

            UpdateTexture(m_texture, m_pixels.data());
        }

        void Draw(Viewport const& _view) const
        {
            Rectangle const src = { 0.0f, 0.0f, static_cast<float>(m_cellsPerSide), static_cast<float>(m_cellsPerSide) };
            Rectangle const dst = { _view.origin.x, _view.origin.y, _view.size, _view.size };
            DrawTexturePro(m_texture, src, dst, Vector2{ 0.0f, 0.0f }, 0.0f, WHITE);
        }

    private:
        int                m_cellsPerSide = 0;
        std::vector<Color> m_pixels;
        Texture2D          m_texture = {};
    };

    void SubmitVelocityField(FluidGrid const& _grid, Viewport const& _view)
    {
        constexpr int kTargetArrows = 32;   // ~32×32 flèches quelle que soit la résolution
        int const     n     = _grid.CellsPerSide();
        int const     step  = std::max(1, n / kTargetArrows);
        float const   scale = _view.size * 0.5f;

        for (int j = step / 2 + 1; j <= n; j += step)
        {
            for (int i = step / 2 + 1; i <= n; i += step)
            {
                std::size_t const idx    = _grid.Index(i, j);
                vec2 const        center = _view.CellCenter(i, j, n);
                Draw::Line(center, center + scale * vec2(_grid.u[idx], _grid.v[idx]), ORANGE);
            }
        }
    }

    // --- Panneau ImGui ------------------------------------------------------------

    struct Stats
    {
        float  stepMs       = 0.0f;
        int    stepsLastFrame = 0;
        double mass         = 0.0;
        float  maxDivergence = 0.0f;
    };

    // Renvoie true si la grille doit être réinitialisée.
    bool DrawPanel(Config& _config, Stats const& _stats, int _bands)
    {
        ImGui::SetNextWindowPos(ImVec2(10.0f, 10.0f), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(320.0f, 0.0f), ImGuiCond_Always);
        ImGui::Begin("Stable Fluids", nullptr, ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize);

        bool reset = ImGui::Combo("Grille N", &_config.gridIndex, kGridNames);

        ImGui::SeparatorText("Simulation");
        ImGui::SliderFloat("dt", &_config.dt, 0.01f, 0.5f);
        ImGui::SliderFloat("Pas / s", &_config.stepsPerSec, 10.0f, 240.0f, "%.0f");
        ImGui::SliderFloat("Viscosite", &_config.solver.viscosity, 0.0f, 0.001f, "%.5f");
        ImGui::SliderFloat("Diffusion", &_config.solver.diffusion, 0.0f, 0.001f, "%.5f");
        ImGui::SliderInt("Iterations", &_config.solver.iterations, 1, 100);

        int linear = static_cast<int>(_config.solver.linearSolver);
        if (ImGui::Combo("Solveur", &linear, "Jacobi\0Red-Black Gauss-Seidel\0"))
            _config.solver.linearSolver = static_cast<LinearSolver>(linear);

        ImGui::SeparatorText("Parallelisme");
        ImGui::Checkbox("Parallele", &_config.parallel);
        ImGui::BeginDisabled(!_config.parallel);
        ImGui::SliderInt("Threads", &_config.threads, 1, HardwareThreads());
        ImGui::SliderInt("Bandes / thread", &_config.bandsPerThread, 1, 16);
        ImGui::EndDisabled();
        ImGui::Text("%d bande(s)", _bands);

        ImGui::SeparatorText("Interaction");
        ImGui::SliderFloat("Force", &_config.force, 0.0f, 20.0f, "%.0f");
        ImGui::SliderFloat("Source", &_config.source, 0.0f, 500.0f, "%.0f");
        ImGui::SliderInt("Pinceau", &_config.brushRadius, 0, 10);
        ImGui::Checkbox("Pause", &_config.paused);
        ImGui::SameLine();
        ImGui::Checkbox("Vitesse", &_config.showVelocity);
        reset |= ImGui::Button("Reinitialiser");

        ImGui::SeparatorText("Mesures");
        ImGui::Text("%d FPS   %.3f ms / pas", GetFPS(), _stats.stepMs);
        ImGui::Text("%d pas cette image", _stats.stepsLastFrame);
        ImGui::Text("Masse : %.2f", _stats.mass);
        ImGui::Text("max |div| interieur : %.4f", _stats.maxDivergence);

        ImGui::End();
        return reset;
    }

    // RAII : le contexte ImGui est détruit avant la fenêtre, même en cas d'exception.
    struct ImGuiScope
    {
        ImGuiScope() { ImGuiLayer::Init(); }
        ~ImGuiScope() { ImGuiLayer::Shutdown(); }

        ImGuiScope(ImGuiScope const&) = delete;
        ImGuiScope& operator=(ImGuiScope const&) = delete;
    };
}

int main()
{
    Window window(kWindowSize, std::string("Confluence Grid Fluid ") + GetVersionString());
    SetWindowState(FLAG_WINDOW_RESIZABLE);
    ImGuiScope imgui;

    Config            config;
    SimulationContext context(config);
    auto              grid    = std::make_unique<FluidGrid>(config.CellsPerSide());
    DensityTexture    texture(config.CellsPerSide());
    Stats             stats;
    float             accumulator = 0.0f;

    while (!window.ShouldClose())
    {
        ImGuiLayer::BeginFrame();
        bool const reset = DrawPanel(config, stats, context.Bands());

        if (reset || grid->CellsPerSide() != config.CellsPerSide())
        {
            grid = std::make_unique<FluidGrid>(config.CellsPerSide());
            texture.Resize(config.CellsPerSide());
            accumulator = 0.0f;
        }
        if (!context.Matches(config))
            context.Rebuild(config);

        Viewport const view = ComputeViewport();
        // En pause, aucun pas ne consomme les sources : on n'en accumule pas (injection massive à la reprise).
        if (!config.paused)
            ApplyMouseInput(*grid, config, view);

        // Horloge à pas fixe : l'accumulateur convertit le temps réel en un nombre entier de pas.
        stats.stepsLastFrame = 0;
        if (!config.paused)
        {
            float const tick = 1.0f / config.stepsPerSec;
            accumulator = std::min(accumulator + GetFrameTime(), tick * kMaxStepsPerFrame);

            while (accumulator >= tick)
            {
                auto const start = std::chrono::steady_clock::now();
                context.GetSolver().Step(*grid, config.solver, config.dt);
                std::chrono::duration<float, std::milli> const elapsed = std::chrono::steady_clock::now() - start;

                stats.stepMs += (elapsed.count() - stats.stepMs) * kTimingSmoothing;
                accumulator -= tick;
                ++stats.stepsLastFrame;
            }
        }
        stats.mass          = grid->TotalDensity();
        stats.maxDivergence = Solver::MaxDivergence(*grid, 2); // hors cellules contre les parois

        texture.Upload(*grid);
        if (config.showVelocity)
            SubmitVelocityField(*grid, view);

        BeginDrawing();
        ClearBackground(Color{ 20, 20, 24, 255 });
        texture.Draw(view);
        Draw::Flush2D();
        ImGuiLayer::EndFrame();
        EndDrawing();
    }

    return 0;
}
