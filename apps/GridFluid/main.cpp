#include <algorithm>
#include <chrono>
#include <cmath>
#include <iterator>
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
    constexpr ivec2 kWindowSize = { 1280, 800 };
    constexpr int   kGridSizes[] = { 64, 128, 256, 512 };
    constexpr char const* kGridNames = "64\0" "128\0" "256\0" "512\0";
    constexpr int   kMaxStepsPerFrame = 4;
    constexpr float kTimingSmoothing = 0.05f;
    constexpr float kMinSorWeight = 1.0f;     // 1 = Gauss-Seidel
    constexpr float kMaxSorWeight = 1.95f;    // le solveur refuse >= 2
    constexpr float kDefaultSorWeight = 1.8f;

    constexpr int kDefaultThreads = 4;
    constexpr int kDefaultBandsPerThread = 1;

    int HardwareThreads()
    {
        return static_cast<int>(std::max(1u, std::thread::hardware_concurrency()));
    }

    enum class Tool
    {
        Fluid,    // gauche = colorant + force, droit = force
        Obstacle, // gauche = poser, droit = effacer
    };

    enum class SmokeColor
    {
        Density,   // dégradé selon la densité
        Velocity,  // teinte = vitesse, intensité = densité
        Vorticity, // rotation du fluide, avec ou sans fumée : rouge = horaire, bleu = antihoraire
    };

    enum class Scene
    {
        Box,            // boîte fermée, interaction à la souris
        VortexShedding, // soufflerie : deux fumées rencontrent un disque
    };

    // Scène VortexShedding, longueurs en fraction du côté de la boîte
    constexpr float kTunnelSpeed = 0.15f;
    constexpr float kDiskX = 0.25f;
    constexpr float kDiskDiameter = 0.12f;
    constexpr float kProbeX = kDiskX + 2.5f * kDiskDiameter; // sonde du Strouhal, sur l'axe du disque
    constexpr float kSmokeWidth = 0.07f;  // largeur de chaque arrivée, de part et d'autre de l'axe

    constexpr Color kObstacleColor = { 96, 96, 108, 255 };

    struct Config
    {
        Scene        scene = Scene::Box;
        float        inflowSpeed = kTunnelSpeed; // VortexShedding seulement
        Tool         tool = Tool::Fluid;
        int          gridIndex = 1;
        float        dt = 0.1f;    // temps simulé par pas
        float        stepsPerSec = 60.0f;   // cadence réelle de l'horloge
        SolverParams solver = { .sorWeight = kDefaultSorWeight };
        bool         parallel = false;
        int          threads = std::min(kDefaultThreads, HardwareThreads());
        int          bandsPerThread = kDefaultBandsPerThread;
        float        force = 5.0f;
        float        source = 80.0f;
        int          brushRadius = 1;
        bool         paused = false;
        bool         showVelocity = false;
        SmokeColor   smokeColor = SmokeColor::Density;
        float        maxSpeed = 0.5f;    // vitesse affichée en rouge en mode SmokeColor::Velocity
        float        maxVorticity = 5.0f;    // rotation affichée à pleine couleur en mode SmokeColor::Vorticity
        bool         interpolate = true;    // affichage interpolé entre les deux derniers pas

        int CellsPerSide() const { return kGridSizes[gridIndex]; }
    };

    // Possède le pool, le dispatcher et le solveur
    class SimulationContext
    {
    public:
        explicit SimulationContext(Config const& _config) { Rebuild(_config); }

        void Rebuild(Config const& _config)
        {
            // Ordre inverse des dépendances : le solveur référence le dispatcher, qui pointe sur le pool
            m_solver.reset();
            m_dispatcher.reset();
            m_pool.reset();

            m_parallel = _config.parallel;
            m_threads = _config.threads;
            m_bands = BandsFor(_config);

            // Le thread principal traite une bande : T threads de calcul = pool de T - 1 + thread principal
            if (m_parallel && m_threads > 1)
                m_pool = std::make_unique<ThreadPool>(static_cast<std::size_t>(m_threads - 1));

            m_dispatcher = std::make_unique<BandDispatcher>(m_pool.get(), m_bands);
            m_solver = std::make_unique<Solver>(*m_dispatcher);
        }

        bool Matches(Config const& _config) const
        {
            if (m_parallel != _config.parallel)
                return false;

            // En séquentiel, les réglages de threads sont ignorés : pas de reconstruction inutile
            return !m_parallel || (m_threads == _config.threads && m_bands == BandsFor(_config));
        }

        Solver& GetSolver() { return *m_solver; }
        int Bands() const { return m_bands; }

    private:
        static int BandsFor(Config const& _config)
        {
            return _config.parallel ? _config.threads * _config.bandsPerThread : 1;
        }

        // Déclarés dans l'ordre des dépendances : détruits solveur, puis dispatcher, puis pool
        std::unique_ptr<ThreadPool>     m_pool;
        std::unique_ptr<BandDispatcher> m_dispatcher;
        std::unique_ptr<Solver>         m_solver;

        bool m_parallel = false;
        int  m_threads = 0;
        int  m_bands = 0;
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
            // floor et non troncature : un clic juste à gauche / au-dessus de la grille ne tombe pas en cellule 1
            vec2 const local = (_screen - origin) / CellSize(_cellsPerSide);
            return ivec2(static_cast<int>(std::floor(local.x)) + 1, static_cast<int>(std::floor(local.y)) + 1);
        }

        // Position écran → coordonnées continues de grille (le centre de la cellule i vaut i)
        vec2 ToGrid(vec2 _screen, int _cellsPerSide) const
        {
            vec2 const local = (_screen - origin) / CellSize(_cellsPerSide);
            return vec2(local.x + 0.5f, local.y + 0.5f);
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

        float const width = static_cast<float>(GetScreenWidth()) - kPanelWidth - 2.0f * kMargin;
        float const height = static_cast<float>(GetScreenHeight()) - 2.0f * kMargin;
        float const size = std::max(1.0f, std::min(width, height));

        return Viewport{ vec2(kPanelWidth + kMargin + (width - size) * 0.5f, kMargin + (height - size) * 0.5f), size };
    }

    // --- Souris ---

    void ApplyMouseInput(FluidGrid& _grid, Config const& _config, Viewport const& _view)
    {
        if (ImGui::GetIO().WantCaptureMouse)
            return;

        bool const addDensity = IsMouseButtonDown(MOUSE_BUTTON_LEFT);
        bool const addForce = addDensity || IsMouseButtonDown(MOUSE_BUTTON_RIGHT);
        if (!addForce)
            return;

        int const   n = _grid.CellsPerSide();
        Vector2 const m = GetMousePosition();
        Vector2 const d = GetMouseDelta();
        ivec2 const cell = _view.ToCell(vec2(m.x, m.y), n);

        // Force exprimée en pixels de déplacement, comme dans la démo de Stam.
        vec2 const force = _config.force * vec2(d.x, d.y);
        int const  r = _config.brushRadius;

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

    // Pose ou efface des obstacles le long du segment parcouru par la souris depuis l'image précédente
    void ApplyObstacleInput(FluidGrid& _grid, Config const& _config, Viewport const& _view)
    {
        if (ImGui::GetIO().WantCaptureMouse)
            return;

        bool const paint = IsMouseButtonDown(MOUSE_BUTTON_LEFT);
        bool const erase = !paint && IsMouseButtonDown(MOUSE_BUTTON_RIGHT);
        if (!paint && !erase)
            return;

        int const     n = _grid.CellsPerSide();
        Vector2 const m = GetMousePosition();
        Vector2 const d = GetMouseDelta();

        // Au premier appui, pas de segment depuis l'ancienne position
        bool const justPressed = IsMouseButtonPressed(paint ? MOUSE_BUTTON_LEFT : MOUSE_BUTTON_RIGHT);
        vec2 const to = _view.ToGrid(vec2(m.x, m.y), n);
        vec2 const from = justPressed ? to : _view.ToGrid(vec2(m.x - d.x, m.y - d.y), n);

        // Rayon 1.5 minimum : en dessous, AddSolidCircle érode tout (cellules sans voisine)
        float const baseRadius = static_cast<float>(_config.brushRadius) + 0.5f;
        float const radius = paint ? std::max(1.5f, baseRadius) : baseRadius;

        // Un échantillon toutes les demi-cellules pour ne pas laisser de trous
        float const dx = to.x - from.x;
        float const dy = to.y - from.y;
        int const   samples = 1 + static_cast<int>(std::sqrt(dx * dx + dy * dy) * 2.0f);

        for (int s = 0; s <= samples; ++s)
        {
            float const t = static_cast<float>(s) / static_cast<float>(samples);
            vec2 const  p = vec2(from.x + t * dx, from.y + t * dy);

            if (paint)
                _grid.AddSolidCircle(p, radius);
            else
                _grid.RemoveSolidCircle(p, radius);
        }

        // La gomme peut laisser des parois d'une cellule, qui fuient avec ces conditions aux limites
        if (erase)
            _grid.RemoveThinObstacles();
    }

    void AddCylinderPreset(FluidGrid& _grid)
    {
        float const n = static_cast<float>(_grid.CellsPerSide());
        _grid.AddSolidCircle(vec2(0.3f * n + 0.5f, 0.5f * n + 0.5f), std::max(2.0f, 0.08f * n));
    }

    void AddWallPreset(FluidGrid& _grid)
    {
        int const n = _grid.CellsPerSide();
        int const half = std::max(1, n / 128); // au moins 3 cellules d'épaisseur
        int const c = n / 2;
        _grid.AddSolidRect(c - half, n / 4, c + half, (3 * n) / 4);
    }

    // Écoulement uniforme de départ, avec une petite poussée transverse derrière le disque : sans elle, le sillage
    // resterait longtemps symétrique avant de se mettre à osciller
    void StartTunnelFlow(FluidGrid& _grid, float _speed)
    {
        int const   n = _grid.CellsPerSide();
        float const h = 1.0f / static_cast<float>(n);
        float const width = 0.5f * kDiskDiameter * kDiskDiameter;

        for (int j = 1; j <= n; ++j)
        {
            for (int i = 1; i <= n + 1; ++i)
                _grid.u[_grid.Index(i, j)] = _speed;

            for (int i = 1; i <= n; ++i)
            {
                float const x = (static_cast<float>(i) - 0.5f) * h - (kDiskX + kDiskDiameter);
                float const y = (static_cast<float>(j) - 0.5f) * h - 0.5f;
                _grid.v[_grid.Index(i, j)] = 0.3f * _speed * std::exp(-(x * x + y * y) / width);
            }
        }
        // Les faces des obstacles et des parois sont refermées par le solveur au premier pas
    }

    void SetupVortexShedding(FluidGrid& _grid, float _speed)
    {
        int const   n = _grid.CellsPerSide();
        float const nf = static_cast<float>(n);
        int const   half = n / 2;
        int const   rows = std::max(1, static_cast<int>(std::lround(kSmokeWidth * nf)));

        _grid.ClearObstacles();
        _grid.AddSolidCircle(vec2(kDiskX * nf + 0.5f, 0.5f * nf + 0.5f), 0.5f * kDiskDiameter * nf);

        // Deux arrivées accolées sur l'axe du disque : chacune alimente les tourbillons d'un côté
        _grid.SetWindTunnel({ .enabled = true, .inflowSpeed = _speed });
        _grid.SetInflowDensity(half - rows + 1, half, 1.0f, 0.0f);
        _grid.SetInflowDensity(half + 1, half + rows, 0.0f, 1.0f);

        StartTunnelFlow(_grid, _speed);
    }

    // Mesure la fréquence f des tourbillons et en déduit le nombre de Strouhal St = f D / U.
    // La vitesse transverse derrière le disque change de signe à chaque tourbillon : une période = deux passages
    // successifs du négatif au positif
    class StrouhalProbe
    {
    public:
        static constexpr int kPeriods = 5; // moyenne glissante

        void Reset() { *this = StrouhalProbe{}; }

        // À appeler après chaque pas de simulation
        void Sample(FluidGrid const& _grid, float _dt)
        {
            float const speed = _grid.GetWindTunnel().inflowSpeed;
            int const   cells = static_cast<int>(_grid.ObstacleCells().size());

            // Autre vitesse ou autres obstacles : les périodes déjà mesurées ne valent plus rien
            if (speed != m_speed || cells != m_obstacleCells)
            {
                Reset();
                m_speed = speed;
                m_obstacleCells = cells;
            }

            int const   n = _grid.CellsPerSide();
            float const v = _grid.CellVelocity(_grid.Index(static_cast<int>(kProbeX * static_cast<float>(n)) + 1, n / 2)).y;
            m_time += _dt;

            // Le seuil évite de compter le bruit autour de zéro comme des tourbillons
            if (v < -0.05f * speed)
                m_armed = true;

            if (m_armed && m_previous < 0.0f && v >= 0.0f)
            {
                // Instant du passage par zéro, interpolé entre les deux pas
                m_crossings.push_back(m_time - static_cast<double>(_dt * v / (v - m_previous)));
                if (m_crossings.size() > static_cast<std::size_t>(kPeriods) + 1)
                    m_crossings.erase(m_crossings.begin());
                m_armed = false;
            }
            m_previous = v;

            // Plus d'oscillation depuis longtemps (St < 0.05) : la mesure est périmée
            if (!m_crossings.empty() && (m_time - m_crossings.back()) * static_cast<double>(speed) > static_cast<double>(20.0f * kDiskDiameter))
                m_crossings.clear();
        }

        int Periods() const { return m_crossings.empty() ? 0 : static_cast<int>(m_crossings.size()) - 1; }

        // 0 tant que la moyenne n'est pas complète
        float Strouhal() const
        {
            if (Periods() < kPeriods)
                return 0.0f;

            double const period = (m_crossings.back() - m_crossings.front()) / static_cast<double>(kPeriods);
            return static_cast<float>(static_cast<double>(kDiskDiameter) / (period * static_cast<double>(m_speed)));
        }

    private:
        std::vector<double> m_crossings; // en temps simulé
        double m_time = 0.0;
        float  m_previous = 0.0f;
        float  m_speed = 0.0f;
        int    m_obstacleCells = 0;
        bool   m_armed = false;
    };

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

    // Teinte selon la vitesse (bleu → cyan → vert → jaune → rouge), fondue vers le fond selon la densité
    Color VelocityColor(float _density, float _speed, float _maxSpeed)
    {
        struct Rgb { float r, g, b; };
        constexpr Rgb kBackground = { 0.02f, 0.03f, 0.08f }; // même fond que DensityColor
        constexpr Rgb kStops[] = {
            { 0.15f, 0.30f, 1.00f },
            { 0.10f, 0.85f, 1.00f },
            { 0.20f, 0.95f, 0.35f },
            { 1.00f, 0.90f, 0.15f },
            { 1.00f, 0.20f, 0.10f },
        };
        constexpr int kSegments = static_cast<int>(std::size(kStops)) - 1;

        float const opacity = std::clamp(_density, 0.0f, 1.0f);
        float const position = std::clamp(_speed / _maxSpeed, 0.0f, 1.0f) * static_cast<float>(kSegments);
        int const   segment = std::min(static_cast<int>(position), kSegments - 1);
        float const t = position - static_cast<float>(segment);
        Rgb const& low = kStops[segment];
        Rgb const& high = kStops[segment + 1];

        auto channel = [t, opacity](float _background, float _low, float _high) {
            float const hue = _low + (_high - _low) * t;
            return static_cast<unsigned char>((_background + (hue - _background) * opacity) * 255.0f);
            };
        return Color{ channel(kBackground.r, low.r, high.r), channel(kBackground.g, low.g, high.g),
                      channel(kBackground.b, low.b, high.b), 255 };
    }

    // Vorticité dv/dx − du/dy au centre de la cellule : moyenne des quatre coins, où les différences de faces MAC sont
    // centrées. L'axe y descend à l'écran : positive = sens horaire
    float CellVorticity(FluidGrid const& _grid, std::size_t _idx)
    {
        std::size_t const stride = static_cast<std::size_t>(_grid.Stride());

        // Coin bas-gauche (indices) de la cellule _c
        auto corner = [&](std::size_t _c) {
            return (_grid.v[_c] - _grid.v[_c - 1]) - (_grid.u[_c] - _grid.u[_c - stride]);
            };

        float const sum = corner(_idx) + corner(_idx + 1) + corner(_idx + stride) + corner(_idx + stride + 1);
        return 0.25f * sum * static_cast<float>(_grid.CellsPerSide());
    }

    Color VorticityColor(float _vorticity, float _maxVorticity)
    {
        constexpr float kBackground[] = { 0.02f, 0.03f, 0.08f }; // même fond que DensityColor
        constexpr float kClockwise[] = { 1.00f, 0.25f, 0.15f }; // rouge
        constexpr float kCounterClockwise[] = { 0.20f, 0.50f, 1.00f }; // bleu

        float const  strength = std::min(std::abs(_vorticity) / _maxVorticity, 1.0f);
        float const* target = _vorticity >= 0.0f ? kClockwise : kCounterClockwise;

        auto channel = [&](int _c) {
            return static_cast<unsigned char>((kBackground[_c] + (target[_c] - kBackground[_c]) * strength) * 255.0f);
            };
        return Color{ channel(0), channel(1), channel(2), 255 };
    }

    // Mélange des deux colorants sur le fond, au prorata de leurs densités
    Color TwoSmokesColor(float _first, float _second)
    {
        constexpr float kBackground[] = { 0.02f, 0.03f, 0.08f }; // même fond que DensityColor
        constexpr float kFirst[] = { 1.00f, 0.45f, 0.10f }; // orange
        constexpr float kSecond[] = { 0.10f, 0.65f, 1.00f }; // bleu

        float const first = std::max(0.0f, _first);
        float const second = std::max(0.0f, _second);
        float const total = first + second;
        float const opacity = std::min(total, 1.0f);
        float const share = total > 0.0f ? second / total : 0.0f;

        auto channel = [&](int _c) {
            float const smoke = kFirst[_c] + (kSecond[_c] - kFirst[_c]) * share;
            return static_cast<unsigned char>((kBackground[_c] + (smoke - kBackground[_c]) * opacity) * 255.0f);
            };
        return Color{ channel(0), channel(1), channel(2), 255 };
    }

    // Copie des deux colorants avant le dernier pas, pour l'interpolation de l'affichage
    struct PreviousDensity
    {
        std::vector<float> first, second;

        void Save(FluidGrid const& _grid)
        {
            first = _grid.dens;
            if (_grid.IsOpen())
                second = _grid.dens2;
        }
    };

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
            SetTextureWrap(m_texture, TEXTURE_WRAP_CLAMP);
        }

        // Affiche previous + alpha × (dens − previous) : alpha = fraction de pas écoulée depuis le dernier pas
        void Upload(FluidGrid const& _grid, PreviousDensity const& _previous, float _alpha, Config const& _config)
        {
            bool const colorBySpeed = _config.smokeColor == SmokeColor::Velocity;
            bool const colorByVorticity = _config.smokeColor == SmokeColor::Vorticity;
            bool const twoSmokes = _grid.IsOpen();

            for (int j = 1; j <= m_cellsPerSide; ++j)
            {
                for (int i = 1; i <= m_cellsPerSide; ++i)
                {
                    std::size_t const idx = _grid.Index(i, j);
                    float const density = _previous.first[idx] + _alpha * (_grid.dens[idx] - _previous.first[idx]);
                    float const second = twoSmokes ? _previous.second[idx] + _alpha * (_grid.dens2[idx] - _previous.second[idx]) : 0.0f;

                    Color color = kObstacleColor;
                    if (!_grid.IsSolid(idx))
                    {
                        if (colorBySpeed)
                        {
                            vec2 const velocity = _grid.CellVelocity(idx);
                            float const speed = std::sqrt(velocity.x * velocity.x + velocity.y * velocity.y);
                            color = VelocityColor(density + second, speed, _config.maxSpeed);
                        }
                        else if (colorByVorticity)
                        {
                            color = VorticityColor(CellVorticity(_grid, idx), _config.maxVorticity);
                        }
                        else if (twoSmokes)
                        {
                            color = TwoSmokesColor(density, second);
                        }
                        else
                        {
                            color = DensityColor(density);
                        }
                    }

                    m_pixels[static_cast<std::size_t>(i - 1 + (j - 1) * m_cellsPerSide)] = color;
                }
            }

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
        int const n = _grid.CellsPerSide();
        int const step = std::max(1, n / kTargetArrows);
        float const scale = _view.size * 0.5f;
        float const maxLength = _view.size / static_cast<float>(n) * static_cast<float>(step);

        for (int j = step / 2 + 1; j <= n; j += step)
        {
            for (int i = step / 2 + 1; i <= n; i += step)
            {
                std::size_t const idx = _grid.Index(i, j);
                if (_grid.IsSolid(idx))
                    continue;

                // Grille MAC : vitesse au centre reconstituée depuis les faces
                vec2 const center = _view.CellCenter(i, j, n);
                vec2 dir = scale * _grid.CellVelocity(idx);

                // Borne la longueur en conservant la direction
                float const lengthSq = dir.x * dir.x + dir.y * dir.y;
                if (lengthSq > maxLength * maxLength)
                    dir = (maxLength / std::sqrt(lengthSq)) * dir;

                Draw::Line(center, center + dir, ORANGE);
            }
        }
    }

    // --- Panneau ImGui ---

    struct Stats
    {
        float  stepMs = 0.0f;
        float  stepMsPeak = 0.0f;   // pire pas sur la dernière seconde (la moyenne lissée cache les pics)
        int    stepsLastFrame = 0;
        int    lateFrames = 0;      // images où la simulation n'a pas suivi le temps réel
        float  lostMs = 0.0f;   // temps simulé abandonné au total
        double mass = 0.0;
        float  maxDivergence = 0.0f;
        int    obstacleCells = 0;
        int    thinObstacleCells = 0;
        float  strouhal = 0.0f;   // 0 = pas encore mesuré
        int    strouhalPeriods = 0;
    };

    // Actions demandées par le panneau, appliquées après sa construction
    struct PanelActions
    {
        bool reset = false; // efface les champs, garde les obstacles
        bool clearObstacles = false;
        bool addCylinder = false;
        bool addWall = false;
    };

    PanelActions DrawPanel(Config& _config, Stats const& _stats, int _bands)
    {
        PanelActions actions;

        ImGui::SetNextWindowPos(ImVec2(10.0f, 10.0f), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(320.0f, 0.0f), ImGuiCond_Always);
        ImGui::Begin("Stable Fluids", nullptr, ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize);

        // Les changements de scène et de taille sont détectés dans la boucle principale
        int scene = static_cast<int>(_config.scene);
        if (ImGui::Combo("Scene", &scene, "Boite fermee\0Vortex shedding\0"))
        {
            _config.scene = static_cast<Scene>(scene);
            _config.smokeColor = SmokeColor::Density; // les deux couleurs de fumée ne se voient que dans ce mode
        }
        if (_config.scene == Scene::VortexShedding)
            ImGui::SliderFloat("Entree", &_config.inflowSpeed, 0.05f, 0.5f, "%.2f", ImGuiSliderFlags_AlwaysClamp);

        ImGui::Combo("Grille N", &_config.gridIndex, kGridNames);

        ImGui::SeparatorText("Simulation");
        ImGui::SliderFloat("dt", &_config.dt, 0.01f, 0.5f);
        ImGui::SliderFloat("Pas / s", &_config.stepsPerSec, 10.0f, 240.0f, "%.0f");
        ImGui::SliderFloat("Viscosite", &_config.solver.viscosity, 0.0f, 0.001f, "%.5f");
        ImGui::SliderFloat("Diffusion", &_config.solver.diffusion, 0.0f, 0.001f, "%.5f");
        ImGui::SliderInt("Iterations", &_config.solver.iterations, 1, 100);

        int linear = static_cast<int>(_config.solver.linearSolver);
        if (ImGui::Combo("Solveur", &linear, "Jacobi\0Red-Black Gauss-Seidel\0"))
            _config.solver.linearSolver = static_cast<LinearSolver>(linear);

        // Jacobi sur-relaxé diverge : le poids ne s'applique qu'au rouge-noir
        if (_config.solver.linearSolver == LinearSolver::RedBlackGaussSeidel)
            ImGui::SliderFloat("SOR (w)", &_config.solver.sorWeight, kMinSorWeight, kMaxSorWeight, "%.2f", ImGuiSliderFlags_AlwaysClamp);

        ImGui::Checkbox("Advection MacCormack", &_config.solver.macCormack);

        ImGui::SeparatorText("Parallelisme");
        ImGui::Checkbox("Parallele", &_config.parallel);
        ImGui::BeginDisabled(!_config.parallel);
        ImGui::SliderInt("Threads", &_config.threads, 1, HardwareThreads());
        ImGui::SliderInt("Bandes / thread", &_config.bandsPerThread, 1, 16);
        ImGui::EndDisabled();
        ImGui::Text("%d bande(s)", _bands);

        ImGui::SeparatorText("Interaction");
        if (ImGui::RadioButton("Fluide", _config.tool == Tool::Fluid))
            _config.tool = Tool::Fluid;
        ImGui::SameLine();
        if (ImGui::RadioButton("Obstacles", _config.tool == Tool::Obstacle))
            _config.tool = Tool::Obstacle;

        if (_config.tool == Tool::Fluid)
            ImGui::TextDisabled("Gauche : colorant + force   Droit : force");
        else
            ImGui::TextDisabled("Gauche : poser   Droit : effacer");

        ImGui::SliderFloat("Force", &_config.force, 0.0f, 20.0f, "%.0f");
        ImGui::SliderFloat("Source", &_config.source, 0.0f, 500.0f, "%.0f");
        ImGui::SliderInt("Pinceau", &_config.brushRadius, 0, 10);
        ImGui::Checkbox("Pause", &_config.paused);
        ImGui::SameLine();
        ImGui::Checkbox("Fleches", &_config.showVelocity);
        ImGui::Checkbox("Affichage interpole", &_config.interpolate);

        int smokeColor = static_cast<int>(_config.smokeColor);
        if (ImGui::Combo("Couleur", &smokeColor, "Densite\0Vitesse\0Vorticite\0"))
            _config.smokeColor = static_cast<SmokeColor>(smokeColor);
        if (_config.smokeColor == SmokeColor::Velocity)
            ImGui::SliderFloat("Vitesse max", &_config.maxSpeed, 0.01f, 5.0f, "%.2f", ImGuiSliderFlags_Logarithmic | ImGuiSliderFlags_AlwaysClamp);
        else if (_config.smokeColor == SmokeColor::Vorticity)
            ImGui::SliderFloat("Rotation max", &_config.maxVorticity, 0.1f, 100.0f, "%.1f", ImGuiSliderFlags_Logarithmic | ImGuiSliderFlags_AlwaysClamp);

        actions.reset = ImGui::Button("Reinitialiser");

        ImGui::SeparatorText("Obstacles");
        actions.addCylinder = ImGui::Button("Cylindre");
        ImGui::SameLine();
        actions.addWall = ImGui::Button("Mur");
        ImGui::SameLine();
        actions.clearObstacles = ImGui::Button("Tout effacer");
        ImGui::Text("%d cellule(s) solide(s)", _stats.obstacleCells);
        if (_stats.thinObstacleCells > 0)
            ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.2f, 1.0f), "%d cellule(s) trop fine(s) : fuites", _stats.thinObstacleCells);

        ImGui::SeparatorText("Mesures");
        ImGui::Text("%d FPS   %.3f ms / pas (pire %.3f)", GetFPS(), _stats.stepMs, _stats.stepMsPeak);
        ImGui::Text("%d pas cette image", _stats.stepsLastFrame);
        if (_stats.lateFrames > 0)
            ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.2f, 1.0f), "Retard : %d image(s), %.0f ms perdus", _stats.lateFrames, _stats.lostMs);
        else
            ImGui::TextDisabled("Retard : aucun");
        if (_config.scene == Scene::VortexShedding)
        {
            if (_stats.strouhal > 0.0f)
                ImGui::Text("Strouhal : %.3f (attendu ~0.2)", _stats.strouhal);
            else
                ImGui::TextDisabled("Strouhal : mesure %d/%d", _stats.strouhalPeriods, StrouhalProbe::kPeriods);
        }
        ImGui::Text("Masse : %.2f", _stats.mass);
        ImGui::Text("max |div| interieur : %.4f", _stats.maxDivergence);

        ImGui::End();
        return actions;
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
    auto              grid = std::make_unique<FluidGrid>(config.CellsPerSide());
    DensityTexture    texture(config.CellsPerSide());
    Stats             stats;
    float             accumulator = 0.0f;

    Scene             scene = config.scene;
    PreviousDensity   previousDens;
    previousDens.Save(*grid);
    StrouhalProbe     probe;

    // Fenêtre d'une seconde pour le pire temps de pas
    float peakWindowTime = 0.0f;
    float peakWindowMax = 0.0f;

    while (!window.ShouldClose())
    {
        ImGuiLayer::BeginFrame();
        PanelActions const actions = DrawPanel(config, stats, context.Bands());

        if (grid->CellsPerSide() != config.CellsPerSide() || scene != config.scene)
        {
            bool const sceneChanged = scene != config.scene;
            scene = config.scene;

            auto rebuilt = std::make_unique<FluidGrid>(config.CellsPerSide());
            if (scene == Scene::VortexShedding)
                SetupVortexShedding(*rebuilt, config.inflowSpeed);
            else if (!sceneChanged)
                rebuilt->CopyObstaclesFrom(*grid); // nouvelle résolution : obstacles rééchantillonnés
            grid = std::move(rebuilt);

            texture.Resize(config.CellsPerSide());
            accumulator = 0.0f;
            previousDens.Save(*grid);
            probe.Reset();
        }
        else if (actions.reset)
        {
            grid->Clear();
            if (scene == Scene::VortexShedding)
                StartTunnelFlow(*grid, config.inflowSpeed);
            accumulator = 0.0f;
            previousDens.Save(*grid);
            probe.Reset();
        }

        // Réglable en direct
        if (grid->IsOpen())
            grid->SetInflowSpeed(config.inflowSpeed);

        if (actions.clearObstacles)
            grid->ClearObstacles();
        if (actions.addCylinder)
            AddCylinderPreset(*grid);
        if (actions.addWall)
            AddWallPreset(*grid);

        if (!context.Matches(config))
            context.Rebuild(config);

        Viewport const view = ComputeViewport();

        // Les obstacles s'éditent aussi en pause ; les sources, elles, ne s'accumulent pas
        if (config.tool == Tool::Obstacle)
            ApplyObstacleInput(*grid, config, view);
        else if (!config.paused)
            ApplyMouseInput(*grid, config, view);

        // Sans effet si rien n'a changé ; garde les stats et l'affichage cohérents même en pause
        grid->UpdateObstacles();

        // Horloge à pas fixe : l'accumulateur convertit le temps réel en un nombre entier de pas.
        stats.stepsLastFrame = 0;
        float const tick = 1.0f / config.stepsPerSec;
        float const frameTime = GetFrameTime();

        if (!config.paused)
        {
            // Au-delà du plafond, le temps est abandonné (sinon chaque image prendrait plus de retard) :
            // c'est un vrai ralentissement de la simulation, on le compte
            float const cap = tick * kMaxStepsPerFrame;
            float const wanted = accumulator + frameTime;
            if (wanted > cap)
            {
                ++stats.lateFrames;
                stats.lostMs += (wanted - cap) * 1000.0f;
            }
            accumulator = std::min(wanted, cap);

            int const steps = static_cast<int>(accumulator / tick);
            for (int s = 0; s < steps; ++s)
            {
                // Seul l'état précédant le dernier pas sert à l'interpolation
                if (s == steps - 1)
                    previousDens.Save(*grid);

                auto const start = std::chrono::steady_clock::now();
                context.GetSolver().Step(*grid, config.solver, config.dt);
                std::chrono::duration<float, std::milli> const elapsed = std::chrono::steady_clock::now() - start;

                if (grid->IsOpen())
                    probe.Sample(*grid, config.dt);

                stats.stepMs += (elapsed.count() - stats.stepMs) * kTimingSmoothing;
                peakWindowMax = std::max(peakWindowMax, elapsed.count());
                accumulator -= tick;
                ++stats.stepsLastFrame;
            }
        }

        peakWindowTime += frameTime;
        if (peakWindowTime >= 1.0f)
        {
            stats.stepMsPeak = peakWindowMax;
            peakWindowMax = 0.0f;
            peakWindowTime = 0.0f;
        }
        stats.mass = grid->TotalDensity();
        stats.maxDivergence = Solver::MaxDivergence(*grid, 2); // hors cellules contre les parois
        stats.obstacleCells = static_cast<int>(grid->ObstacleCells().size());
        stats.thinObstacleCells = grid->ThinObstacleCellCount();
        stats.strouhal = probe.Strouhal();
        stats.strouhalPeriods = probe.Periods();

        // Sans interpolation (ou en pause), on affiche le dernier état calculé
        float const alpha = (config.interpolate && !config.paused) ? std::clamp(accumulator / tick, 0.0f, 1.0f) : 1.0f;
        texture.Upload(*grid, previousDens, alpha, config);
        if (config.showVelocity)
            SubmitVelocityField(*grid, view);

        BeginDrawing();
        ClearBackground(Color{ 20, 20, 24, 255 });
        texture.Draw(view);
        if (grid->IsOpen()) // position de la sonde
            DrawCircleLines(static_cast<int>(view.origin.x + kProbeX * view.size), static_cast<int>(view.origin.y + 0.5f * view.size), 4.0f, WHITE);
        Draw::Flush2D();
        ImGuiLayer::EndFrame();
        EndDrawing();
    }

    return 0;
}
