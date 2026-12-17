// Confluence-Bench-Grid : benchmarks sans affichage du solveur sur grille, dans les conditions de l'application
//
//   Confluence-Bench-Grid [all|scaling|convergence|breakdown|simd] [options]
//
//   scaling       gain apporté par les threads, et coût de leur synchronisation
//   convergence   divergence restante et durée du pas selon le nombre d'itérations
//   breakdown     part de la pression dans un pas
//   simd          gain de la version SIMD des lignes de pression sur la version scalaire
//
//   --sizes 128,256,512      tailles de grille (scaling, breakdown, simd)
//   --threads 2,3,4,8        nombres de threads comparés au séquentiel, 8 au maximum (scaling)
//   --rate 60                pas par seconde (scaling, breakdown) ; 0 = sans pause
//   --out DIR                dossier des CSV (défaut : dossier courant)
//
// Le déterminisme (parallèle == séquentiel) est vérifié par GridTests

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "GridFluid/AppConfig.h"
#include "core/ThreadPool.hpp"
#include "core/Types.h"
#include "grid/BandDispatcher.h"
#include "grid/FluidGrid.h"
#include "grid/PressureRow.h"
#include "grid/Solver.h"

namespace
{
    using Clock = std::chrono::steady_clock;

    constexpr float kDt = 0.1f; // comme l'application
    constexpr int kWarmupSteps = 20;
    constexpr int kMeasuredSteps = 100;
    constexpr int kBandsPerThread[] = { 1, 4 };

    double ElapsedMs(Clock::time_point _start)
    {
        return std::chrono::duration<double, std::milli>(Clock::now() - _start).count();
    }

    // --- Options ---

    struct Options
    {
        std::string           mode        = "all";
        std::vector<int>      sizes       = { 128, 256, 512 };
        std::vector<int>      threads     = { 2, 3, 4, 8 };
        int                   stepsPerSec = 60;
        std::filesystem::path outDir      = ".";
    };

    int ParseInt(std::string const& _text, int _min)
    {
        int value = 0;
        char const* const end = _text.data() + _text.size();
        auto const [parsed, error] = std::from_chars(_text.data(), end, value);

        if (error != std::errc{} || parsed != end || value < _min)
            throw std::invalid_argument("Entier invalide (minimum " + std::to_string(_min) + ") : '" + _text + "'");
        return value;
    }

    std::vector<int> ParseIntList(std::string const& _text, int _min)
    {
        std::vector<int> values;
        std::stringstream stream(_text);

        for (std::string item; std::getline(stream, item, ',');)
            values.push_back(ParseInt(item, _min));

        if (values.empty())
            throw std::invalid_argument("Liste vide");
        return values;
    }

    Options ParseOptions(int _argc, char** _argv)
    {
        constexpr int kMinSize = 16; // le scénario a besoin de place pour ses obstacles

        Options options;
        int arg = 1;
        if (arg < _argc && _argv[arg][0] != '-')
            options.mode = _argv[arg++];

        if (options.mode != "all" && options.mode != "scaling" && options.mode != "convergence" && options.mode != "breakdown"
            && options.mode != "simd")
            throw std::invalid_argument("Mode inconnu : " + options.mode);

        for (; arg < _argc; arg += 2)
        {
            std::string const name = _argv[arg];
            if (arg + 1 >= _argc)
                throw std::invalid_argument("Valeur manquante pour " + name);
            std::string const value = _argv[arg + 1];

            if      (name == "--sizes")   options.sizes = ParseIntList(value, kMinSize);
            else if (name == "--threads") options.threads = ParseIntList(value, 2);
            else if (name == "--rate")    options.stepsPerSec = ParseInt(value, 0);
            else if (name == "--out")     options.outDir = value;
            else throw std::invalid_argument("Option inconnue : " + name);
        }

        if (std::any_of(options.threads.begin(), options.threads.end(), [](int _threads) { return _threads > kMaxThreads; }))
            throw std::invalid_argument("Au plus " + std::to_string(kMaxThreads) + " threads");
        return options;
    }

    std::ofstream OpenCsv(Options const& _options, char const* _name, char const* _header)
    {
        std::filesystem::create_directories(_options.outDir);
        std::filesystem::path const path = _options.outDir / _name;

        std::ofstream file(path);
        if (!file)
            throw std::runtime_error("Impossible d'ecrire " + path.string());

        file << _header << '\n';
        std::printf("  -> %s\n", path.string().c_str());
        return file;
    }

    // --- Pool + dispatcher + solveur ---

    struct Parallelism
    {
        int threads = 1;
        int bandsPerThread = 1;
    };

    class Context
    {
    public:
        explicit Context(Parallelism _parallelism)
            // Le thread appelant traite une bande : T threads de calcul = pool de T - 1 + thread principal
            : m_pool(_parallelism.threads > 1 ? std::make_unique<ThreadPool>(static_cast<std::size_t>(_parallelism.threads - 1)) : nullptr)
            , m_dispatcher(m_pool.get(), _parallelism.threads * _parallelism.bandsPerThread)
            , m_solver(m_dispatcher)
        {
        }

        Solver& GetSolver() { return m_solver; }
        BandDispatcher& Dispatcher() { return m_dispatcher; }

    private:
        // L'ordre compte : le solveur référence le dispatcher, qui pointe sur le pool
        std::unique_ptr<ThreadPool> m_pool;
        BandDispatcher              m_dispatcher;
        Solver                      m_solver;
    };

    // --- Scénario reproductible ---

    SolverParams AppParams()
    {
        SolverParams params;
        params.sorWeight = kDefaultSorWeight;
        return params;
    }

    // Un cylindre au centre et un mur épais
    void AddObstacles(FluidGrid& _grid)
    {
        int const   n  = _grid.CellsPerSide();
        float const nf = static_cast<float>(n);

        _grid.AddSolidCircle(vec2(0.5f * nf + 0.5f), std::max(2.0f, 0.08f * nf));

        int const wallX = (3 * n) / 4;
        _grid.AddSolidRect(wallX, n / 8, wallX + std::max(2, n / 64), (3 * n) / 8);
        _grid.RemoveThinObstacles();
    }

    // Deux émetteurs à direction oscillante, indépendants du temps réel
    void InjectSources(FluidGrid& _grid, int _step)
    {
        int const   n      = _grid.CellsPerSide();
        float const nf     = static_cast<float>(n);
        float const phase  = 0.05f * static_cast<float>(_step);
        int const   radius = std::max(1, n / 64);

        struct Emitter { vec2 position; vec2 velocity; };
        Emitter const emitters[] = {
            { vec2(0.15f, 0.50f), vec2( 1.0f, 0.5f * std::sin(phase)) },
            { vec2(0.85f, 0.70f), vec2(-1.0f, 0.5f * std::cos(phase)) },
        };

        for (Emitter const& emitter : emitters)
        {
            int const ci = 1 + static_cast<int>(emitter.position.x * (nf - 1.0f));
            int const cj = 1 + static_cast<int>(emitter.position.y * (nf - 1.0f));

            for (int j = cj - radius; j <= cj + radius; ++j)
            {
                for (int i = ci - radius; i <= ci + radius; ++i)
                {
                    _grid.AddDensitySource(i, j, 100.0f);
                    _grid.AddVelocitySource(i, j, emitter.velocity);
                }
            }
        }
    }

    // --- Mesure ---

    struct Summary
    {
        double median = 0.0;
        double p90    = 0.0;
    };

    Summary Summarize(std::vector<double> _samples)
    {
        std::sort(_samples.begin(), _samples.end());
        auto const at = [&](double _q) { return _samples[static_cast<std::size_t>(_q * static_cast<double>(_samples.size() - 1))]; };
        return { at(0.5), at(0.9) };
    }

    // Espace les pas comme l'application : les threads du pool s'endorment entre deux pas
    class Pacer
    {
    public:
        explicit Pacer(int _stepsPerSec)
            : m_period(_stepsPerSec > 0 ? Clock::duration(std::chrono::seconds(1)) / _stepsPerSec : Clock::duration::zero())
            , m_next(Clock::now())
        {
        }

        void Wait()
        {
            // En retard : on repart de maintenant au lieu d'enchaîner les pas pour rattraper
            m_next = std::max(m_next + m_period, Clock::now());
            std::this_thread::sleep_until(m_next);
        }

    private:
        Clock::duration   m_period;
        Clock::time_point m_next;
    };

    // Déroule le scénario à la cadence demandée. _measure(grille) est appelé à chaque pas, sources injectées,
    // et doit avancer la simulation ; _onWarm() est appelé une fois, entre la chauffe et les pas mesurés
    template <typename Measure, typename OnWarm>
    void RunScenario(int _n, int _stepsPerSec, Measure&& _measure, OnWarm&& _onWarm)
    {
        FluidGrid grid(_n);
        AddObstacles(grid);
        Pacer pacer(_stepsPerSec);

        for (int step = 0; step < kWarmupSteps + kMeasuredSteps; ++step)
        {
            if (step == kWarmupSteps)
                _onWarm();

            pacer.Wait();
            InjectSources(grid, step);
            _measure(grid);
        }
    }

    // --- 1 et 2. Montée en charge et coût de la synchronisation ---

    struct StepCost
    {
        Summary       time;
        std::uint64_t runsPerStep = 0; // une synchronisation par Run
    };

    StepCost MeasureStep(int _n, Parallelism _parallelism, int _stepsPerSec)
    {
        Context context(_parallelism);
        std::vector<double> samples;
        std::uint64_t runsBefore = 0;

        RunScenario(_n, _stepsPerSec,
            [&](FluidGrid& _grid)
            {
                auto const start = Clock::now();
                context.GetSolver().Step(_grid, AppParams(), kDt);
                samples.push_back(ElapsedMs(start));
            },
            [&]
            {
                samples.clear();
                runsBefore = context.Dispatcher().RunCount();
            });

        return { Summarize(std::move(samples)), (context.Dispatcher().RunCount() - runsBefore) / kMeasuredSteps };
    }

    // Coût moyen d'un Run à kernel vide. Simple estimation de la synchronisation : sans calcul, les threads se disputent
    // la file du pool en permanence, donc plus que pendant un vrai pas
    double EmptyRunMs(Parallelism _parallelism)
    {
        constexpr int kWarmupRuns = 200;
        constexpr int kRuns       = 5000;
        constexpr int kRows       = 128; // sans effet sur un kernel vide

        Context context(_parallelism);
        BandDispatcher::Kernel const empty = [](int, int) {};

        for (int run = 0; run < kWarmupRuns; ++run)
            context.Dispatcher().Run(kRows, empty);

        auto const start = Clock::now();
        for (int run = 0; run < kRuns; ++run)
            context.Dispatcher().Run(kRows, empty);
        return ElapsedMs(start) / kRuns;
    }

    bool IsAppPreset(int _n, Parallelism _parallelism)
    {
        return std::any_of(std::begin(kGridPresets), std::end(kGridPresets), [&](GridPreset const& _preset) {
            return _preset.cellsPerSide == _n && _preset.threads == _parallelism.threads
                && _preset.bandsPerThread == _parallelism.bandsPerThread;
        });
    }

    void BenchScaling(Options const& _options)
    {
        std::printf("\n=== Montee en charge (%d pas/s, 0 = sans pause) ===\n", _options.stepsPerSec);
        std::printf("sync : cout estime avec des bandes vides, peut depasser le pas a 8 threads ; * : reglage de l'application\n");
        std::ofstream csv = OpenCsv(_options, "bench_scaling.csv",
                                    "n,threads,bands_per_thread,median_ms,p90_ms,speedup,sync_ms,runs_per_step,app_preset,rate");

        // Le coût d'un Run vide ne dépend pas de N : mesuré une fois par configuration
        struct Entry { Parallelism parallelism; double emptyRunMs; };
        std::vector<Entry> entries = { { Parallelism{}, EmptyRunMs(Parallelism{}) } };

        for (int threads : _options.threads)
        {
            if (threads > HardwareThreads())
            {
                std::printf("  %d threads ignores : la machine en a %d\n", threads, HardwareThreads());
                continue;
            }
            for (int bands : kBandsPerThread)
                entries.push_back({ Parallelism{ threads, bands }, EmptyRunMs({ threads, bands }) });
        }

        for (int n : _options.sizes)
        {
            std::printf("\nN=%d\n  %7s %7s %10s %10s %8s %9s\n", n, "threads", "b/thr", "median ms", "p90 ms", "speedup", "sync ms");
            double sequentialMs = 0.0;

            for (Entry const& entry : entries)
            {
                auto const [threads, bands] = entry.parallelism;
                StepCost const cost = MeasureStep(n, entry.parallelism, _options.stepsPerSec);
                if (threads == 1)
                    sequentialMs = cost.time.median;

                double const speedup = sequentialMs / cost.time.median;
                double const syncMs  = entry.emptyRunMs * static_cast<double>(cost.runsPerStep);
                bool const   preset  = IsAppPreset(n, entry.parallelism);

                std::printf("  %7d %7d %10.3f %10.3f %8.2f %9.3f%s\n", threads, bands, cost.time.median, cost.time.p90,
                            speedup, syncMs, preset ? " *" : "");
                csv << n << ',' << threads << ',' << bands << ',' << cost.time.median << ',' << cost.time.p90 << ',' << speedup << ','
                    << syncMs << ',' << cost.runsPerStep << ',' << (preset ? 1 : 0) << ',' << _options.stepsPerSec << '\n';
            }
        }
    }

    // --- 3. Convergence de la projection ---

    // Moyenne quadratique de la divergence des cellules fluides : qualité d'ensemble, quand le maximum donne le pire point
    double RmsDivergence(FluidGrid const& _grid)
    {
        int const         n      = _grid.CellsPerSide();
        std::size_t const stride = static_cast<std::size_t>(_grid.Stride());
        double sum   = 0.0;
        int    count = 0;

        for (int j = 1; j <= n; ++j)
        {
            for (int i = 1; i <= n; ++i)
            {
                std::size_t const idx = _grid.Index(i, j);
                if (_grid.IsSolid(idx))
                    continue;

                double const div = n * ((_grid.u[idx + 1] - _grid.u[idx]) + (_grid.v[idx + stride] - _grid.v[idx]));
                sum += div * div;
                ++count;
            }
        }
        return count > 0 ? std::sqrt(sum / count) : 0.0;
    }

    // Mesuré sur le scénario, où la pression repart du pas précédent. Un départ à pression nulle serait trompeur :
    // le SOR y augmente la divergence pendant les premières itérations
    void BenchConvergence(Options const& _options)
    {
        constexpr int kSize = 256;

        struct Method { char const* name; LinearSolver solver; };
        Method const methods[] = {
            { "jacobi", LinearSolver::Jacobi },
            { "rbgs-sor", LinearSolver::RedBlackGaussSeidel },
        };

        std::printf("\n=== Convergence : divergence restante apres un pas (N=%d, sequentiel, sans pause) ===\n", kSize);
        std::ofstream csv = OpenCsv(_options, "bench_convergence.csv", "n,solver,iterations,step_ms,max_div,rms_div");
        std::printf("\n  %-9s %5s %10s %10s %10s\n", "solveur", "iter", "pas ms", "max |div|", "rms div");

        for (Method const& method : methods)
        {
            for (int iterations : { 10, 20, 40, 80 })
            {
                SolverParams params = AppParams();
                params.linearSolver = method.solver;
                params.iterations   = iterations;

                Context context(Parallelism{});
                std::vector<double> times;
                std::vector<double> maxDivs;
                std::vector<double> rmsDivs;

                RunScenario(kSize, 0,
                    [&](FluidGrid& _grid)
                    {
                        auto const start = Clock::now();
                        context.GetSolver().Step(_grid, params, kDt);
                        times.push_back(ElapsedMs(start));
                        maxDivs.push_back(Solver::MaxDivergence(_grid));
                        rmsDivs.push_back(RmsDivergence(_grid));
                    },
                    [&]
                    {
                        times.clear();
                        maxDivs.clear();
                        rmsDivs.clear();
                    });

                double const ms     = Summarize(std::move(times)).median;
                double const maxDiv = Summarize(std::move(maxDivs)).median;
                double const rmsDiv = Summarize(std::move(rmsDivs)).median;
                std::printf("  %-9s %5d %10.3f %10.4f %10.4f\n", method.name, iterations, ms, maxDiv, rmsDiv);
                csv << kSize << ',' << method.name << ',' << iterations << ',' << ms << ',' << maxDiv << ',' << rmsDiv << '\n';
            }
        }
    }

    // --- 4. Répartition du temps ---

    void BenchBreakdown(Options const& _options)
    {
        constexpr double kProjectionsPerStep = 2.0; // voir Solver::VelocityStep

        std::printf("\n=== Repartition d'un pas (sequentiel) ===\n");
        std::ofstream csv = OpenCsv(_options, "bench_breakdown.csv", "n,step_ms,pressure_ms,other_ms,pressure_share");
        std::printf("\n  %5s %10s %12s %10s %9s\n", "N", "pas ms", "pression ms", "reste ms", "pression");

        for (int n : _options.sizes)
        {
            Context context(Parallelism{});
            std::vector<double> stepSamples;
            std::vector<double> projectSamples;

            RunScenario(n, _options.stepsPerSec,
                [&](FluidGrid& _grid)
                {
                    auto const stepStart = Clock::now();
                    context.GetSolver().Step(_grid, AppParams(), kDt);
                    stepSamples.push_back(ElapsedMs(stepStart));

                    // Projection de plus, sur le même champ : sa durée ne dépend que du nombre d'itérations
                    auto const projectStart = Clock::now();
                    context.GetSolver().Project(_grid, AppParams());
                    projectSamples.push_back(ElapsedMs(projectStart));
                },
                [&]
                {
                    stepSamples.clear();
                    projectSamples.clear();
                });

            double const stepMs     = Summarize(std::move(stepSamples)).median;
            double const pressureMs = kProjectionsPerStep * Summarize(std::move(projectSamples)).median;
            double const share      = pressureMs / stepMs;

            std::printf("  %5d %10.3f %12.3f %10.3f %8.0f%%\n", n, stepMs, pressureMs, stepMs - pressureMs, 100.0 * share);
            csv << n << ',' << stepMs << ',' << pressureMs << ',' << stepMs - pressureMs << ',' << share << '\n';
        }
    }

    // --- 5. Gain de la SIMD ---

    using PressureRowKernel = decltype(&RelaxPressureRow);

    // Durée médiane d'une résolution rouge-noir séquentielle, sans obstacle ni conditions aux bords
    double MeasurePressureRows(int _n, PressureRowKernel _kernel)
    {
        SolverParams const params = AppParams();
        std::size_t const  stride = static_cast<std::size_t>(_n) + 2;

        std::vector<float> p(stride * stride, 0.0f);
        std::vector<float> rhs(stride * stride);
        for (std::size_t k = 0; k < rhs.size(); ++k)
            rhs[k] = 0.1f * std::sin(static_cast<float>(k));

        std::vector<double> samples;
        for (int solve = 0; solve < kWarmupSteps + kMeasuredSteps; ++solve)
        {
            auto const start = Clock::now();
            for (int pass = 0; pass < 2 * params.iterations; ++pass)
            {
                for (int j = 1; j <= _n; ++j)
                {
                    // Une passe par couleur, comme le solveur
                    int const         firstColumn = 1 + ((j + pass + 1) & 1);
                    std::size_t const row         = static_cast<std::size_t>(j) * stride;
                    _kernel(p.data() + row, rhs.data() + row, stride, firstColumn, _n, params.sorWeight);
                }
            }
            if (solve >= kWarmupSteps)
                samples.push_back(ElapsedMs(start));
        }
        return Summarize(std::move(samples)).median;
    }

    // Les deux versions donnent le même résultat au bit près (voir GridTests) : seule la durée change
    void BenchSimd(Options const& _options)
    {
        std::printf("\n=== Gain SIMD : lignes de pression rouge-noir (sequentiel, sans pause) ===\n");
        std::ofstream csv = OpenCsv(_options, "bench_simd.csv", "n,scalar_ms,simd_ms,speedup");
        std::printf("\n  %5s %12s %10s %8s\n", "N", "scalaire ms", "simd ms", "speedup");

        for (int n : _options.sizes)
        {
            double const scalarMs = MeasurePressureRows(n, RelaxPressureRowScalar);
            double const simdMs   = MeasurePressureRows(n, RelaxPressureRow);
            double const speedup  = scalarMs / simdMs;

            std::printf("  %5d %12.3f %10.3f %8.2f\n", n, scalarMs, simdMs, speedup);
            csv << n << ',' << scalarMs << ',' << simdMs << ',' << speedup << '\n';
        }
    }
}

int main(int _argc, char** _argv)
{
    Options options;
    try
    {
        options = ParseOptions(_argc, _argv);
    }
    catch (std::invalid_argument const& error)
    {
        std::fprintf(stderr, "%s\nUsage : Confluence-Bench-Grid [all|scaling|convergence|breakdown|simd] "
                             "[--sizes 128,256] [--threads 2,4] [--rate 60] [--out DIR]\n", error.what());
        return 2;
    }

#ifndef NDEBUG
    std::printf("Attention : build Debug, les temps ne sont pas representatifs\n");
#endif

    try
    {
        bool const all = options.mode == "all";
        if (all || options.mode == "scaling")
            BenchScaling(options);
        if (all || options.mode == "convergence")
            BenchConvergence(options);
        if (all || options.mode == "breakdown")
            BenchBreakdown(options);
        if (all || options.mode == "simd")
            BenchSimd(options);
    }
    catch (std::exception const& error)
    {
        std::fprintf(stderr, "Erreur : %s\n", error.what());
        return 1;
    }
    return 0;
}
