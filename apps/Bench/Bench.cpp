// ConfluenceBench : benchmarks sans affichage du solveur sur grille
//
//   ConfluenceBench [all|scaling|barrier|convergence|determinism] [options]
//
//   --sizes 64,128,256,512   tailles de grille (scaling, barrier)
//   --threads N              nombre maximal de threads (défaut : matériel) : teste 1, 2, 4, ... puis N
//   --thread-list 1,2,3,4    nombres de threads exacts à tester, remplace --threads
//   --rate 0                 pas par seconde (scaling, barrier) ; 0 = sans pause, 60 = cadence de l'application
//   --bands 1,4              bandes par thread testées (scaling, barrier)
//   --solver both            jacobi | rbgs | both
//   --iterations 20          itérations du solveur linéaire par pas
//   --viscosity 0            viscosité (défaut : celui de l'application)
//   --diffusion 0            diffusion de la densité (défaut : celui de l'application)
//   --sor 1                  poids de sur-relaxation de la pression, dans ]0, 2[ (rouge-noir seulement)
//   --steps 100              pas mesurés (scaling, barrier, determinism)
//   --warmup 10              pas de chauffe non mesurés
//   --conv-size 128          taille de grille pour convergence
//   --det-size 128           taille de grille pour determinism
//   --out DIR                dossier des CSV (défaut : dossier courant)
//
// Code de sortie non nul si le test de déterminisme échoue (utilisable dans ctest)

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

#include "core/ThreadPool.h"
#include "core/Types.h"
#include "grid/BandDispatcher.h"
#include "grid/FluidGrid.h"
#include "grid/Solver.h"

namespace
{
    using Clock = std::chrono::steady_clock;

    constexpr float kDt = 0.1f;
    constexpr float kPi = 3.14159265358979f;

    double ElapsedMs(Clock::time_point _start)
    {
        return std::chrono::duration<double, std::milli>(Clock::now() - _start).count();
    }

    int HardwareThreads()
    {
        return static_cast<int>(std::max(1u, std::thread::hardware_concurrency()));
    }

    // --- Options --------------------------------------------------------------

    struct Options
    {
        std::string           mode             = "all";
        std::vector<int>      sizes            = { 64, 128, 256, 512 };
        std::vector<int>      bandsPerThread   = { 1, 4 };
        std::string           solver           = "both";
        int                   maxThreads       = HardwareThreads();
        std::vector<int>      threadList;                // vide : puissances de deux jusqu'à maxThreads
        int                   stepsPerSec      = 0;      // 0 : pas enchaînés sans pause
        int                   iterations       = 20;
        float                 viscosity        = 0.0f;
        float                 diffusion        = 0.0f;
        float                 sorWeight        = 1.0f;
        int                   steps            = 100;
        int                   warmup           = 10;
        int                   convergenceSize  = 128;
        int                   determinismSize  = 128;
        std::filesystem::path outDir           = ".";
    };

    std::vector<int> ParseIntList(std::string const& _text)
    {
        std::vector<int> values;
        std::stringstream stream(_text);
        std::string item;

        while (std::getline(stream, item, ','))
        {
            if (!item.empty())
                values.push_back(std::atoi(item.c_str()));
        }
        return values;
    }

    bool ParseOptions(int _argc, char** _argv, Options& _options)
    {
        int arg = 1;
        if (arg < _argc && _argv[arg][0] != '-')
            _options.mode = _argv[arg++];

        for (; arg < _argc; ++arg)
        {
            std::string const name = _argv[arg];
            if (arg + 1 >= _argc)
            {
                std::fprintf(stderr, "Valeur manquante pour %s\n", name.c_str());
                return false;
            }
            std::string const value = _argv[++arg];

            if      (name == "--sizes")      _options.sizes = ParseIntList(value);
            else if (name == "--bands")      _options.bandsPerThread = ParseIntList(value);
            else if (name == "--solver")     _options.solver = value;
            else if (name == "--threads")    _options.maxThreads = std::max(1, std::atoi(value.c_str()));
            else if (name == "--thread-list") _options.threadList = ParseIntList(value);
            else if (name == "--rate")       _options.stepsPerSec = std::max(0, std::atoi(value.c_str()));
            else if (name == "--iterations") _options.iterations = std::max(1, std::atoi(value.c_str()));
            else if (name == "--viscosity")  _options.viscosity = static_cast<float>(std::atof(value.c_str()));
            else if (name == "--diffusion")  _options.diffusion = static_cast<float>(std::atof(value.c_str()));
            else if (name == "--sor")        _options.sorWeight = static_cast<float>(std::atof(value.c_str()));
            else if (name == "--steps")      _options.steps = std::max(1, std::atoi(value.c_str()));
            else if (name == "--warmup")     _options.warmup = std::max(0, std::atoi(value.c_str()));
            else if (name == "--conv-size")  _options.convergenceSize = std::max(8, std::atoi(value.c_str()));
            else if (name == "--det-size")   _options.determinismSize = std::max(8, std::atoi(value.c_str()));
            else if (name == "--out")        _options.outDir = value;
            else
            {
                std::fprintf(stderr, "Option inconnue : %s\n", name.c_str());
                return false;
            }
        }

        bool const knownMode = _options.mode == "all" || _options.mode == "scaling" || _options.mode == "barrier"
                            || _options.mode == "convergence" || _options.mode == "determinism";
        bool const knownSolver = _options.solver == "both" || _options.solver == "jacobi" || _options.solver == "rbgs";

        bool const validSor = _options.sorWeight > 0.0f && _options.sorWeight < 2.0f;

        bool const validThreads = std::all_of(_options.threadList.begin(), _options.threadList.end(), [](int _t) { return _t >= 1; });

        if (!knownMode || !knownSolver || !validSor || !validThreads || _options.sizes.empty() || _options.bandsPerThread.empty())
        {
            std::fprintf(stderr, "Usage : ConfluenceBench [all|scaling|barrier|convergence|determinism] [options]\n");
            return false;
        }

        if (!_options.threadList.empty())
            _options.maxThreads = *std::max_element(_options.threadList.begin(), _options.threadList.end());
        return true;
    }

    // Liste demandée, sinon 1, 2, 4, ... puis le maximum s'il n'est pas une puissance de deux
    std::vector<int> ThreadCounts(Options const& _options)
    {
        if (!_options.threadList.empty())
            return _options.threadList;

        std::vector<int> counts;
        for (int t = 1; t < _options.maxThreads; t *= 2)
            counts.push_back(t);
        counts.push_back(_options.maxThreads);
        return counts;
    }

    std::vector<LinearSolver> SelectedSolvers(Options const& _options)
    {
        if (_options.solver == "jacobi")
            return { LinearSolver::Jacobi };
        if (_options.solver == "rbgs")
            return { LinearSolver::RedBlackGaussSeidel };
        return { LinearSolver::Jacobi, LinearSolver::RedBlackGaussSeidel };
    }

    char const* SolverName(LinearSolver _solver)
    {
        return _solver == LinearSolver::Jacobi ? "jacobi" : "rbgs";
    }

    // --- Statistiques -----------------------------------------------------------

    struct Summary
    {
        double p10    = 0.0;
        double median = 0.0;
        double p90    = 0.0;
    };

    Summary Summarize(std::vector<double> _samples)
    {
        if (_samples.empty())
            return {};

        std::sort(_samples.begin(), _samples.end());
        auto at = [&](double _q) { return _samples[static_cast<std::size_t>(_q * static_cast<double>(_samples.size() - 1))]; };
        return { at(0.1), at(0.5), at(0.9) };
    }

    // --- Contexte : pool + dispatcher + solveur ---------------------------------

    // threads == 0 : référence séquentielle (une bande). threads == 1 : séquentiel découpé en bandes
    class Context
    {
    public:
        Context(int _threads, int _bandsPerThread)
        {
            int const bands = _threads == 0 ? 1 : _threads * _bandsPerThread;

            // Le thread appelant traite une bande : T threads de calcul = pool de T - 1 + thread principal
            if (_threads > 1)
                m_pool = std::make_unique<ThreadPool>(static_cast<std::size_t>(_threads - 1));

            m_dispatcher = std::make_unique<BandDispatcher>(m_pool.get(), bands);
            m_solver = std::make_unique<Solver>(*m_dispatcher);
        }

        Solver& GetSolver() { return *m_solver; }
        BandDispatcher& Dispatcher() { return *m_dispatcher; }

    private:
        // Ordre de destruction : solveur, dispatcher, puis pool
        std::unique_ptr<ThreadPool>     m_pool;
        std::unique_ptr<BandDispatcher> m_dispatcher;
        std::unique_ptr<Solver>         m_solver;
    };

    // --- Scénario reproductible -------------------------------------------------

    // Un cylindre au centre et un mur épais : exercent SetObstacleBoundary sans cellules fines
    void AddScenarioObstacles(FluidGrid& _grid)
    {
        int const   n  = _grid.CellsPerSide();
        float const nf = static_cast<float>(n);

        _grid.AddSolidCircle(vec2(0.5f * nf + 0.5f, 0.5f * nf + 0.5f), std::max(2.0f, 0.08f * nf));

        int const wallX = (3 * n) / 4;
        _grid.AddSolidRect(wallX, n / 8, wallX + std::max(2, n / 64), (3 * n) / 8);
        _grid.RemoveThinObstacles();
    }

    // Deux émetteurs à direction oscillante, indépendants du temps réel
    void InjectSources(FluidGrid& _grid, int _step)
    {
        int const   n     = _grid.CellsPerSide();
        float const nf    = static_cast<float>(n);
        float const phase = 0.05f * static_cast<float>(_step);
        int const   r     = std::max(1, n / 64);

        struct Emitter { float x, y, vx, vy; };
        Emitter const emitters[] = {
            { 0.15f, 0.50f,  1.0f, 0.5f * std::sin(phase) },
            { 0.85f, 0.70f, -1.0f, 0.5f * std::cos(phase) },
        };

        for (Emitter const& e : emitters)
        {
            int const ci = 1 + static_cast<int>(e.x * (nf - 1.0f));
            int const cj = 1 + static_cast<int>(e.y * (nf - 1.0f));

            for (int dj = -r; dj <= r; ++dj)
            {
                for (int di = -r; di <= r; ++di)
                {
                    _grid.AddDensitySource(ci + di, cj + dj, 100.0f);
                    _grid.AddVelocitySource(ci + di, cj + dj, vec2(e.vx, e.vy));
                }
            }
        }
    }

    void RunSteps(Solver& _solver, FluidGrid& _grid, SolverParams const& _params, int _firstStep, int _count)
    {
        for (int s = 0; s < _count; ++s)
        {
            InjectSources(_grid, _firstStep + s);
            _solver.Step(_grid, _params, kDt);
        }
    }

    // Coefficients physiques choisis en ligne de commande (défaut : ceux de l'application)
    struct Physics
    {
        float viscosity = 0.0f;
        float diffusion = 0.0f;
        float sorWeight = 1.0f; // ignoré par Jacobi
    };
    Physics g_physics;

    SolverParams MakeParams(LinearSolver _solver, int _iterations)
    {
        SolverParams params;
        params.viscosity    = g_physics.viscosity;
        params.diffusion    = g_physics.diffusion;
        params.iterations   = _iterations;
        params.linearSolver = _solver;
        params.sorWeight    = g_physics.sorWeight;
        return params;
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
            if (m_period == Clock::duration::zero())
                return;

            // Échéances absolues : un réveil tardif du système ne décale pas les suivantes
            m_next += m_period;
            std::this_thread::sleep_until(m_next);

            // Plus d'une période de retard : on abandonne le temps perdu au lieu d'enchaîner les pas
            Clock::time_point const now = Clock::now();
            if (now - m_next > m_period)
                m_next = now;
        }

    private:
        Clock::duration   m_period;
        Clock::time_point m_next;
    };

    // Temps de Step après chauffe, sur le scénario avec obstacles
    Summary MeasureSteps(int _n, int _threads, int _bandsPerThread, SolverParams const& _params, Options const& _options)
    {
        Context context(_threads, _bandsPerThread);
        FluidGrid grid(_n);
        AddScenarioObstacles(grid);

        RunSteps(context.GetSolver(), grid, _params, 0, _options.warmup);

        std::vector<double> samples;
        samples.reserve(static_cast<std::size_t>(_options.steps));
        Pacer pacer(_options.stepsPerSec);

        for (int s = 0; s < _options.steps; ++s)
        {
            pacer.Wait(); // hors chronomètre
            InjectSources(grid, _options.warmup + s);

            auto const start = Clock::now();
            context.GetSolver().Step(grid, _params, kDt);
            samples.push_back(ElapsedMs(start));
        }
        return Summarize(std::move(samples));
    }

    std::ofstream OpenCsv(Options const& _options, char const* _name, char const* _header)
    {
        std::filesystem::create_directories(_options.outDir);
        std::filesystem::path const path = _options.outDir / _name;

        std::ofstream file(path);
        file << _header << '\n';
        std::printf("  -> %s\n", path.string().c_str());
        return file;
    }

    // Médianes de Step déjà mesurées, réutilisées par le benchmark des barrières
    using StepKey = std::tuple<int, LinearSolver, int, int>; // n, solveur, threads, bandes / thread
    using StepCache = std::map<StepKey, double>;

    double CachedStepMs(StepCache& _cache, int _n, LinearSolver _solver, int _threads, int _bandsPerThread, Options const& _options)
    {
        StepKey const key{ _n, _solver, _threads, _bandsPerThread };
        auto const it = _cache.find(key);
        if (it != _cache.end())
            return it->second;

        double const ms = MeasureSteps(_n, _threads, _bandsPerThread, MakeParams(_solver, _options.iterations), _options).median;
        _cache[key] = ms;
        return ms;
    }

    // --- 1. Montée en charge ------------------------------------------------------

    void BenchScaling(Options const& _options, StepCache& _cache)
    {
        std::string const rate = _options.stepsPerSec > 0 ? std::to_string(_options.stepsPerSec) + " pas/s" : "sans pause";
        std::printf("\n=== Montee en charge (%d pas, %d iterations, %s) ===\n", _options.steps, _options.iterations, rate.c_str());
        std::ofstream csv = OpenCsv(_options, "bench_scaling.csv",
                                    "n,solver,threads,bands_per_thread,bands,p10_ms,median_ms,p90_ms,speedup,efficiency,steps_per_sec");

        for (int n : _options.sizes)
        {
            for (LinearSolver solver : SelectedSolvers(_options))
            {
                SolverParams const params = MakeParams(solver, _options.iterations);

                Summary const seq = MeasureSteps(n, 0, 1, params, _options);
                _cache[StepKey{ n, solver, 0, 1 }] = seq.median;

                std::printf("\nN=%d  %s  sequentiel : %.3f ms\n", n, SolverName(solver), seq.median);
                std::printf("  %7s %7s %10s %10s %8s %6s\n", "threads", "b/thr", "median ms", "p90 ms", "speedup", "eff.");
                csv << n << ',' << SolverName(solver) << ",0,1,1," << seq.p10 << ',' << seq.median << ',' << seq.p90 << ",1,1," << _options.stepsPerSec << '\n';

                for (int threads : ThreadCounts(_options))
                {
                    for (int bpt : _options.bandsPerThread)
                    {
                        Summary const s = MeasureSteps(n, threads, bpt, params, _options);
                        _cache[StepKey{ n, solver, threads, bpt }] = s.median;

                        double const speedup = seq.median / s.median;
                        double const efficiency = speedup / threads;

                        std::printf("  %7d %7d %10.3f %10.3f %8.2f %5.0f%%\n", threads, bpt, s.median, s.p90, speedup, 100.0 * efficiency);
                        csv << n << ',' << SolverName(solver) << ',' << threads << ',' << bpt << ',' << threads * bpt << ','
                            << s.p10 << ',' << s.median << ',' << s.p90 << ',' << speedup << ',' << efficiency << ','
                            << _options.stepsPerSec << '\n';
                    }
                }
            }
        }
    }

    // --- 2. Coût des synchronisations ---------------------------------------------

    // Coût moyen d'un Run avec un kernel vide : soumission des tâches + barrière
    double EmptyRunMicroseconds(int _threads, int _bandsPerThread)
    {
        constexpr int kWarmup = 200;
        constexpr int kRuns   = 5000;

        Context context(_threads, _bandsPerThread);
        // Lambda nommée : BandKernel n'en garde qu'une référence
        auto const empty = [](int, int) {};

        for (int r = 0; r < kWarmup; ++r)
            context.Dispatcher().Run(128, empty);

        auto const start = Clock::now();
        for (int r = 0; r < kRuns; ++r)
            context.Dispatcher().Run(128, empty);

        return 1000.0 * ElapsedMs(start) / kRuns;
    }

    std::uint64_t RunsPerStep(int _n, LinearSolver _solver, int _iterations)
    {
        Context context(0, 1);
        FluidGrid grid(_n);
        InjectSources(grid, 0);

        std::uint64_t const before = context.Dispatcher().RunCount();
        context.GetSolver().Step(grid, MakeParams(_solver, _iterations), kDt);
        return context.Dispatcher().RunCount() - before;
    }

    void BenchBarrier(Options const& _options, StepCache& _cache)
    {
        std::printf("\n=== Cout des synchronisations ===\n");
        std::ofstream csv = OpenCsv(_options, "bench_barrier.csv",
                                    "n,solver,threads,bands_per_thread,empty_run_us,runs_per_step,sync_ms,step_ms,sync_share");

        // Le coût d'un Run vide ne dépend pas de N : mesuré une fois par configuration
        std::map<std::pair<int, int>, double> runCost;
        runCost[{ 0, 1 }] = EmptyRunMicroseconds(0, 1);

        std::printf("\nRun vide (sequentiel) : %.2f us\n", runCost[{ 0, 1 }]);
        for (int threads : ThreadCounts(_options))
        {
            for (int bpt : _options.bandsPerThread)
            {
                double const us = EmptyRunMicroseconds(threads, bpt);
                runCost[{ threads, bpt }] = us;
                std::printf("Run vide (%d threads, %d b/thr) : %.2f us\n", threads, bpt, us);
            }
        }

        for (LinearSolver solver : SelectedSolvers(_options))
        {
            // Le nombre de Run par pas ne dépend que du solveur et des itérations
            std::uint64_t const runs = RunsPerStep(64, solver, _options.iterations);
            std::printf("\n%s : %llu synchronisations par pas\n", SolverName(solver), static_cast<unsigned long long>(runs));
            std::printf("  %5s %7s %7s %10s %10s %8s\n", "N", "threads", "b/thr", "sync ms", "step ms", "part");

            for (int n : _options.sizes)
            {
                for (int threads : ThreadCounts(_options))
                {
                    for (int bpt : _options.bandsPerThread)
                    {
                        double const us     = runCost[{ threads, bpt }];
                        double const syncMs = us * static_cast<double>(runs) / 1000.0;
                        double const stepMs = CachedStepMs(_cache, n, solver, threads, bpt, _options);
                        double const share  = syncMs / stepMs;

                        std::printf("  %5d %7d %7d %10.3f %10.3f %7.0f%%\n", n, threads, bpt, syncMs, stepMs, 100.0 * share);
                        csv << n << ',' << SolverName(solver) << ',' << threads << ',' << bpt << ',' << us << ',' << runs << ','
                            << syncMs << ',' << stepMs << ',' << share << '\n';
                    }
                }
            }
        }
    }

    // --- 3. Convergence de la projection -------------------------------------------

    // Champ lisse à divergence non nulle, posé sur les faces (grille MAC) ; les faces fermées sont remises à zéro par Project
    void InitDivergentField(FluidGrid& _grid)
    {
        int const   n  = _grid.CellsPerSide();
        float const nf = static_cast<float>(n);

        std::fill(_grid.u.begin(), _grid.u.end(), 0.0f);
        std::fill(_grid.v.begin(), _grid.v.end(), 0.0f);

        for (int j = 1; j <= n; ++j)
        {
            for (int i = 1; i <= n; ++i)
            {
                std::size_t const idx = _grid.Index(i, j);
                float const x = (static_cast<float>(i) - 0.5f) / nf;
                float const y = (static_cast<float>(j) - 0.5f) / nf;

                if (_grid.IsSolid(idx))
                    continue;

                _grid.u[idx] = std::sin(2.0f * kPi * x) * std::cos(kPi * y);
                _grid.v[idx] = std::sin(2.0f * kPi * y) * std::cos(3.0f * kPi * x);
            }
        }
    }

    // Distance de Manhattan de chaque cellule au solide le plus proche (grande valeur sans obstacle)
    std::vector<int> DistanceToSolid(FluidGrid const& _grid)
    {
        int const n = _grid.CellsPerSide();
        int const far = 4 * n;
        std::vector<int> dist(_grid.CellCount(), far);

        for (int j = 1; j <= n; ++j)
            for (int i = 1; i <= n; ++i)
                if (_grid.IsSolid(i, j))
                    dist[_grid.Index(i, j)] = 0;

        // Deux balayages (avant puis arrière) suffisent pour la distance de Manhattan
        for (int j = 1; j <= n; ++j)
        {
            for (int i = 1; i <= n; ++i)
            {
                int& d = dist[_grid.Index(i, j)];
                if (i > 1) d = std::min(d, dist[_grid.Index(i - 1, j)] + 1);
                if (j > 1) d = std::min(d, dist[_grid.Index(i, j - 1)] + 1);
            }
        }
        for (int j = n; j >= 1; --j)
        {
            for (int i = n; i >= 1; --i)
            {
                int& d = dist[_grid.Index(i, j)];
                if (i < n) d = std::min(d, dist[_grid.Index(i + 1, j)] + 1);
                if (j < n) d = std::min(d, dist[_grid.Index(i, j + 1)] + 1);
            }
        }
        return dist;
    }

    // Comme Solver::MaxDivergence, mais seulement à distance >= _minDistance de tout solide
    double MaxDivergenceFarFromSolids(FluidGrid const& _grid, std::vector<int> const& _distance, int _minDistance, int _margin)
    {
        int const n = _grid.CellsPerSide();
        std::size_t const stride = static_cast<std::size_t>(_grid.Stride());
        float const scale = static_cast<float>(n);
        double maxDiv = 0.0;

        for (int j = 1 + _margin; j <= n - _margin; ++j)
        {
            for (int i = 1 + _margin; i <= n - _margin; ++i)
            {
                std::size_t const idx = _grid.Index(i, j);
                if (_distance[idx] < _minDistance)
                    continue;

                // Divergence MAC : flux par les quatre faces de la cellule
                float const flux = (_grid.u[idx + 1] - _grid.u[idx]) + (_grid.v[idx + stride] - _grid.v[idx]);
                maxDiv = std::max(maxDiv, static_cast<double>(std::abs(scale * flux)));
            }
        }
        return maxDiv;
    }

    void BenchConvergence(Options const& _options)
    {
        int const n = _options.convergenceSize;
        int const threads = _options.maxThreads;
        constexpr int kRepeats = 5;
        constexpr int kFarDistance = 4; // loin des obstacles, pour comparer avec la mesure complète (égales sur grille MAC)
        int const iterationCounts[] = { 1, 2, 5, 10, 20, 40, 80, 160, 320, 640, 1280 };
        double const targets[] = { 1e-1, 3e-2, 1e-2 };

        std::printf("\n=== Convergence de la projection (N=%d, %d threads, SOR w=%.2f) ===\n", n, threads, g_physics.sorWeight);
        std::printf("max |div| : Solver::MaxDivergence ; loin : a distance >= %d de tout solide\n", kFarDistance);
        std::ofstream csv = OpenCsv(_options, "bench_convergence.csv",
                                    "n,obstacles,solver,iterations,median_ms,max_div,max_div_far,initial_div,initial_div_far,ratio_far");

        Context context(threads, 1);

        for (bool obstacles : { false, true })
        {
            for (LinearSolver solver : { LinearSolver::Jacobi, LinearSolver::RedBlackGaussSeidel })
            {
                FluidGrid grid(n);
                if (obstacles)
                    AddScenarioObstacles(grid);
                grid.UpdateObstacles();

                std::vector<int> const distance = DistanceToSolid(grid);

                InitDivergentField(grid);
                std::vector<float> const initialU = grid.u;
                std::vector<float> const initialV = grid.v;
                double const initialDiv = Solver::MaxDivergence(grid, 2);
                double const initialFar = MaxDivergenceFarFromSolids(grid, distance, kFarDistance, 2);

                std::printf("\n%s, %s obstacles (div initiale %.4f)\n", SolverName(solver), obstacles ? "avec" : "sans", initialDiv);
                std::printf("  %6s %10s %12s %12s %10s\n", "iter", "median ms", "max |div|", "loin", "ratio loin");

                std::vector<std::pair<double, double>> curve; // (ratio loin, ms) par nombre d'itérations

                for (int iterations : iterationCounts)
                {
                    SolverParams const params = MakeParams(solver, iterations);
                    std::vector<double> samples;
                    double maxDiv = 0.0;
                    double farDiv = 0.0;

                    for (int r = 0; r < kRepeats; ++r)
                    {
                        grid.u = initialU;
                        grid.v = initialV;
                        std::fill(grid.p.begin(), grid.p.end(), 0.0f); // départ à froid : mesure du solveur seul

                        auto const start = Clock::now();
                        context.GetSolver().Project(grid, params);
                        samples.push_back(ElapsedMs(start));

                        maxDiv = Solver::MaxDivergence(grid, 2);
                        farDiv = MaxDivergenceFarFromSolids(grid, distance, kFarDistance, 2);
                    }

                    double const ms = Summarize(std::move(samples)).median;
                    double const ratio = farDiv / initialFar;
                    curve.emplace_back(ratio, ms);

                    std::printf("  %6d %10.3f %12.5f %12.5f %10.2e\n", iterations, ms, maxDiv, farDiv, ratio);
                    csv << n << ',' << (obstacles ? 1 : 0) << ',' << SolverName(solver) << ',' << iterations << ',' << ms << ','
                        << maxDiv << ',' << farDiv << ',' << initialDiv << ',' << initialFar << ',' << ratio << '\n';
                }

                // Temps pour atteindre une réduction donnée de la divergence (loin des obstacles)
                for (double target : targets)
                {
                    auto const it = std::find_if(curve.begin(), curve.end(), [&](auto const& _p) { return _p.first <= target; });
                    if (it == curve.end())
                        std::printf("  div / div0 <= %.0e : non atteint en %d iterations\n", target, iterationCounts[std::size(iterationCounts) - 1]);
                    else
                        std::printf("  div / div0 <= %.0e : %d iterations, %.3f ms\n", target,
                                    iterationCounts[it - curve.begin()], it->second);
                }
            }
        }
    }

    // --- 4. Déterminisme --------------------------------------------------------------

    struct FieldDiff
    {
        std::size_t differing = 0;
        float       maxAbs    = 0.0f;
    };

    FieldDiff Compare(std::vector<float> const& _a, std::vector<float> const& _b)
    {
        FieldDiff diff;
        if (std::memcmp(_a.data(), _b.data(), _a.size() * sizeof(float)) == 0)
            return diff;

        for (std::size_t k = 0; k < _a.size(); ++k)
        {
            // Comparaison bit à bit : NaN != NaN doit aussi être signalé
            if (std::memcmp(&_a[k], &_b[k], sizeof(float)) != 0)
            {
                ++diff.differing;
                diff.maxAbs = std::max(diff.maxAbs, std::abs(_a[k] - _b[k]));
            }
        }
        return diff;
    }

    bool BenchDeterminism(Options const& _options)
    {
        int const n = _options.determinismSize;
        int const steps = _options.steps;
        constexpr int kRepeats = 2; // une course de données ne se manifeste pas forcément à chaque fois
        int const bandsPerThread[] = { 1, 3, 7 }; // nombres impairs : bandes de hauteurs inégales

        std::printf("\n=== Determinisme : parallele == sequentiel au bit pres (N=%d, %d pas) ===\n", n, steps);
        std::ofstream csv = OpenCsv(_options, "bench_determinism.csv",
                                    "solver,diffusion,threads,bands_per_thread,repeat,identical,diff_cells,max_abs_diff");

        bool allPassed = true;

        // Avec et sans diffusion : les deux chemins du solveur doivent être couverts
        for (float coefficient : { 0.0f, 0.0001f })
        for (LinearSolver solver : { LinearSolver::Jacobi, LinearSolver::RedBlackGaussSeidel })
        {
            SolverParams params = MakeParams(solver, _options.iterations);
            params.viscosity = coefficient;
            params.diffusion = coefficient;

            FluidGrid reference(n);
            AddScenarioObstacles(reference);
            {
                Context context(0, 1);
                RunSteps(context.GetSolver(), reference, params, 0, steps);
            }

            for (int threads : ThreadCounts(_options))
            {
                for (int bpt : bandsPerThread)
                {
                    for (int repeat = 0; repeat < kRepeats; ++repeat)
                    {
                        Context context(threads, bpt);
                        FluidGrid grid(n);
                        AddScenarioObstacles(grid);
                        RunSteps(context.GetSolver(), grid, params, 0, steps);

                        FieldDiff const du = Compare(reference.u, grid.u);
                        FieldDiff const dv = Compare(reference.v, grid.v);
                        FieldDiff const dd = Compare(reference.dens, grid.dens);

                        std::size_t const cells = du.differing + dv.differing + dd.differing;
                        float const maxAbs = std::max({ du.maxAbs, dv.maxAbs, dd.maxAbs });
                        bool const identical = cells == 0;
                        allPassed &= identical;

                        std::printf("  %-6s diff=%g %2d threads %2d b/thr #%d : %s", SolverName(solver),
                                    static_cast<double>(coefficient), threads, bpt, repeat,
                                    identical ? "OK\n" : "DIFFERENT");
                        if (!identical)
                            std::printf(" (%zu valeurs, ecart max %g)\n", cells, static_cast<double>(maxAbs));

                        csv << SolverName(solver) << ',' << coefficient << ',' << threads << ',' << bpt << ',' << repeat << ','
                            << (identical ? 1 : 0) << ',' << cells << ',' << maxAbs << '\n';
                    }
                }
            }
        }

        std::printf("%s\n", allPassed ? "Determinisme : OK" : "Determinisme : ECHEC");
        return allPassed;
    }
}

int main(int _argc, char** _argv)
{
    Options options;
    if (!ParseOptions(_argc, _argv, options))
        return 2;

#ifndef NDEBUG
    std::printf("Attention : build Debug, les temps ne sont pas representatifs\n");
#endif
    g_physics.viscosity = options.viscosity;
    g_physics.diffusion = options.diffusion;
    g_physics.sorWeight = options.sorWeight;

    std::printf("ConfluenceBench : %d threads materiels, max teste %d\n", HardwareThreads(), options.maxThreads);

    bool const all = options.mode == "all";
    bool ok = true;
    StepCache stepCache;

    if (all || options.mode == "determinism")
        ok = BenchDeterminism(options);
    if (all || options.mode == "scaling")
        BenchScaling(options, stepCache);
    if (all || options.mode == "barrier")
        BenchBarrier(options, stepCache);
    if (all || options.mode == "convergence")
        BenchConvergence(options);

    return ok ? 0 : 1;
}
