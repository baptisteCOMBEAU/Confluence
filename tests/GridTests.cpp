#include <cmath>

#include <vector>

#include "core/ThreadPool.h"
#include "grid/BandDispatcher.h"
#include "grid/FluidGrid.h"
#include "grid/Solver.h"
#include "TestHarness.h"

namespace
{
    using test::Run;

    constexpr float kDt = 0.1f;

    void FillDivergentVelocity(FluidGrid& _grid)
    {
        constexpr float kTwoPi = 6.28318530718f;
        float const h = 1.0f / static_cast<float>(_grid.CellsPerSide());

        for (int j = 1; j <= _grid.CellsPerSide(); ++j)
        {
            for (int i = 1; i <= _grid.CellsPerSide(); ++i)
            {
                float const x = (static_cast<float>(i) - 0.5f) * h;
                float const y = (static_cast<float>(j) - 0.5f) * h;
                _grid.u[_grid.Index(i, j)] = std::sin(kTwoPi * x);
                _grid.v[_grid.Index(i, j)] = std::sin(kTwoPi * y);
            }
        }
    }

    void RunScenario(FluidGrid& _grid, BandDispatcher& _dispatcher, SolverParams const& _params, int _steps)
    {
        Solver solver(_dispatcher);
        int const n = _grid.CellsPerSide();

        for (int step = 0; step < _steps; ++step)
        {
            for (int k = -2; k <= 2; ++k)
            {
                _grid.AddDensitySource(n / 4 + k, n / 4, 100.0f);
                _grid.AddVelocitySource(n / 4 + k, n / 4, vec2(2.0f, 5.0f));
            }
            solver.Step(_grid, _params, kDt);
        }
    }

    bool FieldsEqual(FluidGrid const& _a, FluidGrid const& _b)
    {
        return _a.u == _b.u && _a.v == _b.v && _a.dens == _b.dens;
    }

    void FluidGrid_IndexingIncludesGhostCells()
    {
        FluidGrid grid(8);
        CHECK(grid.Stride() == 10);
        CHECK(grid.CellCount() == 100u);
        CHECK(grid.Index(0, 0) == 0u);
        CHECK(grid.Index(9, 9) == 99u);
        CHECK(grid.Index(1, 2) == 21u);
        CHECK(grid.IsInterior(1, 1) && grid.IsInterior(8, 8));
        CHECK(!grid.IsInterior(0, 4) && !grid.IsInterior(4, 9));
    }

    void FluidGrid_SourcesOutsideInteriorAreIgnored()
    {
        FluidGrid grid(8);
        grid.AddDensitySource(0, 3, 1.0f);
        grid.AddVelocitySource(3, 9, vec2(1.0f));
        grid.AddDensitySource(3, 3, 2.0f);

        float total = 0.0f;
        for (float value : grid.dens0)
            total += value;

        CHECK(total == 2.0f);

        for (float value : grid.u0)
            CHECK(value == 0.0f);
    }

    void BandDispatcher_CoversEveryRowExactlyOnce()
    {
        constexpr int kRows = 10;
        ThreadPool pool(3);

        for (int bands : { 1, 3, 7, 10, 64 })
        {
            for (ThreadPool* p : { static_cast<ThreadPool*>(nullptr), &pool })
            {
                BandDispatcher dispatcher(p, bands);
                std::vector<int> hits(kRows + 2, 0);

                for (int phase = 0; phase < 3; ++phase) // barrière réutilisée d'une phase à l'autre
                {
                    dispatcher.Run(kRows, [&](int _begin, int _end) {
                        for (int row = _begin; row < _end; ++row)
                        {
                            ++hits[static_cast<std::size_t>(row)];
                        }
                    });
                }

                CHECK(hits[0] == 0 && hits[kRows + 1] == 0);

                for (int row = 1; row <= kRows; ++row)
                {
                    CHECK(hits[static_cast<std::size_t>(row)] == 3);
                }
            }
        }
    }

    void BandDispatcher_BandsAreBalanced()
    {
        for (int band = 0; band < 7; ++band)
        {
            int begin = 0;
            int end   = 0;

            BandDispatcher::BandRows(100, 7, band, begin, end);

            CHECK(end - begin == 14 || end - begin == 15);
        }
    }

    constexpr int kWallMargin = 2; // cellules contre les parois exclues

    // Divergence intérieure résiduelle après projection de FillDivergentVelocity
    float InteriorDivergenceAfterProjection(int _cellsPerSide, LinearSolver _linear, int _iterations, float* _before = nullptr)
    {
        FluidGrid grid(_cellsPerSide);
        FillDivergentVelocity(grid);

        if (_before != nullptr)
            *_before = Solver::MaxDivergence(grid, kWallMargin);

        BandDispatcher dispatcher(nullptr, 1);
        Solver solver(dispatcher);
        SolverParams params;
        params.linearSolver = _linear;
        params.iterations = _iterations;

        solver.Project(grid, params);

        return Solver::MaxDivergence(grid, kWallMargin);
    }

    void Solver_ProjectionRemovesDivergence()
    {
        for (LinearSolver linear : { LinearSolver::RedBlackGaussSeidel, LinearSolver::Jacobi })
        {
            float before = 0.0f;
            float const after = InteriorDivergenceAfterProjection(32, linear, 2000, &before);

            std::printf("       %s: interior max|div| %.3f -> %.5f\n", linear == LinearSolver::Jacobi ? "Jacobi" : "RB-GS ", before, after);

            CHECK(after < 0.05f * before);
        }
    }

    void Solver_ProjectionResidualShrinksWithResolution()
    {
        float const coarse = InteriorDivergenceAfterProjection(32, LinearSolver::RedBlackGaussSeidel, 2000);
        float const fine   = InteriorDivergenceAfterProjection(64, LinearSolver::RedBlackGaussSeidel, 4000);

        std::printf("       N=32: %.5f   N=64: %.5f\n", coarse, fine);

        CHECK(fine < 0.6f * coarse);
    }

    void Solver_RedBlackConvergesFasterThanJacobi()
    {
        float const redBlack = InteriorDivergenceAfterProjection(32, LinearSolver::RedBlackGaussSeidel, 100);
        float const jacobi   = InteriorDivergenceAfterProjection(32, LinearSolver::Jacobi, 100);

        std::printf("       100 iterations: RB-GS %.4f   Jacobi %.4f\n", redBlack, jacobi);

        CHECK(redBlack < jacobi);
    }

    void Solver_MassConservedWithoutVelocity()
    {
        FluidGrid grid(32);
        for (int j = 10; j <= 20; ++j)
        {
            for (int i = 5; i <= 12; ++i)
            {
                grid.dens[grid.Index(i, j)] = 1.0f;
            }
        }

        double const before = grid.TotalDensity();

        BandDispatcher dispatcher(nullptr, 1);
        Solver solver(dispatcher);
        SolverParams params;
        params.diffusion  = 0.0005f;
        params.iterations = 40;

        for (int step = 0; step < 50; ++step)
        {
            solver.Step(grid, params, kDt);
        }

        double const after = grid.TotalDensity();

        std::printf("       mass %.4f -> %.4f\n", before, after);

        CHECK(std::abs(after - before) < 1e-3 * before);
    }

    void Solver_AdvectionWithZeroVelocityIsIdentity()
    {
        FluidGrid grid(16);
        for (int j = 1; j <= 16; ++j)
        {
            for (int i = 1; i <= 16; ++i)
            {
                grid.dens[grid.Index(i, j)] = static_cast<float>(i * 31 + j * 7);
            }
        }
        std::vector<float> const expected = grid.dens;

        BandDispatcher dispatcher(nullptr, 1);
        Solver solver(dispatcher);
        solver.Step(grid, SolverParams{}, kDt); // viscosité et diffusion nulles

        for (int j = 1; j <= 16; ++j)
        {
            for (int i = 1; i <= 16; ++i)
            {
                CHECK(grid.dens[grid.Index(i, j)] == expected[grid.Index(i, j)]);
            }
        }
    }

    void Solver_StepConsumesSources()
    {
        FluidGrid grid(16);
        grid.AddDensitySource(8, 8, 10.0f);
        grid.AddVelocitySource(8, 8, vec2(1.0f, 0.0f));

        BandDispatcher dispatcher(nullptr, 1);
        Solver solver(dispatcher);
        solver.Step(grid, SolverParams{}, kDt);

        CHECK(grid.TotalDensity() > 0.0);

        for (std::size_t idx = 0; idx < grid.CellCount(); ++idx)
        {
            CHECK(grid.u0[idx] == 0.0f && grid.v0[idx] == 0.0f && grid.dens0[idx] == 0.0f);
        }
    }

    void Solver_WallsBlockNormalVelocity()
    {
        FluidGrid grid(16);
        for (int j = 1; j <= 16; ++j)
        {
            for (int i = 1; i <= 16; ++i)
            {
                grid.u0[grid.Index(i, j)] = 10.0f; // pousse tout le fluide vers la paroi droite
            }
        }

        BandDispatcher dispatcher(nullptr, 1);
        Solver solver(dispatcher);
        solver.Step(grid, SolverParams{}, kDt);

        // Paroi verticale : u fantôme = −u voisin -> vitesse normale nulle sur la paroi
        for (int k = 1; k <= 16; ++k)
        {
            CHECK(grid.u[grid.Index(0, k)] == -grid.u[grid.Index(1, k)]);
            CHECK(grid.u[grid.Index(17, k)] == -grid.u[grid.Index(16, k)]);
        }
    }

    void Solver_ParallelMatchesSequentialBitwise()
    {
        for (LinearSolver linear : { LinearSolver::RedBlackGaussSeidel, LinearSolver::Jacobi })
        {
            SolverParams params;
            params.viscosity    = 0.0001f;
            params.diffusion    = 0.0001f;
            params.linearSolver = linear;

            FluidGrid      sequential(64);
            BandDispatcher sequentialDispatcher(nullptr, 1);
            RunScenario(sequential, sequentialDispatcher, params, 30);

            FluidGrid      parallel(64);
            ThreadPool     pool(4);
            BandDispatcher parallelDispatcher(&pool, 13); // nombre de bandes qui ne divise pas N
            RunScenario(parallel, parallelDispatcher, params, 30);

            CHECK(sequential.TotalDensity() > 0.0);
            CHECK(FieldsEqual(sequential, parallel));
        }
    }

    void Solver_DeterministicAcrossRuns()
    {
        SolverParams params;
        params.viscosity = 0.0001f;

        ThreadPool pool(4);
        FluidGrid first(48);
        FluidGrid second(48);

        {
            BandDispatcher dispatcher(&pool, 16);
            RunScenario(first, dispatcher, params, 20);
        }

        {
            BandDispatcher dispatcher(&pool, 16);
            RunScenario(second, dispatcher, params, 20);
        }

        CHECK(FieldsEqual(first, second));
    }
} 

int main()
{
    Run("FluidGrid indexing includes ghost cells", FluidGrid_IndexingIncludesGhostCells);
    Run("FluidGrid sources outside interior are ignored", FluidGrid_SourcesOutsideInteriorAreIgnored);
    Run("BandDispatcher covers every row exactly once", BandDispatcher_CoversEveryRowExactlyOnce);
    Run("BandDispatcher bands are balanced", BandDispatcher_BandsAreBalanced);
    Run("Solver projection removes divergence", Solver_ProjectionRemovesDivergence);
    Run("Solver projection residual shrinks with resolution", Solver_ProjectionResidualShrinksWithResolution);
    Run("Solver red-black converges faster than Jacobi", Solver_RedBlackConvergesFasterThanJacobi);
    Run("Solver conserves mass without velocity", Solver_MassConservedWithoutVelocity);
    Run("Solver advection with zero velocity is identity", Solver_AdvectionWithZeroVelocityIsIdentity);
    Run("Solver step consumes sources", Solver_StepConsumesSources);
    Run("Solver walls block normal velocity", Solver_WallsBlockNormalVelocity);
    Run("Solver parallel == sequential (bitwise)", Solver_ParallelMatchesSequentialBitwise);
    Run("Solver deterministic across runs", Solver_DeterministicAcrossRuns);

    return test::Finish();
}
