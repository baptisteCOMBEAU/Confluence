#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <stdexcept>

#include <vector>

#include "core/ThreadPool.hpp"
#include "grid/BandDispatcher.h"
#include "grid/FluidGrid.h"
#include "grid/PressureRow.h"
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
    float InteriorDivergenceAfterProjection(int _cellsPerSide, LinearSolver _linear, int _iterations, float* _before = nullptr,
                                            float _sorWeight = 1.0f)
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
        params.sorWeight = _sorWeight;

        solver.Project(grid, params);

        return Solver::MaxDivergence(grid, kWallMargin);
    }

    void PressureRow_SimdMatchesScalarBitwise()
    {
        // Toutes les longueurs de fin de ligne possibles, et les deux couleurs
        for (int n = 1; n <= 40; ++n)
        {
            std::size_t const stride = static_cast<std::size_t>(n) + 2;

            std::vector<float> rhs(3 * stride);
            std::vector<float> initial(3 * stride);
            for (std::size_t k = 0; k < initial.size(); ++k)
            {
                initial[k] = std::sin(12.9898f * static_cast<float>(k + 1));
                rhs[k] = 0.1f * std::cos(78.233f * static_cast<float>(k + 1));
            }

            for (int firstColumn : { 1, 2 })
            {
                for (float omega : { 1.0f, 1.8f })
                {
                    std::vector<float> scalar = initial;
                    std::vector<float> simd = initial;

                    // Ligne du milieu : les deux autres sont ses voisines
                    RelaxPressureRowScalar(scalar.data() + stride, rhs.data() + stride, stride, firstColumn, n, omega);
                    RelaxPressureRow(simd.data() + stride, rhs.data() + stride, stride, firstColumn, n, omega);

                    CHECK(std::memcmp(scalar.data(), simd.data(), scalar.size() * sizeof(float)) == 0);
                    CHECK(n < firstColumn || scalar != initial);
                }
            }
        }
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

    // Grille MAC : D∘G est le Laplacien résolu, le résidu tend vers zéro jusque contre les parois
    void Solver_ProjectionIsExactUpToWalls()
    {
        FluidGrid grid(32);
        FillDivergentVelocity(grid);

        BandDispatcher dispatcher(nullptr, 1);
        Solver solver(dispatcher);

        solver.Project(grid, SolverParams{ 0.0f, 0.0f, 0, LinearSolver::RedBlackGaussSeidel });
        float const before = Solver::MaxDivergence(grid);

        SolverParams params;
        params.iterations = 2000;
        solver.Project(grid, params);
        float const after = Solver::MaxDivergence(grid);

        std::printf("       max|div| with walls %.3f -> %.2e\n", before, after);
        CHECK(after < 1e-4f * before);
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
        SolverParams params;
        params.iterations = 1000; // pression convergée : on teste la condition aux limites, pas le solveur
        solver.Step(grid, params, kDt);

        // Grille MAC : les faces de paroi portent la vitesse normale, nulle
        for (int k = 1; k <= 16; ++k)
        {
            CHECK(grid.u[grid.Index(1, k)] == 0.0f && grid.u[grid.Index(17, k)] == 0.0f);
            CHECK(grid.v[grid.Index(k, 1)] == 0.0f && grid.v[grid.Index(k, 17)] == 0.0f);
        }

        // Le fluide poussé contre la paroi droite ne la traverse pas : aucune cellule ne se remplit ni ne se vide
        CHECK(Solver::MaxDivergence(grid) < 1e-2f);
    }

    void Solver_ParallelMatchesSequentialBitwise()
    {
        for (LinearSolver linear : { LinearSolver::RedBlackGaussSeidel, LinearSolver::Jacobi })
        {
            SolverParams params;
            params.viscosity    = 0.0001f;
            params.diffusion    = 0.0001f;
            params.linearSolver = linear;

            FluidGrid      sequential(128);
            BandDispatcher sequentialDispatcher(nullptr, 1);
            RunScenario(sequential, sequentialDispatcher, params, 30);

            CHECK(sequential.TotalDensity() > 0.0);

            // Avec le thread appelant : 2, 3, 5 et 8 threads de calcul
            for (std::size_t workers : { 1u, 2u, 4u, 7u })
            {
                FluidGrid      parallel(128);
                ThreadPool     pool(workers);
                BandDispatcher parallelDispatcher(&pool, 13); // nombre de bandes qui ne divise pas N
                RunScenario(parallel, parallelDispatcher, params, 30);

                CHECK(FieldsEqual(sequential, parallel));
            }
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

    // --- Obstacles ----------------------------------------------------------------

    int CountSolidCells(FluidGrid const& _grid)
    {
        int count = 0;
        for (int j = 1; j <= _grid.CellsPerSide(); ++j)
        {
            for (int i = 1; i <= _grid.CellsPerSide(); ++i)
            {
                if (_grid.IsSolid(i, j))
                    ++count;
            }
        }
        return count;
    }

    // Densité totale des cellules fluides de colonne >= _firstColumn
    double DensityFromColumn(FluidGrid const& _grid, int _firstColumn)
    {
        double total = 0.0;
        for (int j = 1; j <= _grid.CellsPerSide(); ++j)
        {
            for (int i = _firstColumn; i <= _grid.CellsPerSide(); ++i)
            {
                if (!_grid.IsSolid(i, j))
                    total += _grid.dens[_grid.Index(i, j)];
            }
        }
        return total;
    }

    // Divergence MAC d'une cellule : flux sortant par ses quatre faces, / h
    float CellDivergence(FluidGrid const& _grid, std::size_t _idx)
    {
        std::size_t const stride = static_cast<std::size_t>(_grid.Stride());
        float const flux = (_grid.u[_idx + 1] - _grid.u[_idx]) + (_grid.v[_idx + stride] - _grid.v[_idx]);
        return static_cast<float>(_grid.CellsPerSide()) * flux;
    }

    // Max |div| des cellules fluides dont la distance de Tchebychev au solide est dans [_minDistance, _maxDistance],
    // parois extérieures comprises (aucune marge)
    float MaxDivergenceAtSolidDistance(FluidGrid const& _grid, int _minDistance, int _maxDistance)
    {
        int const n = _grid.CellsPerSide();
        float maxDiv = 0.0f;

        for (int j = 1; j <= n; ++j)
        {
            for (int i = 1; i <= n; ++i)
            {
                std::size_t const idx = _grid.Index(i, j);
                int const d = _grid.SolidDistance()[idx];
                if (_grid.IsSolid(idx) || d < _minDistance || d > _maxDistance)
                    continue;

                maxDiv = std::max(maxDiv, std::abs(CellDivergence(_grid, idx)));
            }
        }
        return maxDiv;
    }

    void FluidGrid_SetSolidIgnoresGhostCells()
    {
        FluidGrid grid(8);
        grid.SetSolid(0, 3, true);
        grid.SetSolid(3, 9, true);
        grid.UpdateObstacles();

        CHECK(!grid.IsSolid(0, 3) && !grid.IsSolid(3, 9));
        CHECK(grid.ObstacleCells().empty());
    }

    void FluidGrid_ObstacleMaskListsFluidNeighbours()
    {
        FluidGrid grid(8);
        grid.SetSolid(4, 4, true); // isolée : fluide des 4 côtés
        grid.SetSolid(1, 1, true); // coin : les fantômes ne comptent pas comme fluide
        grid.UpdateObstacles();

        CHECK(grid.ObstacleCells().size() == 2u);

        for (ObstacleCell const& cell : grid.ObstacleCells())
        {
            if (cell.idx == grid.Index(4, 4))
                CHECK(cell.fluidMask == (FluidLeft | FluidRight | FluidDown | FluidUp));
            else
                CHECK(cell.idx == grid.Index(1, 1) && cell.fluidMask == (FluidRight | FluidUp));
        }

        // (4, 4) est fluide de part et d'autre ; (1, 1) non
        CHECK(grid.ThinObstacleCellCount() == 1);
    }

    void FluidGrid_NewSolidCellsAreZeroedAndRejectSources()
    {
        FluidGrid grid(8);
        std::size_t const idx = grid.Index(5, 5);
        grid.dens[idx] = 3.0f;
        grid.u[idx] = 1.0f;
        grid.p[idx] = 2.0f;
        grid.AddDensitySource(5, 5, 4.0f); // posée avant l'obstacle, dans la même image

        grid.SetSolid(5, 5, true);
        grid.UpdateObstacles();

        CHECK(grid.dens[idx] == 0.0f && grid.u[idx] == 0.0f && grid.p[idx] == 0.0f && grid.dens0[idx] == 0.0f);

        grid.AddDensitySource(5, 5, 4.0f);
        grid.AddVelocitySource(5, 5, vec2(1.0f));
        CHECK(grid.dens0[idx] == 0.0f && grid.u0[idx] == 0.0f);
    }

    void FluidGrid_FluidBoundaryCellsSurroundBlock()
    {
        FluidGrid grid(8);
        grid.AddSolidRect(4, 4, 5, 5);
        grid.UpdateObstacles();

        std::vector<std::size_t> const& cells = grid.FluidBoundaryCells();
        std::vector<std::size_t> const& rowStart = grid.FluidBoundaryRowStart();

        // 2 cellules par côté du bloc 2x2, sur les lignes 3 à 6
        CHECK(cells.size() == 8u);
        CHECK(rowStart[9] == cells.size());

        for (int j = 1; j <= 8; ++j)
        {
            std::size_t const expected = (j >= 3 && j <= 6) ? 2u : 0u;
            CHECK(rowStart[static_cast<std::size_t>(j) + 1] - rowStart[static_cast<std::size_t>(j)] == expected);
        }

        for (std::size_t idx : cells)
            CHECK(!grid.IsSolid(idx));

        // Retirer l'obstacle vide toutes les listes
        grid.ClearObstacles();
        grid.UpdateObstacles();
        CHECK(grid.ObstacleCells().empty() && grid.FluidBoundaryCells().empty());
    }

    void FluidGrid_SolidDistanceIsChebyshev()
    {
        FluidGrid grid(16);
        grid.SetSolid(8, 8, true);
        grid.UpdateObstacles();

        std::vector<std::uint8_t> const& distance = grid.SolidDistance();
        CHECK(distance[grid.Index(8, 8)] == 0);
        CHECK(distance[grid.Index(9, 9)] == 1);
        CHECK(distance[grid.Index(10, 9)] == 2);
        CHECK(distance[grid.Index(4, 12)] == 4);
        CHECK(distance[grid.Index(1, 16)] == 8);
        CHECK(distance[grid.Index(0, 8)] == 255); // fantôme
    }

    void FluidGrid_SolidCircleHasNoThinCells()
    {
        for (float radius : { 1.5f, 2.0f, 2.7f, 4.0f, 6.3f })
        {
            for (vec2 center : { vec2(16.0f, 16.0f), vec2(16.5f, 15.3f), vec2(2.0f, 3.0f) })
            {
                FluidGrid grid(32);
                grid.AddSolidCircle(center, radius);
                grid.UpdateObstacles();

                CHECK(CountSolidCells(grid) > 0);
                CHECK(grid.ThinObstacleCellCount() == 0);

                // Aucune cellule hors du disque
                for (ObstacleCell const& cell : grid.ObstacleCells())
                {
                    float const i = static_cast<float>(cell.idx % static_cast<std::size_t>(grid.Stride()));
                    float const j = static_cast<float>(cell.idx / static_cast<std::size_t>(grid.Stride()));
                    CHECK((i - center.x) * (i - center.x) + (j - center.y) * (j - center.y) <= radius * radius);
                }
            }
        }

        // Trop petit pour garder une cellule avec voisines horizontale et verticale : tout est érodé
        FluidGrid tiny(16);
        tiny.AddSolidCircle(vec2(8.0f, 8.0f), 0.9f);
        CHECK(CountSolidCells(tiny) == 0);
    }

    void FluidGrid_RemoveThinObstaclesKeepsThickOnes()
    {
        FluidGrid grid(16);
        grid.AddSolidRect(5, 3, 5, 10);   // mur vertical d'une cellule : fuit
        grid.AddSolidRect(10, 10, 12, 12); // bloc 3x3 : garde
        grid.AddSolidRect(1, 3, 1, 10);   // contre la paroi extérieure : pas de fluide à gauche, garde
        for (int k = 0; k < 4; ++k)
            grid.SetSolid(10 + k, 2 + k, true); // diagonale : retirée en cascade

        int const removed = grid.RemoveThinObstacles();
        grid.UpdateObstacles();

        CHECK(removed == 8 + 4);
        CHECK(grid.ThinObstacleCellCount() == 0);
        CHECK(CountSolidCells(grid) == 9 + 8);
        CHECK(grid.IsSolid(11, 11) && grid.IsSolid(1, 5) && !grid.IsSolid(5, 5));
    }

    void FluidGrid_CopyObstaclesFromResamples()
    {
        FluidGrid coarse(32);
        coarse.AddSolidRect(9, 9, 16, 16);

        FluidGrid fine(128);
        fine.CopyObstaclesFrom(coarse);
        CHECK(fine.IsSolid(33, 33) && fine.IsSolid(64, 64));
        CHECK(!fine.IsSolid(32, 32) && !fine.IsSolid(65, 65));
        CHECK(CountSolidCells(fine) == 32 * 32);

        // Un mur de 2 cellules devient 1 cellule en divisant par 2 : retiré car il fuirait
        FluidGrid source(32);
        source.AddSolidRect(15, 5, 16, 25);
        FluidGrid halved(16);
        halved.CopyObstaclesFrom(source);
        halved.UpdateObstacles();
        CHECK(CountSolidCells(halved) == 0);

        // La copie remplace les obstacles existants
        FluidGrid target(32);
        target.AddSolidRect(1, 1, 4, 4);
        target.CopyObstaclesFrom(coarse);
        CHECK(!target.IsSolid(2, 2) && target.IsSolid(10, 10));
    }

    void Solver_ThickWallBlocksDensityAndNormalVelocity()
    {
        constexpr int kN = 32;
        constexpr int kWallFirst = 15;
        constexpr int kWallLast = 18;

        for (LinearSolver linear : { LinearSolver::RedBlackGaussSeidel, LinearSolver::Jacobi })
        {
            FluidGrid grid(kN);
            grid.AddSolidRect(kWallFirst, 1, kWallLast, kN); // coupe le domaine en deux

            BandDispatcher dispatcher(nullptr, 1);
            Solver solver(dispatcher);
            SolverParams params;
            params.viscosity = 0.0001f;
            params.diffusion = 0.0001f;
            params.linearSolver = linear;

            for (int step = 0; step < 60; ++step)
            {
                for (int j = 10; j <= 22; ++j)
                {
                    grid.AddDensitySource(8, j, 100.0f);
                    grid.AddVelocitySource(8, j, vec2(20.0f, 0.0f)); // pousse vers le mur
                }
                solver.Step(grid, params, kDt);
            }

            double const left = DensityFromColumn(grid, 1) - DensityFromColumn(grid, kWallFirst);
            double const right = DensityFromColumn(grid, kWallLast + 1);
            std::printf("       %s: density left %.1f   right %.3g\n", linear == LinearSolver::Jacobi ? "Jacobi" : "RB-GS ", left, right);

            CHECK(left > 0.0);
            CHECK(right <= 1e-6 * left);

            // Toutes les faces du mur sont fermées : celles qui le bordent (gauche de la 1re colonne,
            // droite de la dernière) et celles à l'intérieur
            for (int j = 1; j <= kN; ++j)
            {
                for (int i = kWallFirst; i <= kWallLast + 1; ++i)
                    CHECK(grid.u[grid.Index(i, j)] == 0.0f);
                for (int i = kWallFirst; i <= kWallLast; ++i)
                    CHECK(grid.v[grid.Index(i, j)] == 0.0f);
            }
        }
    }

    void Solver_ProjectionRemovesDivergenceAroundObstacle()
    {
        constexpr int kFarFromSolid = 4; // comme le bench : la couche de 2-3 cellules est mesurée à part

        for (LinearSolver linear : { LinearSolver::RedBlackGaussSeidel, LinearSolver::Jacobi })
        {
            FluidGrid grid(32);
            grid.AddSolidRect(13, 12, 19, 20);
            grid.UpdateObstacles();
            FillDivergentVelocity(grid);

            BandDispatcher dispatcher(nullptr, 1);
            Solver solver(dispatcher);
            SolverParams params;
            params.linearSolver = linear;
            params.iterations = 2000;

            // 0 itération : applique seulement les conditions aux limites, pour mesurer l'état initial
            solver.Project(grid, SolverParams{ 0.0f, 0.0f, 0, linear });
            float const farBefore = MaxDivergenceAtSolidDistance(grid, kFarFromSolid, 255);
            float const ringBefore = MaxDivergenceAtSolidDistance(grid, 2, kFarFromSolid - 1);
            float const alongBefore = MaxDivergenceAtSolidDistance(grid, 1, 1);

            solver.Project(grid, params);
            float const farAfter = MaxDivergenceAtSolidDistance(grid, kFarFromSolid, 255);
            float const ringAfter = MaxDivergenceAtSolidDistance(grid, 2, kFarFromSolid - 1);
            float const alongAfter = MaxDivergenceAtSolidDistance(grid, 1, 1);

            std::printf("       %s: far %.3f -> %.2e   ring d=2..%d %.3f -> %.2e   along solid %.3f -> %.2e\n",
                        linear == LinearSolver::Jacobi ? "Jacobi" : "RB-GS ", farBefore, farAfter, kFarFromSolid - 1,
                        ringBefore, ringAfter, alongBefore, alongAfter);

            // Grille MAC : projection exacte partout, contre l'obstacle et les parois compris
            CHECK(farAfter < 1e-3f * farBefore);
            CHECK(ringAfter < 1e-3f * ringBefore);
            CHECK(alongAfter < 1e-3f * alongBefore);
        }
    }

    void Solver_SorConvergesFasterThanGaussSeidel()
    {
        constexpr int kIterations = 100;
        float const gaussSeidel = InteriorDivergenceAfterProjection(32, LinearSolver::RedBlackGaussSeidel, kIterations);

        for (float omega : { 1.5f, 1.7f, 1.85f })
        {
            float const sor = InteriorDivergenceAfterProjection(32, LinearSolver::RedBlackGaussSeidel, kIterations, nullptr, omega);
            std::printf("       %d iterations: GS %.4f   SOR w=%.2f %.4f\n", kIterations, gaussSeidel, omega, sor);
            CHECK(sor < 0.5f * gaussSeidel);
        }
    }

    void Solver_SorWeightOutsideRangeThrows()
    {
        for (float omega : { 0.0f, 2.0f, -1.0f, std::nanf("") })
        {
            FluidGrid grid(8);
            BandDispatcher dispatcher(nullptr, 1);
            Solver solver(dispatcher);
            SolverParams params;
            params.sorWeight = omega;

            bool thrown = false;
            try
            {
                solver.Step(grid, params, kDt);
            }
            catch (std::invalid_argument const&)
            {
                thrown = true;
            }
            CHECK(thrown);
        }
    }

    // Même solution convergée avec ou sans SOR : valide les valeurs Neumann précalculées aux bords d'obstacle
    void Solver_SorWithObstaclesConvergesToSameSolution()
    {
        auto project = [](float _omega) {
            FluidGrid grid(32);
            grid.AddSolidRect(13, 12, 19, 20);
            grid.AddSolidCircle(vec2(7.0f, 25.0f), 3.0f);
            grid.UpdateObstacles();
            FillDivergentVelocity(grid);

            BandDispatcher dispatcher(nullptr, 1);
            Solver solver(dispatcher);
            SolverParams params;
            params.iterations = 3000;
            params.sorWeight = _omega;
            solver.Project(grid, params);
            return grid;
        };

        FluidGrid const reference = project(1.0f);
        FluidGrid const relaxed = project(1.8f);

        float maxDiff = 0.0f;
        for (std::size_t idx = 0; idx < reference.CellCount(); ++idx)
        {
            if (reference.IsSolid(idx))
                continue;
            maxDiff = std::max({ maxDiff, std::abs(reference.u[idx] - relaxed.u[idx]), std::abs(reference.v[idx] - relaxed.v[idx]) });
        }

        std::printf("       max |u_GS - u_SOR| = %.2e\n", maxDiff);
        CHECK(maxDiff < 1e-3f);
    }

    void Solver_ParallelMatchesSequentialWithObstacles()
    {
        auto addObstacles = [](FluidGrid& _grid) {
            _grid.AddSolidCircle(vec2(64.0f, 60.0f), 12.0f);
            _grid.AddSolidRect(80, 16, 87, 48);
        };

        struct Variant
        {
            LinearSolver linear;
            float        omega;
        };

        for (Variant variant : { Variant{ LinearSolver::RedBlackGaussSeidel, 1.0f }, Variant{ LinearSolver::RedBlackGaussSeidel, 1.8f },
                                 Variant{ LinearSolver::Jacobi, 1.0f } })
        {
            SolverParams params;
            params.viscosity    = 0.0001f;
            params.diffusion    = 0.0001f;
            params.linearSolver = variant.linear;
            params.sorWeight    = variant.omega;

            FluidGrid sequential(128);
            addObstacles(sequential);
            BandDispatcher sequentialDispatcher(nullptr, 1);
            RunScenario(sequential, sequentialDispatcher, params, 30);

            FluidGrid parallel(128);
            addObstacles(parallel);
            ThreadPool     pool(4);
            BandDispatcher parallelDispatcher(&pool, 13);
            RunScenario(parallel, parallelDispatcher, params, 30);

            CHECK(!sequential.ObstacleCells().empty());
            CHECK(FieldsEqual(sequential, parallel));
        }
    }

    // --- Boîte ouverte --------------------------------------------------------------

    FluidGrid MakeTunnel(int _cellsPerSide, float _speed)
    {
        FluidGrid grid(_cellsPerSide);
        grid.SetWindTunnel({ .enabled = true, .inflowSpeed = _speed });
        for (int j = 1; j <= _cellsPerSide; ++j)
        {
            for (int i = 1; i <= _cellsPerSide + 1; ++i)
                grid.u[grid.Index(i, j)] = _speed;
        }
        return grid;
    }

    void Solver_OpenBoxKeepsUniformFlow()
    {
        FluidGrid grid = MakeTunnel(32, 0.25f);
        grid.SetInflowDensity(5, 10, 1.0f, 0.0f);
        grid.SetInflowDensity(20, 25, 0.0f, 1.0f);

        BandDispatcher dispatcher(nullptr, 1);
        Solver solver(dispatcher);
        for (int step = 0; step < 200; ++step)
            solver.Step(grid, SolverParams{}, kDt);

        for (int j = 1; j <= 32; ++j)
        {
            for (int i = 1; i <= 33; ++i)
                CHECK(std::abs(grid.u[grid.Index(i, j)] - 0.25f) < 1e-5f);
        }

        // Chaque colorant traverse la boîte sur ses lignes, sans se mélanger
        CHECK(std::abs(grid.dens[grid.Index(32, 7)] - 1.0f) < 1e-3f && grid.dens2[grid.Index(32, 7)] < 1e-3f);
        CHECK(std::abs(grid.dens2[grid.Index(32, 22)] - 1.0f) < 1e-3f && grid.dens[grid.Index(32, 22)] < 1e-3f);
    }

    void Solver_OpenBoxProjectionConservesFlux()
    {
        for (LinearSolver linear : { LinearSolver::RedBlackGaussSeidel, LinearSolver::Jacobi })
        {
            FluidGrid grid = MakeTunnel(32, 0.25f);
            grid.AddSolidCircle(vec2(10.0f, 16.0f), 4.0f);

            BandDispatcher dispatcher(nullptr, 1);
            Solver solver(dispatcher);
            SolverParams params;
            params.viscosity = 0.0001f;
            params.linearSolver = linear;
            params.iterations = 4000;
            for (int step = 0; step < 3; ++step)
                solver.Step(grid, params, kDt);

            float in = 0.0f;
            float out = 0.0f;
            for (int j = 1; j <= 32; ++j)
            {
                in += grid.u[grid.Index(1, j)];
                out += grid.u[grid.Index(33, j)];
            }

            float const divergence = Solver::MaxDivergence(grid);
            std::printf("       flux in %.4f   out %.4f   max|div| %.2e\n", in, out, divergence);
            CHECK(std::abs(out - in) < 1e-3f * in);
            CHECK(divergence < 1e-3f);
        }
    }

    // Une tache transportée à travers la boîte garde mieux son maximum avec MacCormack, sans dépasser les bornes de départ
    void Solver_MacCormackKeepsDetails()
    {
        auto peakAfterTransport = [](bool _macCormack) {
            FluidGrid grid = MakeTunnel(128, 0.115f); // déplacement non entier : 1.47 cellule par pas
            for (int j = 1; j <= 128; ++j)
            {
                for (int i = 1; i <= 128; ++i)
                {
                    float const dx = static_cast<float>(i) - 15.0f;
                    float const dy = static_cast<float>(j) - 64.0f;
                    grid.dens[grid.Index(i, j)] = std::exp(-(dx * dx + dy * dy) / 12.0f);
                }
            }

            BandDispatcher dispatcher(nullptr, 1);
            Solver solver(dispatcher);
            SolverParams params;
            params.macCormack = _macCormack;
            for (int step = 0; step < 20; ++step)
                solver.Step(grid, params, kDt);

            float const low = *std::min_element(grid.dens.begin(), grid.dens.end());
            CHECK(low >= 0.0f);
            return *std::max_element(grid.dens.begin(), grid.dens.end());
        };

        float const semiLagrangian = peakAfterTransport(false);
        float const macCormack = peakAfterTransport(true);
        std::printf("       peak 1.000 -> semi-Lagrangian %.3f   MacCormack %.3f\n", semiLagrangian, macCormack);
        CHECK(macCormack > semiLagrangian + 0.1f);
        CHECK(macCormack <= 1.0f);
    }

    void Solver_MacCormackParallelMatchesSequential()
    {
        for (bool open : { false, true })
        {
            auto run = [open](BandDispatcher& _dispatcher) {
                FluidGrid grid = open ? MakeTunnel(128, 0.25f) : FluidGrid(128);
                grid.SetInflowDensity(40, 80, 0.0f, 1.0f);
                grid.AddSolidCircle(vec2(64.0f, 60.0f), 12.0f);
                SolverParams params;
                params.viscosity = 0.0001f;
                params.diffusion = 0.0001f;
                params.macCormack = true;
                RunScenario(grid, _dispatcher, params, 30);
                return grid;
            };

            BandDispatcher sequentialDispatcher(nullptr, 1);
            ThreadPool pool(4);
            BandDispatcher parallelDispatcher(&pool, 13);
            FluidGrid const sequential = run(sequentialDispatcher);
            FluidGrid const parallel = run(parallelDispatcher);
            CHECK(sequential.TotalDensity() > 0.0);
            CHECK(FieldsEqual(sequential, parallel) && sequential.dens2 == parallel.dens2);
        }
    }

    void Solver_DiskShedsVortices()
    {
        constexpr int   kN        = 128;
        constexpr float kSpeed    = 0.15f;
        constexpr float kDiameter = 0.12f;

        auto run = [&](BandDispatcher& _dispatcher, int& _crossings, float& _strouhal) {
            FluidGrid grid = MakeTunnel(kN, kSpeed);
            grid.SetInflowDensity(55, 64, 1.0f, 0.0f);
            grid.SetInflowDensity(65, 74, 0.0f, 1.0f);
            grid.AddSolidCircle(vec2(0.25f * kN + 0.5f, 0.5f * kN + 0.5f), 0.5f * kDiameter * kN);
            for (int j = 55; j <= 74; ++j)
                grid.v[grid.Index(48, j)] = 0.3f * kSpeed; // rompt la symétrie

            Solver solver(_dispatcher);
            SolverParams params;
            params.sorWeight = 1.8f;

            // Vitesse transverse sur l'axe, 2.5 diamètres derrière le disque, une fois le régime établi
            std::size_t const probe = grid.Index(70, kN / 2);
            float previous = 0.0f;
            int first = 0;
            int last = 0;
            _crossings = 0;
            for (int step = 0; step < 800; ++step)
            {
                solver.Step(grid, params, kDt);
                float const v = grid.CellVelocity(probe).y;
                if (step > 400 && previous < 0.0f && v >= 0.0f)
                {
                    if (_crossings == 0)
                        first = step;
                    last = step;
                    ++_crossings;
                }
                previous = v;
            }
            _strouhal = _crossings > 1 ? static_cast<float>(_crossings - 1) * kDiameter / (static_cast<float>(last - first) * kDt * kSpeed) : 0.0f;
            return grid;
        };

        int crossings = 0;
        float strouhal = 0.0f;
        BandDispatcher sequentialDispatcher(nullptr, 1);
        FluidGrid const sequential = run(sequentialDispatcher, crossings, strouhal);

        std::printf("       %d periods   St = %.3f\n", crossings - 1, strouhal);
        CHECK(crossings >= 5);
        CHECK(strouhal > 0.14f && strouhal < 0.25f); // environ 0.2 pour un cylindre

        ThreadPool pool(4);
        BandDispatcher parallelDispatcher(&pool, 13);
        FluidGrid const parallel = run(parallelDispatcher, crossings, strouhal);
        CHECK(FieldsEqual(sequential, parallel) && sequential.dens2 == parallel.dens2);
    }
}

int main()
{
    Run("FluidGrid indexing includes ghost cells", FluidGrid_IndexingIncludesGhostCells);
    Run("FluidGrid sources outside interior are ignored", FluidGrid_SourcesOutsideInteriorAreIgnored);
    Run("BandDispatcher covers every row exactly once", BandDispatcher_CoversEveryRowExactlyOnce);
    Run("BandDispatcher bands are balanced", BandDispatcher_BandsAreBalanced);
    Run("PressureRow SIMD == scalar (bitwise)", PressureRow_SimdMatchesScalarBitwise);
    Run("Solver projection removes divergence", Solver_ProjectionRemovesDivergence);
    Run("Solver projection is exact up to walls", Solver_ProjectionIsExactUpToWalls);
    Run("Solver red-black converges faster than Jacobi", Solver_RedBlackConvergesFasterThanJacobi);
    Run("Solver conserves mass without velocity", Solver_MassConservedWithoutVelocity);
    Run("Solver advection with zero velocity is identity", Solver_AdvectionWithZeroVelocityIsIdentity);
    Run("Solver step consumes sources", Solver_StepConsumesSources);
    Run("Solver walls block normal velocity", Solver_WallsBlockNormalVelocity);
    Run("Solver parallel == sequential (bitwise)", Solver_ParallelMatchesSequentialBitwise);
    Run("Solver deterministic across runs", Solver_DeterministicAcrossRuns);
    Run("FluidGrid SetSolid ignores ghost cells", FluidGrid_SetSolidIgnoresGhostCells);
    Run("FluidGrid obstacle mask lists fluid neighbours", FluidGrid_ObstacleMaskListsFluidNeighbours);
    Run("FluidGrid new solid cells are zeroed and reject sources", FluidGrid_NewSolidCellsAreZeroedAndRejectSources);
    Run("FluidGrid fluid boundary cells surround block", FluidGrid_FluidBoundaryCellsSurroundBlock);
    Run("FluidGrid solid distance is Chebyshev", FluidGrid_SolidDistanceIsChebyshev);
    Run("FluidGrid solid circle has no thin cells", FluidGrid_SolidCircleHasNoThinCells);
    Run("FluidGrid RemoveThinObstacles keeps thick ones", FluidGrid_RemoveThinObstaclesKeepsThickOnes);
    Run("FluidGrid CopyObstaclesFrom resamples", FluidGrid_CopyObstaclesFromResamples);
    Run("Solver thick wall blocks density and normal velocity", Solver_ThickWallBlocksDensityAndNormalVelocity);
    Run("Solver projection removes divergence around obstacle", Solver_ProjectionRemovesDivergenceAroundObstacle);
    Run("Solver parallel == sequential with obstacles", Solver_ParallelMatchesSequentialWithObstacles);
    Run("Solver SOR converges faster than Gauss-Seidel", Solver_SorConvergesFasterThanGaussSeidel);
    Run("Solver SOR weight outside ]0, 2[ throws", Solver_SorWeightOutsideRangeThrows);
    Run("Solver SOR with obstacles converges to same solution", Solver_SorWithObstaclesConvergesToSameSolution);
    Run("Solver open box keeps uniform flow", Solver_OpenBoxKeepsUniformFlow);
    Run("Solver open box projection conserves flux", Solver_OpenBoxProjectionConservesFlux);
    Run("Solver MacCormack keeps details", Solver_MacCormackKeepsDetails);
    Run("Solver MacCormack parallel == sequential", Solver_MacCormackParallelMatchesSequential);
    Run("Solver disk sheds vortices", Solver_DiskShedsVortices);

    return test::Finish();
}
