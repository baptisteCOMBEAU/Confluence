#include "grid/Solver.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>

#include "grid/BandDispatcher.h"

namespace
{
    // Clamp de position
    float ClampSample(float _pos, float _maxPos)
    {
        // Guarde pour un possible NaN
        if (!(_pos >= 0.5f))
            return 0.5f;

        return _pos > _maxPos ? _maxPos : _pos;
    }

    bool HasObstacles(FluidGrid const& _grid)
    {
        return !_grid.ObstacleCells().empty();
    }

    // Somme des différences centrées (u[i+1] − u[i−1]) + (v[j+1] − v[j−1])
    // Divergence = sum × 0.5 / h.
    float CentralDifferenceSum(FluidGrid const& _grid, float const* _u, float const* _v, int _i, int _j)
    {
        float const dudx = _u[_grid.Index(_i + 1, _j)] - _u[_grid.Index(_i - 1, _j)];
        float const dvdy = _v[_grid.Index(_i, _j + 1)] - _v[_grid.Index(_i, _j - 1)];

        return dudx + dvdy;
    }

    // --- Advection ------------------------------------------------------------

    // Les 4 cellules et les poids de l'interpolation bilinéaire au pied de la caractéristique
    struct BilinearSample
    {
        std::size_t i00, i10, i01, i11;
        float s0, s1, t0, t1;
    };

    BilinearSample BackTrace(FluidGrid const& _grid, int _i, int _j, float _u, float _v, float _dt0, float _maxPos)
    {
        // Remonte la caractéristique
        float const x = ClampSample(static_cast<float>(_i) - _dt0 * _u, _maxPos);
        float const y = ClampSample(static_cast<float>(_j) - _dt0 * _v, _maxPos);

        int const i0 = static_cast<int>(x);
        int const j0 = static_cast<int>(y);

        BilinearSample sample;
        sample.i00 = _grid.Index(i0, j0);
        sample.i10 = _grid.Index(i0 + 1, j0);
        sample.i01 = _grid.Index(i0, j0 + 1);
        sample.i11 = _grid.Index(i0 + 1, j0 + 1);

        sample.s1 = x - static_cast<float>(i0);
        sample.t1 = y - static_cast<float>(j0);
        sample.s0 = 1.0f - sample.s1;
        sample.t0 = 1.0f - sample.t1;
        return sample;
    }

    // Comme BackTrace, mais la remontée s'arrête avant la première cellule solide rencontrée :
    // sans ça, une caractéristique peut sauter un mur et ramener du fluide de l'autre côté.
    // Sans solide sur le trajet, résultat identique au bit près à BackTrace
    BilinearSample BackTraceAroundObstacles(FluidGrid const& _grid, std::uint8_t const* _solid, std::uint8_t const* _solidDistance,
                                            int _i, int _j, float _u, float _v, float _dt0, float _maxPos)
    {
        float const dx = _dt0 * _u;
        float const dy = _dt0 * _v;
        float const distance = std::max(std::abs(dx), std::abs(dy));

        // Aucun solide à portée du trajet (le point le plus loin arrondit au plus à ceil(distance) cellules),
        // ou moins d'une demi-cellule de déplacement. NaN passe aussi par ici (BackTrace le gère)
        float const reach = static_cast<float>(_solidDistance[_grid.Index(_i, _j)]);
        if (!(distance > 0.5f) || distance + 1.0f < reach)
            return BackTrace(_grid, _i, _j, _u, _v, _dt0, _maxPos);

        // Un contrôle par cellule traversée : un écart plus grand pourrait sauter un mur.
        // Plafonné à la taille de la grille (au-delà, le point est de toute façon ramené dans la grille)
        float const maxChecks = static_cast<float>(_grid.CellsPerSide());
        int const checks = static_cast<int>(std::min(std::ceil(distance), maxChecks));
        float fraction = 1.0f;

        for (int k = 1; k <= checks; ++k)
        {
            float const t = static_cast<float>(k) / static_cast<float>(checks);
            float const x = ClampSample(static_cast<float>(_i) - t * dx, _maxPos);
            float const y = ClampSample(static_cast<float>(_j) - t * dy, _maxPos);

            // Cellule la plus proche du point (les fantômes ne sont jamais solides)
            int const ci = static_cast<int>(x + 0.5f);
            int const cj = static_cast<int>(y + 0.5f);

            if (_solid[_grid.Index(ci, cj)] != 0)
            {
                fraction = static_cast<float>(k - 1) / static_cast<float>(checks);
                break;
            }
        }

        return BackTrace(_grid, _i, _j, fraction * _u, fraction * _v, _dt0, _maxPos);
    }

    float Interpolate(float const* _d0, BilinearSample const& _s)
    {
        // Interpolation verticale dans chacune des deux colonnes, puis horizontale entre elles
        float const leftColumn  = _s.t0 * _d0[_s.i00] + _s.t1 * _d0[_s.i01];
        float const rightColumn = _s.t0 * _d0[_s.i10] + _s.t1 * _d0[_s.i11];

        return _s.s0 * leftColumn + _s.s1 * rightColumn;
    }

    // --- Bords --------------------------------------------------------------------

    void ApplyOuterBoundary(FluidGrid const& _grid, Boundary _b, std::vector<float>& _x)
    {
        int const n = _grid.CellsPerSide();
        float const signX = _b == Boundary::VelocityX ? -1.0f : 1.0f;
        float const signY = _b == Boundary::VelocityY ? -1.0f : 1.0f;

        for (int k = 1; k <= n; ++k)
        {
            _x[_grid.Index(0, k)] = signX * _x[_grid.Index(1, k)];
            _x[_grid.Index(n + 1, k)] = signX * _x[_grid.Index(n, k)];
            _x[_grid.Index(k, 0)] = signY * _x[_grid.Index(k, 1)];
            _x[_grid.Index(k, n + 1)] = signY * _x[_grid.Index(k, n)];
        }

        // Coins = moyenne des deux fantômes adjacents
        _x[_grid.Index(0, 0)] = 0.5f * (_x[_grid.Index(1, 0)] + _x[_grid.Index(0, 1)]);
        _x[_grid.Index(0, n + 1)] = 0.5f * (_x[_grid.Index(1, n + 1)] + _x[_grid.Index(0, n)]);
        _x[_grid.Index(n + 1, 0)] = 0.5f * (_x[_grid.Index(n, 0)] + _x[_grid.Index(n + 1, 1)]);
        _x[_grid.Index(n + 1, n + 1)] = 0.5f * (_x[_grid.Index(n, n + 1)] + _x[_grid.Index(n + 1, n)]);
    }

    // --- Projection -------------------------------------------------------------------
    //
    // Une voisine solide se comporte exactement comme une paroi extérieure : vitesse normale réfléchie (-u),
    // pression recopiée (Neumann, dp/dn = 0). Pour garder les boucles chaudes vectorisables, chaque passe
    // traite d'abord toute la ligne sans regarder le masque, puis recalcule les seules cellules fluides
    // au contact d'un obstacle (FluidBoundaryCells). Les valeurs écrites dans les cellules solides ne
    // sont jamais lues par une cellule fluide.

    // Applique _fix à chaque cellule fluide de bord des lignes [_rowBegin, _rowEnd[
    template <typename Fix>
    void ForEachFluidBoundaryCell(FluidGrid const& _grid, int _rowBegin, int _rowEnd, Fix&& _fix)
    {
        std::vector<std::size_t> const& cells = _grid.FluidBoundaryCells();
        std::vector<std::size_t> const& rowStart = _grid.FluidBoundaryRowStart();

        for (int j = _rowBegin; j < _rowEnd; ++j)
        {
            std::size_t const end = rowStart[static_cast<std::size_t>(j) + 1];
            for (std::size_t k = rowStart[static_cast<std::size_t>(j)]; k < end; ++k)
                _fix(cells[k], j);
        }
    }

    // Divergence avec réflexion de la vitesse normale contre les solides
    float BoundaryDivergenceSum(float const* _u, float const* _v, std::uint8_t const* _solid, std::size_t _idx, std::size_t _stride)
    {
        float const uL = _solid[_idx - 1] != 0 ? -_u[_idx] : _u[_idx - 1];
        float const uR = _solid[_idx + 1] != 0 ? -_u[_idx] : _u[_idx + 1];
        float const vD = _solid[_idx - _stride] != 0 ? -_v[_idx] : _v[_idx - _stride];
        float const vU = _solid[_idx + _stride] != 0 ? -_v[_idx] : _v[_idx + _stride];

        return (uR - uL) + (vU - vD);
    }

    // Poisson sans obstacle : moyenne des 4 voisines
    float RelaxPressure(float const* _p, float const* _rhs, std::size_t _idx, std::size_t _stride)
    {
        float const sum = _p[_idx - 1] + _p[_idx + 1] + _p[_idx - _stride] + _p[_idx + _stride];
        return (_rhs[_idx] + sum) * 0.25f;
    }

    // Poisson au contact d'un obstacle : voisines solides ignorées (Neumann exact)
    float RelaxPressureNeumann(float const* _p, float const* _rhs, std::uint8_t const* _solid, std::size_t _idx, std::size_t _stride)
    {
        std::size_t const neighbours[4] = { _idx - 1, _idx + 1, _idx - _stride, _idx + _stride };

        float sum = 0.0f;
        int count = 0;

        for (std::size_t nb : neighbours)
        {
            if (_solid[nb] == 0)
            {
                sum += _p[nb];
                ++count;
            }
        }

        // Cellule fluide enfermée entre quatre solides : pression indéterminée, sans effet
        return count > 0 ? (_rhs[_idx] + sum) / static_cast<float>(count) : 0.0f;
    }

    // 2e membre de Poisson = −h² × divergence = −0.5 × h × somme des différences centrées
    void ComputeDivergence(BandDispatcher& _dispatcher, FluidGrid& _grid)
    {
        int const n = _grid.CellsPerSide();
        std::size_t const stride = static_cast<std::size_t>(_grid.Stride());
        float const h = 1.0f / static_cast<float>(n);
        float const rhsScale = -0.5f * h;
        bool const obstacles = HasObstacles(_grid);

        float const* u = _grid.u.data();
        float const* v = _grid.v.data();
        float* div = _grid.div.data();
        std::uint8_t const* solid = _grid.SolidMask().data();

        _dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
            for (int j = _rowBegin; j < _rowEnd; ++j)
            {
                for (std::size_t idx = _grid.Index(1, j), last = _grid.Index(n, j); idx <= last; ++idx)
                    div[idx] = rhsScale * ((u[idx + 1] - u[idx - 1]) + (v[idx + stride] - v[idx - stride]));
            }

            if (obstacles)
            {
                ForEachFluidBoundaryCell(_grid, _rowBegin, _rowEnd, [&](std::size_t _idx, int) {
                    div[_idx] = rhsScale * BoundaryDivergenceSum(u, v, solid, _idx, stride);
                });
            }
        });
    }

    void PressureIterations(BandDispatcher& _dispatcher, FluidGrid& _grid, SolverParams const& _params)
    {
        int const n = _grid.CellsPerSide();
        std::size_t const stride = static_cast<std::size_t>(_grid.Stride());
        float const* rhs = _grid.div.data();
        std::uint8_t const* solid = _grid.SolidMask().data();
        bool const obstacles = HasObstacles(_grid);

        for (int iteration = 0; iteration < _params.iterations; ++iteration)
        {
            if (_params.linearSolver == LinearSolver::Jacobi)
            {
                float const* src = _grid.p.data();
                float* dst = _grid.scratch.data();

                _dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
                    for (int j = _rowBegin; j < _rowEnd; ++j)
                    {
                        for (std::size_t idx = _grid.Index(1, j), last = _grid.Index(n, j); idx <= last; ++idx)
                            dst[idx] = RelaxPressure(src, rhs, idx, stride);
                    }

                    // Jacobi ne lit que src : l'ordre des corrections est indifférent
                    if (obstacles)
                    {
                        ForEachFluidBoundaryCell(_grid, _rowBegin, _rowEnd, [&](std::size_t _idx, int) {
                            dst[_idx] = RelaxPressureNeumann(src, rhs, solid, _idx, stride);
                        });
                    }
                });

                std::swap(_grid.p, _grid.scratch);
            }
            else
            {
                float* p = _grid.p.data();

                // Une couleur ne lit que l'autre couleur : les corrections de bord d'une couleur
                // ne lisent donc que des valeurs que cette demi-passe ne modifie pas
                for (int color = 0; color < 2; ++color)
                {
                    _dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
                        for (int j = _rowBegin; j < _rowEnd; ++j)
                        {
                            // Première colonne de la couleur sur cette ligne
                            int const firstColumn = 1 + ((j + color + 1) & 1);

                            for (int i = firstColumn; i <= n; i += 2)
                            {
                                std::size_t const idx = _grid.Index(i, j);
                                p[idx] = RelaxPressure(p, rhs, idx, stride);
                            }
                        }

                        if (obstacles)
                        {
                            ForEachFluidBoundaryCell(_grid, _rowBegin, _rowEnd, [&](std::size_t _idx, int _j) {
                                int const i = static_cast<int>(_idx - _grid.Index(0, _j));

                                // Même couleur que la demi-passe en cours ?
                                if (((i + _j + color) & 1) == 0)
                                    p[_idx] = RelaxPressureNeumann(p, rhs, solid, _idx, stride);
                            });
                        }
                    });
                }
            }

            // Les obstacles n'ont plus besoin de valeurs fantômes : seuls les bords extérieurs sont mis à jour
            ApplyOuterBoundary(_grid, Boundary::Scalar, _grid.p);
        }
    }

    // Gradient centré = (p[+1] − p[−1]) / (2h), voisine solide remplacée par la cellule elle-même
    void SubtractPressureGradient(BandDispatcher& _dispatcher, FluidGrid& _grid)
    {
        int const n = _grid.CellsPerSide();
        std::size_t const stride = static_cast<std::size_t>(_grid.Stride());
        float const h = 1.0f / static_cast<float>(n);
        float const gradientScale = 0.5f / h;
        bool const obstacles = HasObstacles(_grid);

        float* u = _grid.u.data();
        float* v = _grid.v.data();
        float const* p = _grid.p.data();
        std::uint8_t const* solid = _grid.SolidMask().data();

        _dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
            // Les cellules de bord sont traitées à part : on garde leur vitesse avant la passe rapide
            // (au plus quelques cellules par ligne, une seule passe de gradient par projection)
            thread_local std::vector<float> savedU;
            thread_local std::vector<float> savedV;

            std::vector<std::size_t> const& rowStart = _grid.FluidBoundaryRowStart();
            if (obstacles)
            {
                std::size_t const first = rowStart[static_cast<std::size_t>(_rowBegin)];
                std::size_t const last = rowStart[static_cast<std::size_t>(_rowEnd)];
                savedU.resize(last - first);
                savedV.resize(last - first);

                ForEachFluidBoundaryCell(_grid, _rowBegin, _rowEnd, [&, k = std::size_t(0)](std::size_t _idx, int) mutable {
                    savedU[k] = u[_idx];
                    savedV[k] = v[_idx];
                    ++k;
                });
            }

            for (int j = _rowBegin; j < _rowEnd; ++j)
            {
                for (std::size_t idx = _grid.Index(1, j), last = _grid.Index(n, j); idx <= last; ++idx)
                {
                    u[idx] -= gradientScale * (p[idx + 1] - p[idx - 1]);
                    v[idx] -= gradientScale * (p[idx + stride] - p[idx - stride]);
                }
            }

            if (obstacles)
            {
                ForEachFluidBoundaryCell(_grid, _rowBegin, _rowEnd, [&, k = std::size_t(0)](std::size_t _idx, int) mutable {
                    float const pc = p[_idx];
                    float const pL = solid[_idx - 1] != 0 ? pc : p[_idx - 1];
                    float const pR = solid[_idx + 1] != 0 ? pc : p[_idx + 1];
                    float const pD = solid[_idx - stride] != 0 ? pc : p[_idx - stride];
                    float const pU = solid[_idx + stride] != 0 ? pc : p[_idx + stride];

                    u[_idx] = savedU[k] - gradientScale * (pR - pL);
                    v[_idx] = savedV[k] - gradientScale * (pU - pD);
                    ++k;
                });
            }
        });
    }
}

Solver::Solver(BandDispatcher& _dispatcher) : m_dispatcher(_dispatcher)
{
}

void Solver::Step(FluidGrid& _grid, SolverParams const& _params, float _dt)
{
    _grid.UpdateObstacles();

    VelocityStep(_grid, _params, _dt);
    DensityStep(_grid, _params, _dt);

    // Reset pour prochain Step
    ClearSources(_grid);
}

void Solver::Project(FluidGrid& _grid, SolverParams const& _params)
{
    _grid.UpdateObstacles();

    // L'appelant a pu modifier l'intérieur : fantômes et cellules solides remis en cohérence
    SetBoundary(_grid, Boundary::VelocityX, _grid.u);
    SetBoundary(_grid, Boundary::VelocityY, _grid.v);

    ProjectVelocity(_grid, _params);
}

float Solver::MaxDivergence(FluidGrid const& _grid, int _margin)
{
    int const n = _grid.CellsPerSide();

    int const first = 1 + std::max(0, _margin);
    int const last = n - std::max(0, _margin);

    float const h = 1.0f / static_cast<float>(n);
    float const divergenceScale = 0.5f / h;
    float maxDiv = 0.0f;

    for (int j = first; j <= last; ++j)
    {
        for (int i = first; i <= last; ++i)
        {
            // La différence centrée lirait la réflexion, pas le fluide
            bool const nearSolid = _grid.IsSolid(i, j) || _grid.IsSolid(i - 1, j) || _grid.IsSolid(i + 1, j)
                                || _grid.IsSolid(i, j - 1) || _grid.IsSolid(i, j + 1);
            if (nearSolid)
                continue;

            float const div = divergenceScale * CentralDifferenceSum(_grid, _grid.u.data(), _grid.v.data(), i, j);
            maxDiv = std::max(maxDiv, std::abs(div));
        }
    }
    return maxDiv;
}

void Solver::VelocityStep(FluidGrid& _grid, SolverParams const& _params, float _dt)
{
    // Sources
    AddVelocitySources(_grid, _dt);

    // Diffusion
    if (_params.viscosity > 0.0f)
    {
        std::swap(_grid.u0, _grid.u);
        Diffuse(_grid, _params, Boundary::VelocityX, _grid.u, _grid.u0, _params.viscosity, _dt);

        std::swap(_grid.v0, _grid.v);
        Diffuse(_grid, _params, Boundary::VelocityY, _grid.v, _grid.v0, _params.viscosity, _dt);
    }
    else
    {
        // Sans viscosité la diffusion est l'identité : seuls les bords sont à remettre à jour après les sources
        SetBoundary(_grid, Boundary::VelocityX, _grid.u);
        SetBoundary(_grid, Boundary::VelocityY, _grid.v);
    }

    // Projection
    ProjectVelocity(_grid, _params);

    // Advection
    std::swap(_grid.u0, _grid.u);
    std::swap(_grid.v0, _grid.v);
    AdvectVelocity(_grid, _dt);

    // Projection
    ProjectVelocity(_grid, _params);
}

void Solver::DensityStep(FluidGrid& _grid, SolverParams const& _params, float _dt)
{
    AddSource(_grid, _grid.dens, _grid.dens0, _dt);

    if (_params.diffusion > 0.0f)
    {
        std::swap(_grid.dens0, _grid.dens);
        Diffuse(_grid, _params, Boundary::Scalar, _grid.dens, _grid.dens0, _params.diffusion, _dt);
    }
    else
    {
        SetBoundary(_grid, Boundary::Scalar, _grid.dens);
    }

    std::swap(_grid.dens0, _grid.dens);
    Advect(_grid, Boundary::Scalar, _grid.dens, _grid.dens0, _grid.u, _grid.v, _dt);
}

void Solver::AddVelocitySources(FluidGrid& _grid, float _dt)
{
    float* u = _grid.u.data();
    float* v = _grid.v.data();
    float const* su = _grid.u0.data();
    float const* sv = _grid.v0.data();
    int const n = _grid.CellsPerSide();

    m_dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
        for (int j = _rowBegin; j < _rowEnd; ++j)
        {
            for (std::size_t idx = _grid.Index(1, j), last = _grid.Index(n, j); idx <= last; ++idx)
            {
                u[idx] += _dt * su[idx];
                v[idx] += _dt * sv[idx];
            }
        }
    });
}

void Solver::AddSource(FluidGrid const& _grid, std::vector<float>& _x, std::vector<float> const& _source, float _dt)
{
    float* x = _x.data();
    float const* src = _source.data();
    int const n = _grid.CellsPerSide();

    m_dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
        for (int j = _rowBegin; j < _rowEnd; ++j)
        {
            for (std::size_t idx = _grid.Index(1, j), last = _grid.Index(n, j); idx <= last; ++idx)
            {
                x[idx] += _dt * src[idx];
            }
        }
    });
}

void Solver::Diffuse(FluidGrid& _grid, SolverParams const& _params, Boundary _b, std::vector<float>& _x,
                     std::vector<float> const& _x0, float _coefficient, float _dt)
{
    float const n = static_cast<float>(_grid.CellsPerSide());
    float const a = _dt * _coefficient * n * n;

    LinearSolve(_grid, _params, _b, _x, _x0, a, 1.0f + 4.0f * a);
}

void Solver::AdvectVelocity(FluidGrid& _grid, float _dt)
{
    float* u = _grid.u.data();
    float* v = _grid.v.data();
    float const* u0 = _grid.u0.data();
    float const* v0 = _grid.v0.data();
    int const n = _grid.CellsPerSide();

    float const dt0 = _dt * static_cast<float>(n);
    float const maxPos = static_cast<float>(n) + 0.5f;
    bool const obstacles = HasObstacles(_grid);
    std::uint8_t const* solid = _grid.SolidMask().data();
    std::uint8_t const* solidDistance = _grid.SolidDistance().data();

    m_dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
        for (int j = _rowBegin; j < _rowEnd; ++j)
        {
            for (int i = 1; i <= n; ++i)
            {
                std::size_t const idx = _grid.Index(i, j);
                BilinearSample const sample = obstacles
                    ? BackTraceAroundObstacles(_grid, solid, solidDistance, i, j, u0[idx], v0[idx], dt0, maxPos)
                    : BackTrace(_grid, i, j, u0[idx], v0[idx], dt0, maxPos);

                u[idx] = Interpolate(u0, sample);
                v[idx] = Interpolate(v0, sample);
            }
        }
    });

    SetBoundary(_grid, Boundary::VelocityX, _grid.u);
    SetBoundary(_grid, Boundary::VelocityY, _grid.v);
}

void Solver::Advect(FluidGrid const& _grid, Boundary _b, std::vector<float>& _d, std::vector<float> const& _d0,
                    std::vector<float> const& _u, std::vector<float> const& _v, float _dt)
{
    float* d = _d.data();
    float const* d0 = _d0.data();
    float const* u = _u.data();
    float const* v = _v.data();
    int const n = _grid.CellsPerSide();

    float const dt0 = _dt * static_cast<float>(n);
    float const maxPos = static_cast<float>(n) + 0.5f;
    bool const obstacles = HasObstacles(_grid);
    std::uint8_t const* solid = _grid.SolidMask().data();
    std::uint8_t const* solidDistance = _grid.SolidDistance().data();

    m_dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
        for (int j = _rowBegin; j < _rowEnd; ++j)
        {
            for (int i = 1; i <= n; ++i)
            {
                std::size_t const idx = _grid.Index(i, j);
                BilinearSample const sample = obstacles
                    ? BackTraceAroundObstacles(_grid, solid, solidDistance, i, j, u[idx], v[idx], dt0, maxPos)
                    : BackTrace(_grid, i, j, u[idx], v[idx], dt0, maxPos);

                d[idx] = Interpolate(d0, sample);
            }
        }
    });

    SetBoundary(_grid, _b, _d);
}

void Solver::ProjectVelocity(FluidGrid& _grid, SolverParams const& _params)
{
    ComputeDivergence(m_dispatcher, _grid);
    SolvePressure(_grid, _params);
    SubtractPressureGradient(m_dispatcher, _grid);

    SetBoundary(_grid, Boundary::VelocityX, _grid.u);
    SetBoundary(_grid, Boundary::VelocityY, _grid.v);
}

void Solver::SolvePressure(FluidGrid& _grid, SolverParams const& _params)
{
    // Pas de remise à zéro : on repart de la pression du pas précédent (warm start)
    PressureIterations(m_dispatcher, _grid, _params);
}

void Solver::LinearSolve(FluidGrid& _grid, SolverParams const& _params, Boundary _b, std::vector<float>& _x,
                         std::vector<float> const& _x0, float _a, float _c)
{
    int const n = _grid.CellsPerSide();
    int const stride = _grid.Stride();
    float const invC = 1.0f / _c;

	// Relaxation de la cellule basée sur ses 4 voisines
    auto relax = [=](float const* _src, float const* _rhs, std::size_t _idx)
    {
        float const neighbourSum = _src[_idx - 1] + _src[_idx + 1] + _src[_idx - stride] + _src[_idx + stride];

        return (_rhs[_idx] + _a * neighbourSum) * invC;
    };

    for (int iteration = 0; iteration < _params.iterations; ++iteration)
    {
        float const* x0 = _x0.data();

        if (_params.linearSolver == LinearSolver::Jacobi)
        {
            float const* src = _x.data();
            float* dst = _grid.scratch.data();

            m_dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
                for (int j = _rowBegin; j < _rowEnd; ++j)
                {
                    for (std::size_t idx = _grid.Index(1, j), last = _grid.Index(n, j); idx <= last; ++idx)
                    {
                        dst[idx] = relax(src, x0, idx);
                    }
                }
            });

            std::swap(_x, _grid.scratch);
        }
        else
        {
            float* x = _x.data();
            std::uint8_t const* solid = _grid.SolidMask().data();

            // Une couleur ne lit que l'autre couleur
            for (int color = 0; color < 2; ++color)
            {
                m_dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
                    for (int j = _rowBegin; j < _rowEnd; ++j)
                    {
                        // Première colonne de la couleur sur cette ligne
                        int const firstColumn = 1 + ((j + color + 1) & 1);

                        for (int i = firstColumn; i <= n; i += 2)
                        {
                            std::size_t const idx = _grid.Index(i, j);

                            // En place : une valeur fausse ici serait lue par l'autre couleur
                            if (solid[idx] != 0)
                                continue;

                            x[idx] = relax(x, x0, idx);
                        }
                    }
                });
            }
        }

        SetBoundary(_grid, _b, _x);
    }
}

void Solver::ClearSources(FluidGrid& _grid)
{
    float* const fields[] = { _grid.u0.data(), _grid.v0.data(), _grid.dens0.data() };
    int const n = _grid.CellsPerSide();
    int const stride = _grid.Stride();

    m_dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
        for (float* x : fields)
            std::fill(x + _grid.Index(0, _rowBegin), x + _grid.Index(0, _rowEnd), 0.0f);
    });

    // Lignes fantômes du haut et du bas
    for (float* x : fields)
    {
        std::fill(x + _grid.Index(0, 0), x + _grid.Index(0, 0) + stride, 0.0f);
        std::fill(x + _grid.Index(0, n + 1), x + _grid.Index(0, n + 1) + stride, 0.0f);
    }
}

void Solver::SetObstacleBoundary(FluidGrid const& _grid, Boundary _b, std::vector<float>& _x)
{
    std::size_t const stride = static_cast<std::size_t>(_grid.Stride());
    float* x = _x.data();

    for (ObstacleCell const& cell : _grid.ObstacleCells())
    {
        std::size_t const idx = cell.idx;

        // Cellule enfouie : Jacobi / Advect y ont écrit n'importe quoi, et l'advection peut la lire en diagonale
        if (cell.fluidMask == 0)
        {
            x[idx] = 0.0f;
            continue;
        }

        bool const left  = (cell.fluidMask & FluidLeft) != 0;
        bool const right = (cell.fluidMask & FluidRight) != 0;
        bool const down  = (cell.fluidMask & FluidDown) != 0;
        bool const up    = (cell.fluidMask & FluidUp) != 0;

        float const sumH = (left ? x[idx - 1] : 0.0f) + (right ? x[idx + 1] : 0.0f);
        float const sumV = (down ? x[idx - stride] : 0.0f) + (up ? x[idx + stride] : 0.0f);

        float const countH = static_cast<float>(left) + static_cast<float>(right);
        float const countV = static_cast<float>(down) + static_cast<float>(up);

        switch (_b)
        {
        case Boundary::Scalar:
            // Neumann approché : moyenne des voisines fluides
            x[idx] = (sumH + sumV) / (countH + countV);
            break;

        case Boundary::VelocityX:
            // u est normale aux parois verticales (voisines gauche / droite) : inversée, sinon tangentielle : copiée
            x[idx] = countH > 0.0f ? -sumH / countH : sumV / countV;
            break;

        case Boundary::VelocityY:
            x[idx] = countV > 0.0f ? -sumV / countV : sumH / countH;
            break;
        }
    }
}

void Solver::SetOuterBoundary(FluidGrid const& _grid, Boundary _b, std::vector<float>& _x)
{
    ApplyOuterBoundary(_grid, _b, _x);
}

void Solver::SetBoundary(FluidGrid const& _grid, Boundary _b, std::vector<float>& _x)
{
    // Obstacles d'abord : ils ne lisent que du fluide, et les fantômes copient ensuite des valeurs à jour
    SetObstacleBoundary(_grid, _b, _x);
    SetOuterBoundary(_grid, _b, _x);
}
