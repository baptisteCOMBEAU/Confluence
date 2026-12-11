#include "grid/Solver.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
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

    // Somme des différences centrées (u[i+1] − u[i−1]) + (v[j+1] − v[j−1])
    // Divergence = sum × 0.5 / h.
    float CentralDifferenceSum(FluidGrid const& _grid, float const* _u, float const* _v, int _i, int _j)
    {
        float const dudx = _u[_grid.Index(_i + 1, _j)] - _u[_grid.Index(_i - 1, _j)];
        float const dvdy = _v[_grid.Index(_i, _j + 1)] - _v[_grid.Index(_i, _j - 1)];

        return dudx + dvdy;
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
    Fill(_grid, _grid.u0, 0.0f);
    Fill(_grid, _grid.v0, 0.0f);
    Fill(_grid, _grid.dens0, 0.0f);
}

void Solver::Project(FluidGrid& _grid, SolverParams const& _params)
{
    _grid.UpdateObstacles();

    Project(_grid, _params, _grid.u, _grid.v, _grid.u0, _grid.v0);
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
    AddSource(_grid, _grid.u, _grid.u0, _dt);
    AddSource(_grid, _grid.v, _grid.v0, _dt);

    // Diffusion 
    std::swap(_grid.u0, _grid.u);
    Diffuse(_grid, _params, Boundary::VelocityX, _grid.u, _grid.u0, _params.viscosity, _dt);

    std::swap(_grid.v0, _grid.v);
    Diffuse(_grid, _params, Boundary::VelocityY, _grid.v, _grid.v0, _params.viscosity, _dt);

    // Projection
    Project(_grid, _params, _grid.u, _grid.v, _grid.u0, _grid.v0);

    // Advection 
    std::swap(_grid.u0, _grid.u);
    std::swap(_grid.v0, _grid.v);
    Advect(_grid, Boundary::VelocityX, _grid.u, _grid.u0, _grid.u0, _grid.v0, _dt);
    Advect(_grid, Boundary::VelocityY, _grid.v, _grid.v0, _grid.u0, _grid.v0, _dt);

    // Projection
    Project(_grid, _params, _grid.u, _grid.v, _grid.u0, _grid.v0);
}

void Solver::DensityStep(FluidGrid& _grid, SolverParams const& _params, float _dt)
{
    AddSource(_grid, _grid.dens, _grid.dens0, _dt);

    std::swap(_grid.dens0, _grid.dens);
    Diffuse(_grid, _params, Boundary::Scalar, _grid.dens, _grid.dens0, _params.diffusion, _dt);

    std::swap(_grid.dens0, _grid.dens);
    Advect(_grid, Boundary::Scalar, _grid.dens, _grid.dens0, _grid.u, _grid.v, _dt);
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

    m_dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
        for (int j = _rowBegin; j < _rowEnd; ++j)
        {
            for (int i = 1; i <= n; ++i)
            {
                std::size_t const idx = _grid.Index(i, j);

                // Remonte la caractéristique puis interpole bilinéairement dans d0
                float const x = ClampSample(static_cast<float>(i) - dt0 * u[idx], maxPos);
                float const y = ClampSample(static_cast<float>(j) - dt0 * v[idx], maxPos);

                int const i0 = static_cast<int>(x);
                int const j0 = static_cast<int>(y);

                float const s1 = x - static_cast<float>(i0);
                float const t1 = y - static_cast<float>(j0);

                float const s0 = 1.0f - s1;
                float const t0 = 1.0f - t1;

                // Interpolation verticale dans chacune des deux colonnes, puis horizontale entre elles
                float const leftColumn  = t0 * d0[_grid.Index(i0, j0)]     + t1 * d0[_grid.Index(i0, j0 + 1)];
                float const rightColumn = t0 * d0[_grid.Index(i0 + 1, j0)] + t1 * d0[_grid.Index(i0 + 1, j0 + 1)];

                d[idx] = s0 * leftColumn + s1 * rightColumn;
            }
        }
    });

    SetBoundary(_grid, _b, _d);
}

void Solver::Project(FluidGrid& _grid, SolverParams const& _params, std::vector<float>& _u, std::vector<float>& _v,
                     std::vector<float>& _p, std::vector<float>& _div)
{
    int const n = _grid.CellsPerSide();
    float const h = 1.0f / static_cast<float>(n);

    // Divergence et pression initiale nulle
    {
        float const* u = _u.data();
        float const* v = _v.data();
        float* div = _div.data();
        float* p = _p.data();

        // 2e membre pour Poisson = −h² * divergence = −0.5 * h * somme des différences centrées
        float const rhsScale = -0.5f * h;

        m_dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
            for (int j = _rowBegin; j < _rowEnd; ++j)
            {
                for (int i = 1; i <= n; ++i)
                {
                    std::size_t const idx = _grid.Index(i, j);
                    div[idx] = rhsScale * CentralDifferenceSum(_grid, u, v, i, j);
                    p[idx] = 0.0f;
                }
            }
        });
        SetBoundary(_grid, Boundary::Scalar, _div);
        SetBoundary(_grid, Boundary::Scalar, _p);
    }

    // Poisson
    LinearSolve(_grid, _params, Boundary::Scalar, _p, _div, 1.0f, 4.0f);

    // Soustraction du gradient de pression
    {
        float* u = _u.data();
        float* v = _v.data();
        float const* p = _p.data();

        // Gradient centré = (p[+1] − p[−1]) / (2h)
        float const gradientScale = 0.5f / h;

        m_dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
            for (int j = _rowBegin; j < _rowEnd; ++j)
            {
                for (int i = 1; i <= n; ++i)
                {
                    std::size_t const idx = _grid.Index(i, j);

                    float const dpdx = p[_grid.Index(i + 1, j)] - p[_grid.Index(i - 1, j)];
                    float const dpdy = p[_grid.Index(i, j + 1)] - p[_grid.Index(i, j - 1)];

                    u[idx] -= gradientScale * dpdx;
                    v[idx] -= gradientScale * dpdy;
                }
            }
        });
        SetBoundary(_grid, Boundary::VelocityX, _u);
        SetBoundary(_grid, Boundary::VelocityY, _v);
    }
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

void Solver::Fill(FluidGrid const& _grid, std::vector<float>& _x, float _value)
{
    float* x = _x.data();
    int const n = _grid.CellsPerSide();
    int const stride = _grid.Stride();

    m_dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
        std::fill(x + _grid.Index(0, _rowBegin), x + _grid.Index(0, _rowEnd), _value);
    });

    // Lignes fantômes du haut et du bas
    float* const topGhostRow = x + _grid.Index(0, 0);
    float* const bottomGhostRow = x + _grid.Index(0, n + 1);

    std::fill(topGhostRow, topGhostRow + stride, _value);
    std::fill(bottomGhostRow, bottomGhostRow + stride, _value);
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

void Solver::SetBoundary(FluidGrid const& _grid, Boundary _b, std::vector<float>& _x)
{
    // Obstacles d'abord : ils ne lisent que du fluide, et les fantômes copient ensuite des valeurs à jour
    SetObstacleBoundary(_grid, _b, _x);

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
    _x[_grid.Index(0, 0)] = 0.5f * (_x[_grid.Index(1, 0)] + _x[_grid.Index(0, 1)]); // Top lefy
	_x[_grid.Index(0, n + 1)] = 0.5f * (_x[_grid.Index(1, n + 1)] + _x[_grid.Index(0, n)]); // Bottom left
	_x[_grid.Index(n + 1, 0)] = 0.5f * (_x[_grid.Index(n, 0)] + _x[_grid.Index(n + 1, 1)]); // Top right
	_x[_grid.Index(n + 1, n + 1)] = 0.5f * (_x[_grid.Index(n, n + 1)] + _x[_grid.Index(n + 1, n)]); // Bottom right
}
