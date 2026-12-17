#include "grid/Solver.h"

#include <algorithm>
#include <cstddef>
#include <utility>
#include <vector>

#include "grid/BandDispatcher.h"

Solver::Solver(BandDispatcher& _dispatcher) : m_dispatcher(_dispatcher)
{
}

void Solver::Step(FluidGrid& _grid, SolverParams const& _params, float _dt)
{
    _grid.UpdateObstacles();

    VelocityStep(_grid, _params, _dt);
    DensityStep(_grid, _params, Boundary::Scalar, _grid.dens, _grid.dens0, _dt);

    if (_grid.IsOpen())
        DensityStep(_grid, _params, Boundary::Scalar2, _grid.dens2, _grid.dens20, _dt);

    // Reset pour prochain Step
    ClearSources(_grid);
}

void Solver::Project(FluidGrid& _grid, SolverParams const& _params)
{
    _grid.UpdateObstacles();

    // L'appelant a pu modifier des faces fermées
    SetBoundary(_grid, Boundary::VelocityX, _grid.u);
    SetBoundary(_grid, Boundary::VelocityY, _grid.v);

    ProjectVelocity(_grid, _params);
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
        // Sans viscosité seuls les bords sont à remettre à jour
        SetBoundary(_grid, Boundary::VelocityX, _grid.u);
        SetBoundary(_grid, Boundary::VelocityY, _grid.v);
    }

    // Projection
    ProjectVelocity(_grid, _params);

    // Advection
    std::swap(_grid.u0, _grid.u);
    std::swap(_grid.v0, _grid.v);
    AdvectVelocity(_grid, _params, _dt);

    // Projection
    ProjectVelocity(_grid, _params);
}

void Solver::DensityStep(FluidGrid& _grid, SolverParams const& _params, Boundary _b, std::vector<float>& _dens,
                         std::vector<float>& _dens0, float _dt)
{
    AddSource(_grid, _dens, _dens0, _dt);

    if (_params.diffusion > 0.0f)
    {
        std::swap(_dens0, _dens);
        Diffuse(_grid, _params, _b, _dens, _dens0, _params.diffusion, _dt);
    }
    else
    {
        SetBoundary(_grid, _b, _dens);
    }

    std::swap(_dens0, _dens);
    Advect(_grid, _b, _dens, _dens0, _grid.u, _grid.v, _dt);

    if (_params.macCormack)
        CorrectAdvectedScalar(_grid, _b, _dens, _dens0, _dt);
}

void Solver::AddVelocitySources(FluidGrid& _grid, float _dt)
{
    float* u = _grid.u.data();
    float* v = _grid.v.data();
    float const* su = _grid.u0.data();
    float const* sv = _grid.v0.data();
    int const n = _grid.CellsPerSide();

    // Les faces de paroi (colonne / ligne N + 1) restent nulles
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

void Solver::ClearSources(FluidGrid& _grid)
{
    float* const fields[] = { _grid.u0.data(), _grid.v0.data(), _grid.dens0.data(), _grid.dens20.data() };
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
