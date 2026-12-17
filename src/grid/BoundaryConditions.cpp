#include "grid/BoundaryConditions.h"

#include <cstddef>

namespace
{
    void ApplyScalarOuterBoundary(FluidGrid const& _grid, std::vector<float>& _x)
    {
        int const n = _grid.CellsPerSide();

        for (int k = 1; k <= n; ++k)
        {
            _x[_grid.Index(0, k)] = _x[_grid.Index(1, k)];
            _x[_grid.Index(n + 1, k)] = _x[_grid.Index(n, k)];
            _x[_grid.Index(k, 0)] = _x[_grid.Index(k, 1)];
            _x[_grid.Index(k, n + 1)] = _x[_grid.Index(k, n)];
        }

        // Coins = moyenne des deux fantômes adjacents
        _x[_grid.Index(0, 0)] = 0.5f * (_x[_grid.Index(1, 0)] + _x[_grid.Index(0, 1)]);
        _x[_grid.Index(0, n + 1)] = 0.5f * (_x[_grid.Index(1, n + 1)] + _x[_grid.Index(0, n)]);
        _x[_grid.Index(n + 1, 0)] = 0.5f * (_x[_grid.Index(n, 0)] + _x[_grid.Index(n + 1, 1)]);
        _x[_grid.Index(n + 1, n + 1)] = 0.5f * (_x[_grid.Index(n, n + 1)] + _x[_grid.Index(n + 1, n)]);
    }

    // Colorant entrant par le bord gauche d'une boîte ouverte (la sortie reste en Neumann)
    void ApplyInflowDensity(FluidGrid const& _grid, std::vector<float> const& _inflow, std::vector<float>& _x)
    {
        if (!_grid.IsOpen())
            return;

        for (int j = 1; j <= _grid.CellsPerSide(); ++j)
            _x[_grid.Index(0, j)] = _inflow[static_cast<std::size_t>(j)];
    }

    // u : faces des parois gauche / droite nulles, rangées fantômes haut / bas copiées (glissement libre)
    void ApplyVelocityXOuterBoundary(FluidGrid const& _grid, std::vector<float>& _u)
    {
        int const n = _grid.CellsPerSide();
        bool const open = _grid.IsOpen();

        for (int j = 0; j <= n + 1; ++j)
        {
            // Entrée à vitesse imposée, sauf face bouchée par un obstacle
            float const inflow = open && !_grid.IsSolid(1, j) ? _grid.GetWindTunnel().inflowSpeed : 0.0f;
            _u[_grid.Index(0, j)] = inflow;
            _u[_grid.Index(1, j)] = inflow;

            // Sortie ouverte : valeur calculée par l'advection et la projection
            if (!open)
                _u[_grid.Index(n + 1, j)] = 0.0f;
        }

        for (int i = 0; i <= n + 1; ++i)
        {
            _u[_grid.Index(i, 0)] = _u[_grid.Index(i, 1)];
            _u[_grid.Index(i, n + 1)] = _u[_grid.Index(i, n)];
        }
    }

    // v : faces des parois basse / haute nulles, colonnes fantômes gauche / droite copiées (glissement libre)
    void ApplyVelocityYOuterBoundary(FluidGrid const& _grid, std::vector<float>& _v)
    {
        int const n = _grid.CellsPerSide();

        for (int i = 0; i <= n + 1; ++i)
        {
            _v[_grid.Index(i, 0)] = 0.0f;
            _v[_grid.Index(i, 1)] = 0.0f;
            _v[_grid.Index(i, n + 1)] = 0.0f;
        }

        for (int j = 0; j <= n + 1; ++j)
        {
            // Le fluide entrant n'a pas de vitesse transverse
            _v[_grid.Index(0, j)] = _grid.IsOpen() ? 0.0f : _v[_grid.Index(1, j)];
            _v[_grid.Index(n + 1, j)] = _v[_grid.Index(n, j)];
        }
    }

    // Scalaire : réécrit les cellules solides à partir de leurs voisines fluides ; vitesse : ferme leurs faces
    void SetObstacleBoundary(FluidGrid const& _grid, Boundary _b, std::vector<float>& _x)
    {
        std::size_t const stride = static_cast<std::size_t>(_grid.Stride());
        float* x = _x.data();

        switch (_b)
        {
        case Boundary::VelocityX:
            // Obstacle immobile : ses faces gauche et droite sont fermées
            for (ObstacleCell const& cell : _grid.ObstacleCells())
            {
                x[cell.idx] = 0.0f;
                x[cell.idx + 1] = 0.0f;
            }
            return;

        case Boundary::VelocityY:
            for (ObstacleCell const& cell : _grid.ObstacleCells())
            {
                x[cell.idx] = 0.0f;
                x[cell.idx + stride] = 0.0f;
            }
            return;

        case Boundary::Scalar:
        case Boundary::Scalar2:
            break;
        }

        for (ObstacleCell const& cell : _grid.ObstacleCells())
        {
            std::size_t const idx = cell.idx;

            // Cellule enfouie : Jacobi / Advect y ont écrit n'importe quoi, et l'advection peut la lire en diagonale
            if (cell.fluidMask == 0)
            {
                x[idx] = 0.0f;
                continue;
            }

            bool const left = (cell.fluidMask & FluidLeft) != 0;
            bool const right = (cell.fluidMask & FluidRight) != 0;
            bool const down = (cell.fluidMask & FluidDown) != 0;
            bool const up = (cell.fluidMask & FluidUp) != 0;

            float const sum = (left ? x[idx - 1] : 0.0f) + (right ? x[idx + 1] : 0.0f) + (down ? x[idx - stride] : 0.0f)
                            + (up ? x[idx + stride] : 0.0f);
            float const count = static_cast<float>(left) + static_cast<float>(right) + static_cast<float>(down) + static_cast<float>(up);

            // Neumann : moyenne des voisines fluides
            x[idx] = sum / count;
        }
    }

    // Bords extérieurs seulement (fantômes et coins)
    void SetOuterBoundary(FluidGrid const& _grid, Boundary _b, std::vector<float>& _x)
    {
        switch (_b)
        {
        case Boundary::VelocityX: ApplyVelocityXOuterBoundary(_grid, _x); return;
        case Boundary::VelocityY: ApplyVelocityYOuterBoundary(_grid, _x); return;
        case Boundary::Scalar:
            ApplyScalarOuterBoundary(_grid, _x);
            ApplyInflowDensity(_grid, _grid.InflowDens(), _x);
            return;
        case Boundary::Scalar2:
            ApplyScalarOuterBoundary(_grid, _x);
            ApplyInflowDensity(_grid, _grid.InflowDens2(), _x);
            return;
        }
    }
}

void ApplyPressureOuterBoundary(FluidGrid const& _grid, std::vector<float>& _p)
{
    ApplyScalarOuterBoundary(_grid, _p);

    if (!_grid.IsOpen())
        return;

    int const n = _grid.CellsPerSide();
    for (int j = 0; j <= n + 1; ++j)
        _p[_grid.Index(n + 1, j)] = 0.0f;
}

void SetBoundary(FluidGrid const& _grid, Boundary _b, std::vector<float>& _x)
{
    SetObstacleBoundary(_grid, _b, _x);
    SetOuterBoundary(_grid, _b, _x);
}
