#include "Scenes.h"

#include <algorithm>
#include <cmath>

#include "core/Types.h"

namespace
{
    constexpr float kSmokeWidth = 0.07f;  // largeur de chaque arrivée, de part et d'autre de l'axe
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
