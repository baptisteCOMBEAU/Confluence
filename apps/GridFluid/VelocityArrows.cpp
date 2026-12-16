#include "VelocityArrows.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

#include "core/Types.h"
#include "render/Draw.h"

void SubmitVelocityArrows(FluidGrid const& _grid, Viewport const& _view)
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
