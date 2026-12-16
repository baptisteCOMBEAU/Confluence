#include "Viewport.h"

#include <algorithm>
#include <cmath>

#include <raylib.h>

ivec2 Viewport::ToCell(vec2 _screen, int _cellsPerSide) const
{
    // floor et non troncature : un clic juste à gauche / au-dessus de la grille ne tombe pas en cellule 1
    vec2 const local = (_screen - origin) / CellSize(_cellsPerSide);
    return ivec2(static_cast<int>(std::floor(local.x)) + 1, static_cast<int>(std::floor(local.y)) + 1);
}

vec2 Viewport::ToGrid(vec2 _screen, int _cellsPerSide) const
{
    vec2 const local = (_screen - origin) / CellSize(_cellsPerSide);
    return vec2(local.x + 0.5f, local.y + 0.5f);
}

vec2 Viewport::CellCenter(int _i, int _j, int _cellsPerSide) const
{
    return origin + (vec2(static_cast<float>(_i), static_cast<float>(_j)) - 0.5f) * CellSize(_cellsPerSide);
}

Viewport ComputeViewport()
{
    constexpr float kPanelWidth = 340.0f;
    constexpr float kMargin = 10.0f;

    float const width = static_cast<float>(GetScreenWidth()) - kPanelWidth - 2.0f * kMargin;
    float const height = static_cast<float>(GetScreenHeight()) - 2.0f * kMargin;
    float const size = std::max(1.0f, std::min(width, height));

    return Viewport{ vec2(kPanelWidth + kMargin + (width - size) * 0.5f, kMargin + (height - size) * 0.5f), size };
}
