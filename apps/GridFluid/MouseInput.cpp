#include "MouseInput.h"

#include <algorithm>
#include <cmath>

#include <imgui.h>
#include <raylib.h>

#include "core/Types.h"

void ApplyFluidInput(FluidGrid& _grid, Config const& _config, Viewport const& _view)
{
    if (ImGui::GetIO().WantCaptureMouse)
        return;

    bool const addDensity = IsMouseButtonDown(MOUSE_BUTTON_LEFT);
    bool const addForce = addDensity || IsMouseButtonDown(MOUSE_BUTTON_RIGHT);
    if (!addForce)
        return;

    int const   n = _grid.CellsPerSide();
    Vector2 const m = GetMousePosition();
    Vector2 const d = GetMouseDelta();
    ivec2 const cell = _view.ToCell(vec2(m.x, m.y), n);

    // Force exprimée en pixels de déplacement, comme dans la démo de Stam.
    vec2 const force = _config.force * vec2(d.x, d.y);
    int const  r = _config.brushRadius;

    for (int dj = -r; dj <= r; ++dj)
    {
        for (int di = -r; di <= r; ++di)
        {
            if (di * di + dj * dj > r * r)
                continue;

            _grid.AddVelocitySource(cell.x + di, cell.y + dj, force);
            if (addDensity)
                _grid.AddDensitySource(cell.x + di, cell.y + dj, _config.source);
        }
    }
}

void ApplyObstacleInput(FluidGrid& _grid, Config const& _config, Viewport const& _view)
{
    if (ImGui::GetIO().WantCaptureMouse)
        return;

    bool const paint = IsMouseButtonDown(MOUSE_BUTTON_LEFT);
    bool const erase = !paint && IsMouseButtonDown(MOUSE_BUTTON_RIGHT);
    if (!paint && !erase)
        return;

    int const     n = _grid.CellsPerSide();
    Vector2 const m = GetMousePosition();
    Vector2 const d = GetMouseDelta();

    // Au premier appui, pas de segment depuis l'ancienne position
    bool const justPressed = IsMouseButtonPressed(paint ? MOUSE_BUTTON_LEFT : MOUSE_BUTTON_RIGHT);
    vec2 const to = _view.ToGrid(vec2(m.x, m.y), n);
    vec2 const from = justPressed ? to : _view.ToGrid(vec2(m.x - d.x, m.y - d.y), n);

    // Rayon 1.5 minimum : en dessous, AddSolidCircle érode tout (cellules sans voisine)
    float const baseRadius = static_cast<float>(_config.brushRadius) + 0.5f;
    float const radius = paint ? std::max(1.5f, baseRadius) : baseRadius;

    // Un échantillon toutes les demi-cellules pour ne pas laisser de trous
    float const dx = to.x - from.x;
    float const dy = to.y - from.y;
    int const   samples = 1 + static_cast<int>(std::sqrt(dx * dx + dy * dy) * 2.0f);

    for (int s = 0; s <= samples; ++s)
    {
        float const t = static_cast<float>(s) / static_cast<float>(samples);
        vec2 const  p = vec2(from.x + t * dx, from.y + t * dy);

        if (paint)
            _grid.AddSolidCircle(p, radius);
        else
            _grid.RemoveSolidCircle(p, radius);
    }

    // La gomme peut laisser des parois d'une cellule, qui fuient avec ces conditions aux limites
    if (erase)
        _grid.RemoveThinObstacles();
}
