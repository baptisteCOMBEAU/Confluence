#ifndef DENSITY_TEXTURE_H_INCLUDED
#define DENSITY_TEXTURE_H_INCLUDED

#include <vector>

#include <raylib.h>

#include "AppConfig.h"
#include "Viewport.h"
#include "grid/FluidGrid.h"

// Copie des deux colorants avant le dernier pas, pour l'interpolation de l'affichage
struct PreviousDensity
{
    std::vector<float> first, second;

    void Save(FluidGrid const& _grid)
    {
        first = _grid.dens;
        if (_grid.IsOpen())
            second = _grid.dens2;
    }
};

// Image de la grille : une cellule = un pixel, agrandi à l'affichage
class DensityTexture
{
public:
    explicit DensityTexture(int _cellsPerSide) { Resize(_cellsPerSide); }
    ~DensityTexture() { UnloadTexture(m_texture); }

    DensityTexture(DensityTexture const&) = delete;
    DensityTexture& operator=(DensityTexture const&) = delete;

    void Resize(int _cellsPerSide);

    // Affiche previous + alpha × (dens − previous) : alpha = fraction de pas écoulée depuis le dernier pas
    void Upload(FluidGrid const& _grid, PreviousDensity const& _previous, float _alpha, Config const& _config);

    void Draw(Viewport const& _view) const;

private:
    int                m_cellsPerSide = 0;
    std::vector<Color> m_pixels;
    Texture2D          m_texture = {};
};

#endif // !DENSITY_TEXTURE_H_INCLUDED
