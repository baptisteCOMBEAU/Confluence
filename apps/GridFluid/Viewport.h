#ifndef VIEWPORT_H_INCLUDED
#define VIEWPORT_H_INCLUDED

#include "core/Types.h"

// Carré de la fenêtre où la grille est affichée
struct Viewport
{
    vec2  origin;
    float size;

    float CellSize(int _cellsPerSide) const { return size / static_cast<float>(_cellsPerSide); }

    // Position écran → cellule (i, j) dans [1, N]
    ivec2 ToCell(vec2 _screen, int _cellsPerSide) const;

    // Position écran → coordonnées continues de grille (le centre de la cellule i vaut i)
    vec2 ToGrid(vec2 _screen, int _cellsPerSide) const;

    vec2 CellCenter(int _i, int _j, int _cellsPerSide) const;
};

// Centré dans la zone à droite du panneau ImGui
Viewport ComputeViewport();

#endif // !VIEWPORT_H_INCLUDED
