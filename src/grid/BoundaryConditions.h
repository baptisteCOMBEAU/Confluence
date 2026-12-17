#ifndef BOUNDARY_CONDITIONS_H_INCLUDED
#define BOUNDARY_CONDITIONS_H_INCLUDED

#include <vector>

#include "grid/FluidGrid.h"

// Nature du champ, qui fixe ses conditions aux limites
enum class Boundary
{
    Scalar,    // centres de cellules : fantômes et solides copient leurs voisines (Neumann)
    Scalar2,   // comme Scalar, avec l'entrée du second colorant en boîte ouverte
    VelocityX, // faces verticales (grille MAC) : faces de paroi et touchant un solide nulles
    VelocityY, // faces horizontales (grille MAC) : faces de paroi et touchant un solide nulles
};

// Obstacles puis bords extérieurs. Séquentiel : à appeler entre deux passes parallèles
void SetBoundary(FluidGrid const& _grid, Boundary _b, std::vector<float>& _x);

// Pression : Neumann aux parois et à l'entrée (vitesse imposée), nulle derrière une sortie ouverte
void ApplyPressureOuterBoundary(FluidGrid const& _grid, std::vector<float>& _p);

inline bool HasObstacles(FluidGrid const& _grid)
{
    return !_grid.ObstacleCells().empty();
}

// Dernière colonne de faces u inconnues : la face de sortie en fait partie en boîte ouverte
inline int LastUnknownFaceColumn(FluidGrid const& _grid)
{
    return _grid.IsOpen() ? _grid.CellsPerSide() + 1 : _grid.CellsPerSide();
}

#endif // !BOUNDARY_CONDITIONS_H_INCLUDED
