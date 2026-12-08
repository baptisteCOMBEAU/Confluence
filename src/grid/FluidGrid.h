#ifndef FLUID_GRID_H_INCLUDED
#define FLUID_GRID_H_INCLUDED

#include <cstddef>
#include <vector>

#include "core/Types.h"

struct FluidGrid
{
    explicit FluidGrid(int _cellsPerSide);

    int CellsPerSide() const { return m_cellsPerSide; }
    int Stride() const { return m_cellsPerSide + 2; }

    std::size_t CellCount() const 
    { 
        return static_cast<std::size_t>(Stride()) * static_cast<std::size_t>(Stride());
    }

    std::size_t Index(int _i, int _j) const
    {
        return static_cast<std::size_t>(_i) + static_cast<std::size_t>(Stride()) * static_cast<std::size_t>(_j);
    }

    bool IsInterior(int _i, int _j) const 
    { 
        return _i >= 1 && _i <= m_cellsPerSide && _j >= 1 && _j <= m_cellsPerSide;
    }

    void Clear();

    // Accumulation jusqu'au prochain step
    void AddDensitySource(int _i, int _j, float _amount);
    void AddVelocitySource(int _i, int _j, vec2 _velocity);

    // Somme densité des cellules
    double TotalDensity() const;

    // État courant.
    std::vector<float> u, v, dens;
    // Sources
    std::vector<float> u0, v0, dens0;
    // Destination 
    std::vector<float> scratch;

private:
    int m_cellsPerSide;
};

#endif // !FLUID_GRID_H_INCLUDED
