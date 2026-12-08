#include "grid/FluidGrid.h"

#include <algorithm>
#include <stdexcept>

FluidGrid::FluidGrid(int _cellsPerSide) : m_cellsPerSide(_cellsPerSide)
{
    if (_cellsPerSide < 1)
        throw std::invalid_argument("FluidGrid: cells per side must be >= 1");

    std::size_t const count = CellCount();

    for (std::vector<float>* field : { &u, &v, &dens, &u0, &v0, &dens0, &scratch })
        field->assign(count, 0.0f);
}

void FluidGrid::Clear()
{
    for (std::vector<float>* field : { &u, &v, &dens, &u0, &v0, &dens0, &scratch })
        std::fill(field->begin(), field->end(), 0.0f);
}

void FluidGrid::AddDensitySource(int _i, int _j, float _amount)
{
    if (IsInterior(_i, _j) == false)
        return;

    dens0[Index(_i, _j)] += _amount;
}

void FluidGrid::AddVelocitySource(int _i, int _j, vec2 _velocity)
{
    if (IsInterior(_i, _j) == false)
        return;

    std::size_t const idx = Index(_i, _j);
    u0[idx] += _velocity.x;
    v0[idx] += _velocity.y;
}

double FluidGrid::TotalDensity() const
{
    double total = 0.0;
    for (int j = 1; j <= m_cellsPerSide; ++j)
    {
        for (int i = 1; i <= m_cellsPerSide; ++i)
        {
            total += dens[Index(i, j)];
        }
    }
        
    return total;
}
