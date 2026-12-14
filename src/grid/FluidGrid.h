#ifndef FLUID_GRID_H_INCLUDED
#define FLUID_GRID_H_INCLUDED

#include <cstddef>
#include <cstdint>
#include <vector>

#include "core/Types.h"

enum ObstacleNeighbour : std::uint8_t
{
    FluidLeft  = 1 << 0,
    FluidRight = 1 << 1,
    FluidDown  = 1 << 2,
    FluidUp    = 1 << 3,
};

struct ObstacleCell
{
    std::size_t  idx;
    std::uint8_t fluidMask;
};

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

    // Somme densité des cellules fluides
    double TotalDensity() const;

    void SetSolid(int _i, int _j, bool _solid);
    void AddSolidRect(int _i0, int _j0, int _i1, int _j1);
    void AddSolidCircle(vec2 _center, float _radius);
    void RemoveSolidCircle(vec2 _center, float _radius);
    void ClearObstacles();

    // Supprime les cellules solides d'une épaisseur (fluide des deux côtés), jusqu'à stabilité.
    // Renvoie le nombre de cellules retirées
    int RemoveThinObstacles();

    // Rééchantillonne (plus proche voisin) les obstacles de _source, quelle que soit sa résolution
    void CopyObstaclesFrom(FluidGrid const& _source);

    bool IsSolid(int _i, int _j) const { return m_solid[Index(_i, _j)] != 0; }
    bool IsSolid(std::size_t _idx) const { return m_solid[_idx] != 0; }
    std::vector<std::uint8_t> const& SolidMask() const { return m_solid; }

    void UpdateObstacles();
    std::vector<ObstacleCell> const& ObstacleCells() const { return m_obstacleCells; }

    // Cellules fluides ayant au moins une voisine solide, triées par ligne.
    // Celles de la ligne j sont dans [FluidBoundaryRowStart()[j], FluidBoundaryRowStart()[j + 1][
    std::vector<std::size_t> const& FluidBoundaryCells() const { return m_fluidBoundaryCells; }
    std::vector<std::size_t> const& FluidBoundaryRowStart() const { return m_fluidBoundaryRowStart; }

    // Distance de Tchebychev (en cellules) au solide le plus proche, plafonnée à 255. 255 partout sans obstacle
    std::vector<std::uint8_t> const& SolidDistance() const { return m_solidDistance; }
    int ThinObstacleCellCount() const { return m_thinObstacleCount; }

    // Current
    std::vector<float> u, v, dens;
    // Sources
    std::vector<float> u0, v0, dens0;
    // Destination 
    std::vector<float> scratch;
    // Pression (conservée d'un pas à l'autre : point de départ du solveur) et second membre de Poisson
    std::vector<float> p, div;

private:
    void UpdateSolidDistance();

    bool IsFluid(int _i, int _j) const { return IsInterior(_i, _j) && m_solid[Index(_i, _j)] == 0; }

    int m_cellsPerSide;

    std::vector<std::uint8_t> m_solid;
    std::vector<ObstacleCell> m_obstacleCells; 
    std::vector<std::size_t>  m_fluidBoundaryCells;
    std::vector<std::size_t>  m_fluidBoundaryRowStart;
    std::vector<std::uint8_t> m_solidDistance;
    int  m_thinObstacleCount = 0;
    bool m_obstaclesDirty = false;
};

#endif // !FLUID_GRID_H_INCLUDED
