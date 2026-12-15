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

// Boîte ouverte : entrée à vitesse imposée à gauche, sortie libre à droite (pression nulle).
// Les parois haute et basse restent fermées, en glissement libre
struct WindTunnel
{
    bool  enabled     = false;
    float inflowSpeed = 0.0f;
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

    // Ouvre ou ferme les bords gauche et droit ; les entrées de colorant sont à redéfinir ensuite
    void SetWindTunnel(WindTunnel const& _tunnel);
    void SetInflowSpeed(float _speed) { m_windTunnel.inflowSpeed = _speed; }
    WindTunnel const& GetWindTunnel() const { return m_windTunnel; }
    bool IsOpen() const { return m_windTunnel.enabled; }

    // Colorants entrant par le bord gauche sur les lignes [_j0, _j1]
    void SetInflowDensity(int _j0, int _j1, float _first, float _second);
    std::vector<float> const& InflowDens() const { return m_inflowDens; }
    std::vector<float> const& InflowDens2() const { return m_inflowDens2; }

    // Somme densité des cellules fluides, deux colorants confondus
    double TotalDensity() const;

    void SetSolid(int _i, int _j, bool _solid);
    void AddSolidRect(int _i0, int _j0, int _i1, int _j1);
    void AddSolidCircle(vec2 _center, float _radius);
    void RemoveSolidCircle(vec2 _center, float _radius);
    void ClearObstacles();

    int RemoveThinObstacles();

    void CopyObstaclesFrom(FluidGrid const& _source);

    bool IsSolid(int _i, int _j) const { return m_solid[Index(_i, _j)] != 0; }
    bool IsSolid(std::size_t _idx) const { return m_solid[_idx] != 0; }
    std::vector<std::uint8_t> const& SolidMask() const { return m_solid; }

    void UpdateObstacles();
    std::vector<ObstacleCell> const& ObstacleCells() const { return m_obstacleCells; }

    std::vector<std::size_t> const& FluidBoundaryCells() const { return m_fluidBoundaryCells; }
    std::vector<std::size_t> const& FluidBoundaryRowStart() const { return m_fluidBoundaryRowStart; }

    // Distance de Tchebychev (en cellules) au solide le plus proche
    std::vector<std::uint8_t> const& SolidDistance() const { return m_solidDistance; }
    int ThinObstacleCellCount() const { return m_thinObstacleCount; }

    // Vitesse au centre de la cellule = moyenne des deux faces opposées
    vec2 CellVelocity(std::size_t _idx) const
    {
        std::size_t const stride = static_cast<std::size_t>(Stride());
        return vec2(0.5f * (u[_idx] + u[_idx + 1]), 0.5f * (v[_idx] + v[_idx + stride]));
    }

    // Grille décalée (MAC) : u[Index(i, j)] = face gauche de (i, j), v[Index(i, j)] = face basse.
    // Les faces droite / haute de la dernière cellule tombent dans la colonne / ligne fantôme N + 1
    std::vector<float> u, v, dens;
    // Sources
    std::vector<float> u0, v0, dens0;
    // Second colorant, transporté seulement en boîte ouverte
    std::vector<float> dens2, dens20;
    // Destination 
    std::vector<float> scratch;
    // Pression et second membre de Poisson
    std::vector<float> p, div;

private:
    void UpdateSolidDistance();

    bool IsFluid(int _i, int _j) const { return IsInterior(_i, _j) && m_solid[Index(_i, _j)] == 0; }

    int m_cellsPerSide;

    WindTunnel         m_windTunnel;
    std::vector<float> m_inflowDens;  // par ligne, fantômes compris
    std::vector<float> m_inflowDens2;

    std::vector<std::uint8_t> m_solid;
    std::vector<ObstacleCell> m_obstacleCells; 
    std::vector<std::size_t>  m_fluidBoundaryCells;
    std::vector<std::size_t>  m_fluidBoundaryRowStart;
    std::vector<std::uint8_t> m_solidDistance;
    int  m_thinObstacleCount = 0;
    bool m_obstaclesDirty = false;
};

#endif // !FLUID_GRID_H_INCLUDED
