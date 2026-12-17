#include "grid/FluidGrid.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

FluidGrid::FluidGrid(int _cellsPerSide) : m_cellsPerSide(_cellsPerSide)
{
    if (_cellsPerSide < 1)
        throw std::invalid_argument("FluidGrid: cells per side must be >= 1");

    std::size_t const count = CellCount();

    for (std::vector<float>* field : { &u, &v, &dens, &dens2, &u0, &v0, &dens0, &dens20, &scratch, &p, &div })
        field->assign(count, 0.0f);

    m_inflowDens.assign(static_cast<std::size_t>(Stride()), 0.0f);
    m_inflowDens2.assign(static_cast<std::size_t>(Stride()), 0.0f);

    m_solid.assign(count, 0);
    m_fluidBoundaryRowStart.assign(static_cast<std::size_t>(_cellsPerSide) + 2, 0);
    m_solidDistance.assign(count, 255);
}

void FluidGrid::Clear()
{
    for (std::vector<float>* field : { &u, &v, &dens, &dens2, &u0, &v0, &dens0, &dens20, &scratch, &p, &div })
        std::fill(field->begin(), field->end(), 0.0f);
}

void FluidGrid::AddDensitySource(int _i, int _j, float _amount)
{
    if (IsInterior(_i, _j) == false || IsSolid(_i, _j))
        return;

    dens0[Index(_i, _j)] += _amount;
}

void FluidGrid::AddVelocitySource(int _i, int _j, vec2 _velocity)
{
    if (IsInterior(_i, _j) == false || IsSolid(_i, _j))
        return;

    // Ajoutée aux deux faces opposées : la vitesse au centre augmente de _velocity
    std::size_t const idx = Index(_i, _j);
    std::size_t const stride = static_cast<std::size_t>(Stride());
    u0[idx] += _velocity.x;
    u0[idx + 1] += _velocity.x;
    v0[idx] += _velocity.y;
    v0[idx + stride] += _velocity.y;
}

void FluidGrid::SetWindTunnel(WindTunnel const& _tunnel)
{
    m_windTunnel = _tunnel;

    // Un second colorant figé resterait visible une fois la boîte refermée
    for (std::vector<float>* field : { &dens2, &dens20, &m_inflowDens, &m_inflowDens2 })
        std::fill(field->begin(), field->end(), 0.0f);
}

void FluidGrid::SetInflowDensity(int _j0, int _j1, float _first, float _second)
{
    int const jMin = std::max(1, std::min(_j0, _j1));
    int const jMax = std::min(m_cellsPerSide, std::max(_j0, _j1));

    for (int j = jMin; j <= jMax; ++j)
    {
        m_inflowDens[static_cast<std::size_t>(j)] = _first;
        m_inflowDens2[static_cast<std::size_t>(j)] = _second;
    }
}

double FluidGrid::TotalDensity() const
{
    double total = 0.0;
    for (int j = 1; j <= m_cellsPerSide; ++j)
    {
        for (int i = 1; i <= m_cellsPerSide; ++i)
        {
            std::size_t const idx = Index(i, j);

            if (m_solid[idx] == 0)
                total += dens[idx] + dens2[idx];
        }
    }

    return total;
}

void FluidGrid::SetSolid(int _i, int _j, bool _solid)
{
    if (IsInterior(_i, _j) == false)
        return;

    std::uint8_t const value = _solid ? 1 : 0;
    std::uint8_t& cell = m_solid[Index(_i, _j)];

    if (cell == value)
        return;

    cell = value;
    m_obstaclesDirty = true;
}

void FluidGrid::AddSolidRect(int _i0, int _j0, int _i1, int _j1)
{
    int const iMin = std::max(1, std::min(_i0, _i1));
    int const iMax = std::min(m_cellsPerSide, std::max(_i0, _i1));

    int const jMin = std::max(1, std::min(_j0, _j1));
    int const jMax = std::min(m_cellsPerSide, std::max(_j0, _j1));

    for (int j = jMin; j <= jMax; ++j)
    {
        for (int i = iMin; i <= iMax; ++i)
        {
            SetSolid(i, j, true);
        }
    }
}

void FluidGrid::AddSolidCircle(vec2 _center, float _radius)
{
    if (!(_radius > 0.0f))
        return;

    int const iMin = std::max(1, static_cast<int>(std::floor(_center.x - _radius)));
    int const iMax = std::min(m_cellsPerSide, static_cast<int>(std::ceil(_center.x + _radius)));

    int const jMin = std::max(1, static_cast<int>(std::floor(_center.y - _radius)));
    int const jMax = std::min(m_cellsPerSide, static_cast<int>(std::ceil(_center.y + _radius)));

    if (iMin > iMax || jMin > jMax)
        return;

    float const radiusSq = _radius * _radius;

    int const width = iMax - iMin + 3;
    int const height = jMax - jMin + 3;
    std::vector<std::uint8_t> disk(static_cast<std::size_t>(width) * static_cast<std::size_t>(height), 0);

    auto localIndex = [&](int _i, int _j)
        {
            std::size_t const x = static_cast<std::size_t>(_i - iMin + 1);
            std::size_t const y = static_cast<std::size_t>(_j - jMin + 1);
            return x + static_cast<std::size_t>(width) * y;
        };

    for (int j = jMin; j <= jMax; ++j)
    {
        for (int i = iMin; i <= iMax; ++i)
        {
            float const dx = static_cast<float>(i) - _center.x;
            float const dy = static_cast<float>(j) - _center.y;

            disk[localIndex(i, j)] = dx * dx + dy * dy <= radiusSq ? 1 : 0;
        }
    }

    for (bool changed = true; changed;)
    {
        changed = false;

        for (int j = jMin; j <= jMax; ++j)
        {
            for (int i = iMin; i <= iMax; ++i)
            {
                if (disk[localIndex(i, j)] == 0)
                    continue;

                bool const hasHorizontal = disk[localIndex(i - 1, j)] || disk[localIndex(i + 1, j)];
                bool const hasVertical = disk[localIndex(i, j - 1)] ||  disk[localIndex(i, j + 1)];

                if (hasHorizontal == false || hasVertical == false)
                {
                    disk[localIndex(i, j)] = 0;
                    changed = true;
                }
            }
        }
    }

    for (int j = jMin; j <= jMax; ++j)
    {
        for (int i = iMin; i <= iMax; ++i)
        {
            if (disk[localIndex(i, j)] != 0)
                SetSolid(i, j, true);
        }
    }
}

void FluidGrid::RemoveSolidCircle(vec2 _center, float _radius)
{
    if (!(_radius > 0.0f))
        return;

    int const iMin = std::max(1, static_cast<int>(std::floor(_center.x - _radius)));
    int const iMax = std::min(m_cellsPerSide, static_cast<int>(std::ceil(_center.x + _radius)));

    int const jMin = std::max(1, static_cast<int>(std::floor(_center.y - _radius)));
    int const jMax = std::min(m_cellsPerSide, static_cast<int>(std::ceil(_center.y + _radius)));

    float const radiusSq = _radius * _radius;

    for (int j = jMin; j <= jMax; ++j)
    {
        for (int i = iMin; i <= iMax; ++i)
        {
            float const dx = static_cast<float>(i) - _center.x;
            float const dy = static_cast<float>(j) - _center.y;

            if (dx * dx + dy * dy <= radiusSq)
                SetSolid(i, j, false);
        }
    }
}

int FluidGrid::RemoveThinObstacles()
{
    int removed = 0;

    // Retirer une cellule peut en amincir une voisine
    for (bool changed = true; changed;)
    {
        changed = false;

        for (int j = 1; j <= m_cellsPerSide; ++j)
        {
            for (int i = 1; i <= m_cellsPerSide; ++i)
            {
                if (IsSolid(i, j) == false)
                    continue;

                bool const thinX = IsFluid(i - 1, j) && IsFluid(i + 1, j);
                bool const thinY = IsFluid(i, j - 1) && IsFluid(i, j + 1);

                if (thinX || thinY)
                {
                    SetSolid(i, j, false);
                    ++removed;
                    changed = true;
                }
            }
        }
    }

    return removed;
}

void FluidGrid::CopyObstaclesFrom(FluidGrid const& _source)
{
    ClearObstacles();

    long long const srcN = _source.CellsPerSide();
    long long const dstN = m_cellsPerSide;

    for (int j = 1; j <= m_cellsPerSide; ++j)
    {
        int const sj = 1 + static_cast<int>((j - 1) * srcN / dstN);

        for (int i = 1; i <= m_cellsPerSide; ++i)
        {
            int const si = 1 + static_cast<int>((i - 1) * srcN / dstN);

            if (_source.IsSolid(si, sj))
                SetSolid(i, j, true);
        }
    }

    // Un sous-échantillonnage peut produire des parois d'une cellule
    RemoveThinObstacles();
}

void FluidGrid::UpdateSolidDistance()
{
    std::fill(m_solidDistance.begin(), m_solidDistance.end(), static_cast<std::uint8_t>(255));

    for (int j = 1; j <= m_cellsPerSide; ++j)
        for (int i = 1; i <= m_cellsPerSide; ++i)
            if (IsSolid(i, j))
                m_solidDistance[Index(i, j)] = 0;

    // Les fantômes restent à 255
    auto relax = [this](std::uint8_t& _d, int _i, int _j) {
        std::uint8_t const nb = m_solidDistance[Index(_i, _j)];
        if (nb < 255 && nb + 1 < _d)
            _d = static_cast<std::uint8_t>(nb + 1);
    };

    for (int j = 1; j <= m_cellsPerSide; ++j)
    {
        for (int i = 1; i <= m_cellsPerSide; ++i)
        {
            std::uint8_t& d = m_solidDistance[Index(i, j)];
            relax(d, i - 1, j);
            relax(d, i - 1, j - 1);
            relax(d, i, j - 1);
            relax(d, i + 1, j - 1);
        }
    }
    for (int j = m_cellsPerSide; j >= 1; --j)
    {
        for (int i = m_cellsPerSide; i >= 1; --i)
        {
            std::uint8_t& d = m_solidDistance[Index(i, j)];
            relax(d, i + 1, j);
            relax(d, i + 1, j + 1);
            relax(d, i, j + 1);
            relax(d, i - 1, j + 1);
        }
    }
}

void FluidGrid::ClearObstacles()
{
    std::fill(m_solid.begin(), m_solid.end(), static_cast<std::uint8_t>(0));
    m_obstaclesDirty = true;
}

void FluidGrid::UpdateObstacles()
{
    if (m_obstaclesDirty == false)
        return;

    m_obstacleCells.clear();
    m_thinObstacleCount = 0;

    for (int j = 1; j <= m_cellsPerSide; ++j)
    {
        for (int i = 1; i <= m_cellsPerSide; ++i)
        {
            std::size_t const idx = Index(i, j);

            if (m_solid[idx] == 0)
                continue;

            for (std::vector<float>* field : { &u, &v, &dens, &dens2, &u0, &v0, &dens0, &dens20, &scratch, &p, &div })
                (*field)[idx] = 0.0f;

            // Faces droite et haute (la gauche et la basse sont à idx) : fermées elles aussi
            std::size_t const stride = static_cast<std::size_t>(Stride());
            for (std::vector<float>* field : { &u, &u0 })
                (*field)[idx + 1] = 0.0f;
            for (std::vector<float>* field : { &v, &v0 })
                (*field)[idx + stride] = 0.0f;

            std::uint8_t mask = 0;
            if (IsFluid(i - 1, j)) mask |= FluidLeft;
            if (IsFluid(i + 1, j)) mask |= FluidRight;
            if (IsFluid(i, j - 1)) mask |= FluidDown;
            if (IsFluid(i, j + 1)) mask |= FluidUp;

            bool const thinX = (mask & FluidLeft) && (mask & FluidRight);
            bool const thinY = (mask & FluidDown) && (mask & FluidUp);

            if (thinX || thinY)
                ++m_thinObstacleCount;

            m_obstacleCells.push_back({ idx, mask });
        }
    }

    // Cellules fluides au contact d'un obstacle, ligne par ligne
    m_fluidBoundaryCells.clear();
    m_fluidBoundaryRowStart.assign(static_cast<std::size_t>(m_cellsPerSide) + 2, 0);

    for (int j = 1; j <= m_cellsPerSide; ++j)
    {
        m_fluidBoundaryRowStart[static_cast<std::size_t>(j)] = m_fluidBoundaryCells.size();

        for (int i = 1; i <= m_cellsPerSide; ++i)
        {
            if (IsSolid(i, j))
                continue;

            // Les fantômes ne sont jamais solides donc pas besoin de les testés
            if (IsSolid(i - 1, j) || IsSolid(i + 1, j) || IsSolid(i, j - 1) || IsSolid(i, j + 1))
                m_fluidBoundaryCells.push_back(Index(i, j));
        }
    }
    m_fluidBoundaryRowStart[static_cast<std::size_t>(m_cellsPerSide) + 1] = m_fluidBoundaryCells.size();

    UpdateSolidDistance();

    m_obstaclesDirty = false;
}
