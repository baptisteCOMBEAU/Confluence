#include "Solver.h"

#include <algorithm>

#include "helpers.hpp"

void ParticleSim::Solver::Init(std::size_t _count)
{
    m_positions.clear();
    m_spatialLookup.clear();
    m_startIndices.clear();

    m_positions.reserve(_count);
    m_spatialLookup.reserve(_count);
    m_startIndices.reserve(_count);
}

void ParticleSim::Solver::AddParticles(std::vector<vec3> const& _particles)
{
    m_positions.reserve(m_positions.size() + _particles.size());

    for (vec3 const& p : _particles)
        m_positions.push_back(ClampToBounds(p));
}

void ParticleSim::Solver::SetBounds(Bounds const& _bounds)
{
    m_bounds.min = glm::min(_bounds.min, _bounds.max);
    m_bounds.max = glm::max(_bounds.min, _bounds.max);

    ResolveBoundsCollisions();
}

void ParticleSim::Solver::ResolveBoundsCollisions()
{
    m_pool.ParallelFor(0, m_positions.size(), [&](std::size_t i)
    {
        m_positions[i] = ClampToBounds(m_positions[i]);
    });
}

vec2 ParticleSim::Solver::ClampToBounds(vec2 _p) const
{
    _p.x = glm::clamp(_p.x, m_bounds.min.x, m_bounds.max.x);
    _p.y = glm::clamp(_p.y, m_bounds.min.y, m_bounds.max.y);
    return _p;
}

float ParticleSim::Solver::DensityAt(vec2 _pos) const
{
    constexpr float mass = 1.0f;
    float density = 0.0f;

    ForEachInRadius(_pos, [&](uint32_t _index)
    {
        float const dst = glm::distance(vec2(m_positions[_index]), _pos);
        if (dst == 0.0f) // a particle does not count itself
            return;
        density += SmoothingInfluence(m_smoothingRadius, dst) * mass;
    });

    return density;
}

vec2 ParticleSim::Solver::PressureForceAt(vec2 _pos) const
{
    constexpr float mass = 1.0f;
    vec2 pressureForce = { 0.0f, 0.0f };

    ForEachInRadius(_pos, [&](uint32_t _index)
    {
        float const dst = glm::distance(vec2(m_positions[_index]), _pos);
        if (dst == 0.0f) // a particle does not count itself
            return;
        
        vec2 dir = glm::normalize(m_positions[_index] - _pos);
        float slope = SmoothingInfluenceDerivative(m_smoothingRadius, dst);
        float density = m_densities[_index];
        pressureForce += -CalculatePressureForce(density, m_targetDensity, m_pressureMultiplier) * dir * slope * mass / density;
    });

    return pressureForce;
}

void ParticleSim::Solver::UpdateSpatialLookup()
{
    std::size_t const count = m_positions.size();
    uint32_t const lookupLength = static_cast<uint32_t>(count);
    
    m_spatialLookup.resize(count);
    m_startIndices.assign(count, UINT32_MAX);
    
    m_pool.ParallelFor(0, count, [&](std::size_t i)
    {
        ivec2 cell = PositionToCellCoordinates(vec2(m_positions[i]), m_smoothingRadius);
        uint32_t cellKey = GetKeyFromHash(HashCell(cell), lookupLength);
        m_spatialLookup[i] = std::make_pair(cellKey, static_cast<uint32_t>(i));
    });
    
    std::sort(m_spatialLookup.begin(), m_spatialLookup.end(),
        [](std::pair<uint32_t, uint32_t> const& _a, std::pair<uint32_t, uint32_t> const& _b)
        {
            return _a.first < _b.first;
        });
    
    m_pool.ParallelFor(0, count, [&](std::size_t i)
    {
        uint32_t key = m_spatialLookup[i].first;
        uint32_t prev = i == 0 ? UINT32_MAX : m_spatialLookup[i - 1].first;
        if (key != prev)
            m_startIndices[key] = static_cast<uint32_t>(i);
    });
}

void ParticleSim::Solver::SimulationStep(float _dt)
{
    float const gravity = 10.0f;
    float const mass = 1.0f;
    
    // Update positions and densities
    m_pool.ParallelFor(0, m_positions.size(), [&](std::size_t i)
    {
        m_positions[i] += vec2(0.0f, -1.0f) * 10.0f * _dt;
        std::atomic<float> density = 0.0f;
        
        ForEachCandidate(m_positions[i], [&](uint32_t c)
        {
            float dst = glm::distance(m_positions[c], m_positions[i]);
            if (dst > m_smoothingRadius || dst == 0.0f)
                return;
            
            float influence = SmoothingInfluence(m_smoothingRadius, dst);
            density.fetch_add(influence * mass);
        });
        m_densities[i] = density.load();
    });
    
    // Update velocities relative to pressure forces // TODO
    m_pool.ParallelFor(0, m_positions.size(), [&](std::size_t i)
    {
        m_velocities[i] = vec3(0.0f, 0.0f, 0.0f);
    });
    
    // Update Positions with their current velocities and resolve bound collisions
    m_pool.ParallelFor(0, m_positions.size(), [&](std::size_t i)
    {
        m_positions[i] += m_velocities[i] * _dt;
        m_positions[i] = ClampToBounds(m_positions[i]); // TODO Revert velocities instead of clamping
    });
}
