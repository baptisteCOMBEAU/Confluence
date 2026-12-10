#include "Solver.h"

#include <algorithm>

#include "helpers.hpp"

void ParticleSim::Solver::Init(std::size_t _count)
{
    m_positions.clear();
    m_densities.clear();
    m_spatialLookup.clear();
    m_startIndices.clear();
    m_velocities.clear();

    m_positions.reserve(_count);
    m_densities.reserve(_count);
    m_spatialLookup.reserve(_count);
    m_startIndices.reserve(_count);
    m_velocities.reserve(_count);
}

void ParticleSim::Solver::AddParticles(std::vector<vec3> const& _particles)
{
    m_positions.reserve(m_positions.size() + _particles.size());
    m_densities.reserve(m_positions.size() + _particles.size());
    m_velocities.reserve(m_positions.size() + _particles.size());

    vec2 vel = { 0.0f, 0.0f };
    
    for (vec3 const& p : _particles)
    {
        vec2 pos = { p.x, p.y };
        ClampToBounds(pos, vel);
        m_positions.push_back(pos);
        m_densities.push_back(0.0f);
        m_velocities.push_back(vec2(0.0f, 0.0f));
    }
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
        ClampToBounds(m_positions[i], m_velocities[i]);
    });
}

void ParticleSim::Solver::ClampToBounds(vec2& _p, vec2& _v) const
{
    if (_p.x <= m_bounds.min.x || _p.x >= m_bounds.max.x)
    {
        _p.x = glm::clamp(_p.x, m_bounds.min.x, m_bounds.max.x);
        if (_p.x <= m_bounds.min.x && _v.x < 0.0f || _p.x >= m_bounds.max.x && _v.x > 0.0f)
            _v.x = -_v.x * 0.5f; // arbitrary dampening factor may need changing // TODO
    }
    if (_p.y <= m_bounds.min.y || _p.y >= m_bounds.max.y)
    {
        _p.y = glm::clamp(_p.y, m_bounds.min.y, m_bounds.max.y);
        if (_p.y <= m_bounds.min.y && _v.y < 0.0f || _p.y >= m_bounds.max.y && _v.y > 0.0f)
            _v.y = -_v.y * 0.5f; // arbitrary dampening factor may need changing // TODO
    }
}

float ParticleSim::Solver::DensityAt(vec2 _pos) const
{
    constexpr float mass = 1.0f;
    float density = 0.00f;

    ForEachInRadius(_pos, [&](uint32_t _index)
    {
        float const dst = glm::distance(vec2(m_positions[_index]), _pos);
        density += SmoothingInfluence(m_smoothingRadius, dst) * mass;
    });

    return density;
}

vec2 ParticleSim::Solver::PressureForceAt(int _index) const
{
    constexpr float mass = 1.0f;
    vec2 pressureForce = { 0.0f, 0.0f };

    vec2 pos = m_positions[_index];
    float sDensity = m_densities[_index];
    
    ForEachInRadius(pos, [&](uint32_t i)
    {
        float const dst = glm::distance(vec2(m_positions[i]), pos);
        if (dst == 0.0f) // a particle does not count itself
            return; // TODO add random dir instead of skipping, skip only by index not distance
        
        vec2 dir = glm::normalize(m_positions[i] - pos);
        float slope = SmoothingInfluenceDerivative(m_smoothingRadius, dst);
        float density = m_densities[i];
        pressureForce += CalculateSharedPressureForce(density, sDensity, m_targetDensity, m_pressureMultiplier) * dir * slope * mass / density;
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
        // m_velocities[i] += vec2(0.0f, 1.0f) * gravity * _dt;
        float density = 0.0f;
        
        ForEachInRadius(m_positions[i], [&](uint32_t c)
        {
            float dst = glm::distance(m_positions[c], m_positions[i]);
            float influence = SmoothingInfluence(m_smoothingRadius, dst);
            density += influence * mass;
        });
        m_densities[i] = density;
    });
    
    // Update velocities relative to pressure forces // TODO
    m_pool.ParallelFor(0, m_positions.size(), [&](std::size_t i)
    {
        vec2 pressureForce = PressureForceAt(i);
        vec2 acceleration = pressureForce / ((m_densities[i] == 0.0f) ? 1.0f : m_densities[i]);
        m_velocities[i] += acceleration * _dt ;
    });
    
    // // Update Positions with their current velocities and resolve bound collisions
    m_pool.ParallelFor(0, m_positions.size(), [&](std::size_t i)
    {
        m_velocities[i] *= 0.99f;
        m_positions[i] += m_velocities[i] * _dt;
        ClampToBounds(m_positions[i], m_velocities[i]);
    });
}
