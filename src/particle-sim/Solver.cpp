#include "Solver.h"

#include <algorithm>
#include <glm/gtx/norm.hpp>

void ParticleSim::Solver::Init(std::size_t _count)
{
    m_positions.clear();
    m_predictedPositions.clear();
    m_densities.clear();
    m_nearDensities.clear();
    m_spatialLookup.clear();
    m_startIndices.clear();
    m_velocities.clear();

    m_positions.reserve(_count);
    m_predictedPositions.reserve(_count);
    m_densities.reserve(_count);
    m_nearDensities.reserve(_count);
    m_spatialLookup.reserve(_count);
    m_startIndices.reserve(_count);
    m_velocities.reserve(_count);
}

void ParticleSim::Solver::AddParticles(std::vector<vec3> const& _particles)
{
    m_positions.reserve(m_positions.size() + _particles.size());
    m_predictedPositions.reserve(m_positions.size() + _particles.size());
    m_densities.reserve(m_positions.size() + _particles.size());
    m_velocities.reserve(m_positions.size() + _particles.size());

    vec2 vel = { 0.0f, 0.0f };
    
    for (vec3 const& p : _particles)
    {
        vec2 pos = { p.x, p.y };
        ClampToBounds(pos, vel);
        m_positions.push_back(pos);
        m_predictedPositions.push_back(pos);
        m_densities.push_back(0.0f);
        m_nearDensities.push_back(0.0f);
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
            _v.x = -_v.x * 0.8f; // arbitrary dampening factor may need changing // TODO
    }
    if (_p.y <= m_bounds.min.y || _p.y >= m_bounds.max.y)
    {
        _p.y = glm::clamp(_p.y, m_bounds.min.y, m_bounds.max.y);
        if (_p.y <= m_bounds.min.y && _v.y < 0.0f || _p.y >= m_bounds.max.y && _v.y > 0.0f)
            _v.y = -_v.y * 0.8f; // arbitrary dampening factor may need changing // TODO
    }
}

vec2 ParticleSim::Solver::ClampVelocity(vec2 _vel) const
{
    float l = glm::length(_vel);
    if (l < m_currentMaxVelocity)
        return _vel;
    
    float ratio = m_currentMaxVelocity / l;
    return _vel * ratio;
}

std::pair<float, float> ParticleSim::Solver::CalculateSharedPressureForce(uint32_t _iA, uint32_t _iB) const
{
    std::pair<float, float> d1 = CalculatePressure(m_densities[_iA], m_nearDensities[_iA]);
    std::pair<float, float> d2 = CalculatePressure(m_densities[_iB], m_nearDensities[_iB]);
    return { (d1.first + d2.first) * 0.5f, (d1.second + d2.second) * 0.5f };
}

float ParticleSim::Solver::DensityAt(vec2 _pos) const
{
    constexpr float mass = 1.0f;
    float density = 0.00f;

    ForEachInRadius(_pos, [&](uint32_t _index)
    {
        float const dst = glm::distance(vec2(m_positions[_index]), _pos);
        density += SmoothingKernel(m_smoothingRadius, dst, m_smoothingScale) * mass;
    });

    return density;
}

vec2 ParticleSim::Solver::PressureForceAt(int _index)
{
    constexpr float mass = 1.0f;
    vec2 pressureForce = { 0.0f, 0.0f };
    vec2 nearPressureForce = { 0.0f, 0.0f };

    vec2 pos = m_predictedPositions[_index];
    
    ForEachInRadius(pos, [&](uint32_t i)
    {
        if (i == static_cast<uint32_t>(_index))
            return;
        
        float const dst = glm::distance(vec2(m_predictedPositions[i]), pos);
        vec2 dir;
        if (dst < 1e-6f)
            dir = (i < static_cast<uint32_t>(_index)) ? vec2(1, 0) : vec2(-1, 0);
        else
            dir = (m_predictedPositions[i] - pos) / dst;
        
        float slope = SmoothingKernelDerivative(m_smoothingRadius, dst, m_smoothingDerivativeScale);
        float nearSlope = NearPressureDerivativeKernel(m_smoothingRadius, dst, m_nearPressureScale);
        std::pair<float, float> forces = CalculateSharedPressureForce(_index, i);
        
        pressureForce += forces.first * dir * slope * mass / m_densities[i];
        nearPressureForce += forces.second * dir * nearSlope * mass / m_nearDensities[i];
    });

    return pressureForce + nearPressureForce;
}

vec2 ParticleSim::Solver::ViscosityForceAt(int _index)
{
    vec2 viscosityForce = { 0.0f, 0.0f };
    vec2 pos = m_predictedPositions[_index];
    
    ForEachInRadius(pos, [&](uint32_t i)
    {
        vec2 oPos = m_predictedPositions[i];
        float dst = glm::distance(pos, oPos);
        float influence = ViscosityKernel(m_smoothingRadius, dst, m_smoothingScale);
        viscosityForce += (m_velocities[i] - m_velocities[_index]) * influence;
    });
    
    return viscosityForce * m_viscosity;
}

void ParticleSim::Solver::UpdateSpatialLookup()
{
    std::size_t const count = m_positions.size();
    uint32_t const lookupLength = static_cast<uint32_t>(count);
    
    m_spatialLookup.resize(count);
    m_startIndices.assign(count, UINT32_MAX);
    
    m_pool.ParallelFor(0, count, [&](std::size_t i)
    {
        ivec2 cell = PositionToCellCoordinates(vec2(m_predictedPositions[i]), m_smoothingRadius);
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

void ParticleSim::Solver::Update(float _dt)
{
    float const c        = std::sqrt(m_pressureMultiplier);   // speed of sound
    float const dtMax    = 0.4f * m_smoothingRadius / std::max(c, m_recordedMaxVelocity);

    int const substeps = std::clamp(int(std::ceil(_dt / dtMax)), 1, 32);
    m_lastSubstepCount = substeps;
    float const dt = _dt / substeps;
    m_currentMaxVelocity = 0.25f * m_smoothingRadius / dt;
    
    for (int s = 0; s < substeps; ++s)
        SimulationStep(dt);
}

void ParticleSim::Solver::SetSmoothingRadius(float _radius)
{
    m_smoothingRadius = glm::max(_radius, 0.01f);
    
    m_smoothingScale            =   6.0f / (glm::pi<float>() * glm::pow(_radius, 4.0f));
    m_smoothingDerivativeScale  = - 12.f / (glm::pi<float>() * glm::pow(_radius, 4.0f));
    m_viscosityScale            =   4.0f / (glm::pi<float>() * glm::pow(_radius, 8.0f));
    m_nearDensityScale          =   10.0f / (glm::pi<float>() * glm::pow(_radius, 5.0f)); 
    m_nearPressureScale         = - 30.f / (glm::pi<float>() * glm::pow(_radius, 5.0f));
}

vec2 ParticleSim::Solver::ExternalAcceleration(vec2 _pos, vec2 _vel) const
{
    vec2 const gravityAccel = vec2(0.0f, m_gravity);

    if (m_interaction.strength == 0.0f)
        return gravityAccel;

    vec2 const offset = m_interaction.pos - _pos;
    float const sqrDst = glm::dot(offset, offset);
    float const r = m_interaction.radius;
    if (sqrDst >= r * r)
        return gravityAccel;

    float const dst = std::sqrt(sqrDst);
    float const centreT = 1.0f - dst / r;
    vec2 const dirToCentre = dst > 1e-6f ? offset / dst : vec2(0.0f);

    // Gravity fades out near the cursor, so grabbed fluid can be lifted
    float const gravityWeight = 1.0f - centreT * glm::clamp(m_interaction.strength / 10.0f, 0.0f, 1.0f);

    vec2 accel = gravityAccel * gravityWeight + dirToCentre * centreT * m_interaction.strength * 500.0f;
    accel -= _vel * centreT; // damps velocity inside the radius
    return accel;
}

std::pair<float, float> ParticleSim::Solver::CalculatePressure(float _density, float _nearDensity) const
{
    float densityError = _density - m_targetDensity;
    float pressure = m_pressureMultiplier * densityError;
    float nearPressure = _nearDensity * m_nearPressureMultiplier;
    return { pressure, nearPressure };
}

void ParticleSim::Solver::SimulationStep(float _dt)
{
    float const mass = 1.0f;
    
    // Update positions and densities
    m_pool.ParallelFor(0, m_positions.size(), [&](std::size_t i)
    {
        m_velocities[i] += ExternalAcceleration(m_positions[i], m_velocities[i]) * _dt;
        m_velocities[i] = ClampVelocity(m_velocities[i]);
        
        m_predictedPositions[i] = m_positions[i] + m_velocities[i] * _dt;
    });
    
    UpdateSpatialLookup();
    
    // Update densities
    m_pool.ParallelFor(0, m_positions.size(), [&](std::size_t i)
    {
        float density = 0.0f;
        float nearDensity = 0.0f;
        ForEachInRadius(m_predictedPositions[i], [&](uint32_t c)
        {
            float dst = glm::distance(m_predictedPositions[c], m_predictedPositions[i]);
            float influence = SmoothingKernel(m_smoothingRadius, dst, m_smoothingScale);
            float nearInfluence = NearDensityKernel(m_smoothingRadius, dst, m_nearDensityScale);    
            density += influence * mass;
            nearDensity += nearInfluence * mass;
        });
        m_densities[i] = density; 
        m_nearDensities[i] = nearDensity;
    });
    
    // Update velocities relative to pressure forces
    m_pool.ParallelFor(0, m_positions.size(), [&](std::size_t i)
    {
        vec2 pressureForce = PressureForceAt(i);
        vec2 acceleration = pressureForce / m_densities[i];
        m_velocities[i] += acceleration * _dt ;
    });
    
    // Aplly viscosity
    m_pool.ParallelFor(0, m_positions.size(), [&](std::size_t i)
    {
        m_velocities[i] += ViscosityForceAt(i) * _dt;
        m_velocities[i] = ClampVelocity(m_velocities[i]);
    });
    
    // // Update Positions with their current velocities and resolve bound collisions
    m_pool.ParallelFor(0, m_positions.size(), [&](std::size_t i)
    {
        // m_velocities[i] *= 0.99999f;
        m_positions[i] += m_velocities[i] * _dt;
        ClampToBounds(m_positions[i], m_velocities[i]);
    });
    
    // record max velocity
    m_recordedMaxVelocity = 0.0f;
    for (int i = 0; i < m_velocities.size(); ++i)
    {
        float max2 = m_recordedMaxVelocity * m_recordedMaxVelocity;
        if (max2 > glm::length2(m_velocities[i]))
            continue;
        
        m_recordedMaxVelocity = glm::length(m_velocities[i]);
    }
}
