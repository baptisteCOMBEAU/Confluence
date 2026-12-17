#ifndef CONFLUENCE_PARTICLE_SOLVER_H
#define CONFLUENCE_PARTICLE_SOLVER_H
#include <algorithm>
#include <cstdint>
#include <random>
#include <utility>
#include <vector>

#include "core/ThreadPool.hpp"
#include "core/Types.h"
#include "helpers.hpp"

namespace ParticleSim
{
    struct Interaction
    {
        float strength = 0.0f;
        float radius = 1.0f;
        vec2 pos = vec2(0.0f, 0.0f);
    };
    
    struct Bounds
    {
        vec2 min = { -50.0f, -50.0f };
        vec2 max = {  50.0f,  50.0f };

        vec2 Size() const   { return max - min; }
        vec2 Center() const { return (min + max) * 0.5f; }
    };

    class Solver
    {
    public:
        void Init(std::size_t _count);
        void AddParticles(std::vector<vec3> const& _particles);

        void SetBounds(Bounds const& _bounds);
        Bounds const& GetBounds() const { return m_bounds; }
        
        void ResolveBoundsCollisions();

        void UpdateSpatialLookup();
        void Update(float _dt);
        
        // Call UpdateSpatialLookup after to maintain integrity
        void SetSmoothingRadius(float _radius);
        float GetSmoothingRadius() const { return m_smoothingRadius; }
        void SetTargetDensity(float _density) { m_targetDensity = _density; }
        float GetTargetDensity() const { return m_targetDensity; }
        void SetPressureMultiplier(float _p) { m_pressureMultiplier = _p; }
        float GetPressureMultiplier() const { return m_pressureMultiplier; }
        void SetNearPressureMultiplier(float _p) { m_nearPressureMultiplier = _p; }
        float GetNearPressureMultiplier() const { return m_nearPressureMultiplier; }
        void SetGravity(float _gravity) { m_gravity = _gravity; }
        float GetGravity() const { return m_gravity; }
        void SetInteraction(Interaction const& _interaction) { m_interaction = _interaction; }
        void SetViscosity(float _viscosity) { m_viscosity = _viscosity; }
        
        uint32_t CellKey(ivec2 _cell) const { return GetKeyFromHash(HashCell(_cell), static_cast<uint32_t>(m_spatialLookup.size())); }

        template <typename Func>
        void ForEachCandidate(vec2 _pos, Func&& _func) const;
        
        template <typename Func>
        void ForEachInRadius(vec2 _pos, Func&& _func) const;
        
        float DensityAt(vec2 _pos) const;
        vec2 PressureForceAt(int _index);
        vec2 ViscosityForceAt(int _index);
        vec2 ExternalAcceleration(vec2 _pos, vec2 _vel) const;

        std::vector<vec2> const& Positions() const { return m_positions; }
        std::vector<float> const& Densities() const { return m_densities; }
        std::vector<vec2> const& Velocities() const { return m_velocities; }
        std::size_t ParticleCount() const { return m_positions.size(); }

        // 0 = hardware concurrency. Do not call during Update()
        void SetThreadCount(std::size_t _count) { m_pool.SetThreadLimit(_count); }
        std::size_t ThreadCount() const { return m_pool.ThreadCount(); }

        // Substeps the last Update() split its dt into (adaptive, see Update)
        int LastSubstepCount() const { return m_lastSubstepCount; }

    private:
        void ClampToBounds(vec2& _p, vec2& _v) const;
        vec2 ClampVelocity(vec2 _vel) const;
        std::pair<float, float> CalculateSharedPressureForce(uint32_t _iA, uint32_t _iB) const;
        std::pair<float, float> CalculatePressure(float _density, float _nearDensity) const;
        
        void SimulationStep(float _dt);

        std::vector<vec2> m_positions;
        std::vector<vec2> m_predictedPositions;
        std::vector<float> m_densities;
        std::vector<float> m_nearDensities;
        std::vector<vec2> m_velocities;
        
        
        
        float m_targetDensity = 1.0f;
        
        float m_pressureMultiplier = 1.0f;
        float m_nearPressureMultiplier = 1.0f;
        
        float m_smoothingScale = 1.0f;
        float m_smoothingDerivativeScale = 1.0f;
        float m_viscosityScale = 1.0f;
        float m_nearDensityScale = 1.0f;
        float m_nearPressureScale = 1.0f;
        
        float m_gravity = 0.0f;
        float m_currentMaxVelocity = 1.0f;
        float m_viscosity = 0.25f;
        Interaction m_interaction;
        
        float m_recordedMaxVelocity = 1.0f;
        int m_lastSubstepCount = 0;

        Bounds m_bounds;

        std::vector<std::pair<uint32_t, uint32_t>> m_spatialLookup; // cellKey -> index
        std::vector<uint32_t> m_startIndices;
        
        float m_smoothingRadius = 5.0f;
        float m_pixelsPerUnit = 15.0f;
        
        ThreadPool m_pool;
    };

    template <typename Func>
    void Solver::ForEachCandidate(vec2 _pos, Func&& _func) const
    {
        if (m_spatialLookup.empty())
            return;

        ivec2 const center = PositionToCellCoordinates(_pos, m_smoothingRadius);

        uint32_t visitedKeys[9];
        int visitedCount = 0;

        for (int dy = -1; dy <= 1; ++dy)
        {
            for (int dx = -1; dx <= 1; ++dx)
            {
                uint32_t const key = CellKey(center + ivec2(dx, dy));

                // Two neighbouring cells can hash to the same key: walk each bucket once, or particles get counted twice
                if (std::find(visitedKeys, visitedKeys + visitedCount, key) != visitedKeys + visitedCount)
                    continue;
                visitedKeys[visitedCount++] = key;

                uint32_t const start = m_startIndices[key];
                if (start == UINT32_MAX)
                    continue;

                for (std::size_t i = start; i < m_spatialLookup.size() && m_spatialLookup[i].first == key; ++i)
                    _func(m_spatialLookup[i].second);
            }
        }
    }

    template <typename Func>
    void Solver::ForEachInRadius(vec2 _pos, Func&& _func) const
    {
        float const radiusSq = m_smoothingRadius * m_smoothingRadius;

        ForEachCandidate(_pos, [&](uint32_t _index)
        {
            vec2 const d = vec2(m_predictedPositions[_index]) - _pos;
            if (glm::dot(d, d) <= radiusSq)
                _func(_index);
        });
    }
}

#endif

