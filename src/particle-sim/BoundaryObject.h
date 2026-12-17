#ifndef CONFLUENCE_PARTICLE_BOUNDARY_OBJECT_H
#define CONFLUENCE_PARTICLE_BOUNDARY_OBJECT_H

#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include <glm/glm.hpp>

#include "core/Types.h"

namespace ParticleSim
{
    enum class BoundaryShape : uint8_t { Box, Circle };

    // A solid object represented to the fluid by boundary particles
    class BoundaryObject
    {
    public:
        static constexpr float kInfiniteMass = std::numeric_limits<float>::infinity();

        // _spacing should be close to the fluid's rest spacing: 1 / sqrt(targetDensity)
        static BoundaryObject CreateAABB(uint32_t _id, vec2 _center, vec2 _halfExtents, float _spacing, int _layers = 2, float _mass = kInfiniteMass);
        static BoundaryObject CreateOBB(uint32_t _id, vec2 _center, vec2 _halfExtents, float _angle, float _spacing, int _layers = 2, float _mass = kInfiniteMass);
        static BoundaryObject CreateCircle(uint32_t _id, vec2 _center, float _radius, float _spacing, int _layers = 2, float _mass = kInfiniteMass);

        // Psi_b = rho0 / sum_k W(|x_b - x_k|) over this object's own particles. Call once after creation,
        // and again if the smoothing radius or target density changes. _kernel(dst) must be the fluid's density kernel.
        template <typename Kernel>
        void ComputeVolumes(float _smoothingRadius, float _targetDensity, Kernel&& _kernel);
        
        void SetTransform(vec2 _position, float _angle);

        // Rigid body step for movable objects; does nothing for static ones
        void ClearForces();
        void AccumulateParticleForces();   // sums m_particleForces into force and torque
        void Integrate(float _dt, vec2 _gravity);

        // Safety net for tunnelling particles: < 0 inside, outward normal in _normal
        float SignedDistance(vec2 _point, vec2& _normal) const;

        void SetMass(float _mass);
        void SetDensity(float _density) { SetMass(_density * m_area); }

        uint32_t Id() const                        { return m_id; }
        BoundaryShape Shape() const                { return m_shape; }
        bool IsStatic() const                      { return m_invMass == 0.0f; }
        float Mass() const                         { return m_mass; }
        float InvMass() const                      { return m_invMass; }
        float Area() const                         { return m_area; }
        vec2 Position() const                      { return m_position; }
        float Angle() const                        { return m_angle; }
        vec2 Velocity() const                      { return m_velocity; }
        float AngularVelocity() const              { return m_angularVelocity; }
        vec2 Force() const                         { return m_force; }
        float Torque() const                       { return m_torque; }

        // Velocity of the body at a world point: use it for boundary viscosity
        vec2 VelocityAt(vec2 _worldPoint) const;

        std::size_t ParticleCount() const                  { return m_localPositions.size(); }
        std::vector<vec2> const& Positions() const         { return m_worldPositions; }
        std::vector<float> const& Volumes() const          { return m_volumes; }
        std::vector<vec2>& ParticleForces()                { return m_particleForces; }

    private:
        BoundaryObject(uint32_t _id, BoundaryShape _shape, vec2 _center, float _angle, float _mass);

        void AddRing(std::vector<vec2> const& _corners, float _spacing);
        void Finalize();

        uint32_t      m_id = 0;
        BoundaryShape m_shape = BoundaryShape::Box;
        vec2          m_halfExtents = vec2(0.0f);
        float         m_radius = 0.0f;

        // Rigid body state
        vec2  m_position = vec2(0.0f);
        float m_angle = 0.0f;
        vec2  m_velocity = vec2(0.0f);
        float m_angularVelocity = 0.0f;
        float m_mass = kInfiniteMass;
        float m_invMass = 0.0f;
        float m_inertia = kInfiniteMass;
        float m_invInertia = 0.0f;
        float m_area = 0.0f;
        vec2  m_force = vec2(0.0f);
        float m_torque = 0.0f;

        // Boundary particles
        std::vector<vec2>  m_localPositions;
        std::vector<vec2>  m_worldPositions;
        std::vector<float> m_volumes;
        std::vector<vec2>  m_particleForces;
    };

    template <typename Kernel>
    void BoundaryObject::ComputeVolumes(float _smoothingRadius, float _targetDensity, Kernel&& _kernel)
    {
        float const radiusSq = _smoothingRadius * _smoothingRadius;
        std::size_t const count = m_localPositions.size();

        for (std::size_t b = 0; b < count; ++b)
        {
            float sum = 0.0f;
            for (std::size_t k = 0; k < count; ++k)
            {
                vec2 const d = m_localPositions[k] - m_localPositions[b];
                float const dstSq = glm::dot(d, d);
                if (dstSq < radiusSq)
                    sum += _kernel(std::sqrt(dstSq));
            }
            m_volumes[b] = sum > 0.0f ? _targetDensity / sum : 0.0f;
        }
    }
}

#endif
