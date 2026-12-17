#include "BoundaryObject.h"

#include <algorithm>
#include <cmath>

#include <glm/gtc/constants.hpp>

namespace ParticleSim
{
    namespace
    {
        vec2 Rotate(vec2 _v, float _angle)
        {
            float const c = std::cos(_angle);
            float const s = std::sin(_angle);
            return { c * _v.x - s * _v.y, s * _v.x + c * _v.y };
        }

        float Cross(vec2 _a, vec2 _b) { return _a.x * _b.y - _a.y * _b.x; }
    }

    BoundaryObject::BoundaryObject(uint32_t _id, BoundaryShape _shape, vec2 _center, float _angle, float _mass)
        : m_id(_id), m_shape(_shape), m_position(_center), m_angle(_angle), m_mass(_mass)
    {
    }

    BoundaryObject BoundaryObject::CreateAABB(uint32_t _id, vec2 _center, vec2 _halfExtents, float _spacing, int _layers, float _mass)
    {
        return CreateOBB(_id, _center, _halfExtents, 0.0f, _spacing, _layers, _mass);
    }

    BoundaryObject BoundaryObject::CreateOBB(uint32_t _id, vec2 _center, vec2 _halfExtents, float _angle, float _spacing, int _layers, float _mass)
    {
        BoundaryObject obj(_id, BoundaryShape::Box, _center, _angle, _mass);
        obj.m_halfExtents = glm::abs(_halfExtents);
        obj.m_area = 4.0f * obj.m_halfExtents.x * obj.m_halfExtents.y;
        
        for (int l = 0; l < std::max(_layers, 1); ++l)
        {
            vec2 const h = obj.m_halfExtents - vec2(static_cast<float>(l) * _spacing);
            if (h.x <= 0.0f || h.y <= 0.0f)
                break;
            obj.AddRing({ { -h.x, -h.y }, { h.x, -h.y }, { h.x, h.y }, { -h.x, h.y } }, _spacing);
        }

        obj.Finalize();
        return obj;
    }

    BoundaryObject BoundaryObject::CreateCircle(uint32_t _id, vec2 _center, float _radius, float _spacing, int _layers, float _mass)
    {
        BoundaryObject obj(_id, BoundaryShape::Circle, _center, 0.0f, _mass);
        obj.m_radius = std::abs(_radius);
        obj.m_area = glm::pi<float>() * obj.m_radius * obj.m_radius;

        for (int l = 0; l < std::max(_layers, 1); ++l)
        {
            float const r = obj.m_radius - static_cast<float>(l) * _spacing;
            if (r <= 0.0f)
                break;

            int const n = std::max(3, static_cast<int>(std::round(glm::two_pi<float>() * r / _spacing)));
            float const offset = (l % 2) * glm::pi<float>() / n; // offset layers so particles don't line up
            for (int i = 0; i < n; ++i)
            {
                float const a = offset + glm::two_pi<float>() * static_cast<float>(i) / static_cast<float>(n);
                obj.m_localPositions.push_back(vec2(std::cos(a), std::sin(a)) * r);
            }
        }

        obj.Finalize();
        return obj;
    }

    void BoundaryObject::AddRing(std::vector<vec2> const& _corners, float _spacing)
    {
        // Each edge emits its start corner and interior points
        for (std::size_t e = 0; e < _corners.size(); ++e)
        {
            vec2 const a = _corners[e];
            vec2 const b = _corners[(e + 1) % _corners.size()];
            int const n = std::max(1, static_cast<int>(std::round(glm::length(b - a) / _spacing)));
            for (int i = 0; i < n; ++i)
                m_localPositions.push_back(glm::mix(a, b, static_cast<float>(i) / static_cast<float>(n)));
        }
    }

    void BoundaryObject::Finalize()
    {
        m_worldPositions.resize(m_localPositions.size());
        m_volumes.assign(m_localPositions.size(), 0.0f);
        m_particleForces.assign(m_localPositions.size(), vec2(0.0f));
        SetMass(m_mass);
        SetTransform(m_position, m_angle);
    }

    void BoundaryObject::SetMass(float _mass)
    {
        m_mass = _mass;
        bool const isStatic = !std::isfinite(_mass) || _mass <= 0.0f;
        m_invMass = isStatic ? 0.0f : 1.0f / _mass;

        if (isStatic)
        {
            m_inertia = kInfiniteMass;
            m_invInertia = 0.0f;
            m_velocity = vec2(0.0f);
            m_angularVelocity = 0.0f;
            return;
        }

        // Solid box / disc moments of inertia around the centre
        m_inertia = m_shape == BoundaryShape::Box
            ? _mass * 4.0f * (m_halfExtents.x * m_halfExtents.x + m_halfExtents.y * m_halfExtents.y) / 12.0f
            : 0.5f * _mass * m_radius * m_radius;
        m_invInertia = 1.0f / m_inertia;
    }

    void BoundaryObject::SetTransform(vec2 _position, float _angle)
    {
        m_position = _position;
        m_angle = _angle;
        for (std::size_t i = 0; i < m_localPositions.size(); ++i)
            m_worldPositions[i] = m_position + Rotate(m_localPositions[i], m_angle);
    }

    void BoundaryObject::ClearForces()
    {
        m_force = vec2(0.0f);
        m_torque = 0.0f;
        std::fill(m_particleForces.begin(), m_particleForces.end(), vec2(0.0f));
    }

    void BoundaryObject::AccumulateParticleForces()
    {
        for (std::size_t i = 0; i < m_particleForces.size(); ++i)
        {
            m_force += m_particleForces[i];
            m_torque += Cross(m_worldPositions[i] - m_position, m_particleForces[i]);
        }
    }

    void BoundaryObject::Integrate(float _dt, vec2 _gravity)
    {
        if (IsStatic())
            return;
        
        m_velocity += (_gravity + m_force * m_invMass) * _dt;
        m_angularVelocity += m_torque * m_invInertia * _dt;
        SetTransform(m_position + m_velocity * _dt, m_angle + m_angularVelocity * _dt);
    }

    vec2 BoundaryObject::VelocityAt(vec2 _worldPoint) const
    {
        vec2 const r = _worldPoint - m_position;
        return m_velocity + m_angularVelocity * vec2(-r.y, r.x);
    }

    float BoundaryObject::SignedDistance(vec2 _point, vec2& _normal) const
    {
        vec2 const local = Rotate(_point - m_position, -m_angle);

        if (m_shape == BoundaryShape::Circle)
        {
            float const len = glm::length(local);
            _normal = len > 1e-6f ? Rotate(local / len, m_angle) : vec2(1.0f, 0.0f);
            return len - m_radius;
        }

        vec2 const q = glm::abs(local) - m_halfExtents;
        vec2 const s = glm::sign(local + vec2(1e-12f));
        vec2 n;
        float dist;
        if (q.x > 0.0f || q.y > 0.0f)
        {
            vec2 const outside = glm::max(q, vec2(0.0f));
            dist = glm::length(outside);
            n = outside / dist * s;
        }
        else
        {
            dist = glm::max(q.x, q.y);
            n = q.x > q.y ? vec2(s.x, 0.0f) : vec2(0.0f, s.y);
        }
        _normal = Rotate(n, m_angle);
        return dist;
    }
}
