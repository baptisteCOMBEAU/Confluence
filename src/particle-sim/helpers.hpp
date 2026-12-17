#pragma once
#include <glm/common.hpp>
#include <glm/gtc/constants.hpp>
#include <glm/exponential.hpp>
#include <glm/geometric.hpp>

#include <vector>

#include "core/Types.h"

namespace ParticleSim
{
    inline float SmoothingKernel(float _radius, float _dst, float _scale)
    {
        // float scale = 6 / (glm::pi<float>() * glm::pow(_radius, 4.0f));
        float value = glm::max(0.0f, _radius - _dst);
        return value * value * _scale;
    }
    
    inline float SmoothingKernelDerivative(float _radius, float _dst, float _scale)
    {
        if (_dst >= _radius)
            return 0.0f;
    
        // float scale = -12.f / (glm::pi<float>() * glm::pow(_radius, 4.0f));
        float value = _radius - _dst;
        return value * _scale;
    }
    
    inline float ViscosityKernel(float _radius, float _dst, float _scale)
    {
        // float scale = 6 / (glm::pi<float>() * glm::pow(_radius, 4.0f));
        float value = glm::max(0.0f, _radius * _radius - _dst * _dst);
        return value * value * value * _scale;
    }
    
    inline float NearDensityKernel(float _radius, float _dst, float _scale)
    {
        if (_dst >= _radius) 
            return 0.0f;
        
        // float scale = 10.0f / (glm::pi<float>() * _radius * _radius * _radius * _radius * _radius); // TODO precompute scale value
        float v = _radius - _dst;
        return v * v * v * _scale;
    }
    
    inline float NearPressureDerivativeKernel(float _radius, float _dst, float _scale)
    {
        if (_dst >= _radius)
            return 0.0f;
        
        // float scale = - 30.f / glm::pi<float>() * glm::pow(_radius, 5.0f); // TODO precompute scale value
        float value = _radius - _dst;
        return value * value * _scale;
    }
    
    inline void Density(vec3 _samplePoint, float _radius, std::vector<vec3> const& _particles, float& _density)
    {
        const float mass = 1;
        const float scale = 6.0f / (glm::pi<float>() * _radius * _radius * _radius * _radius);

        for (vec3 const& p : _particles)
        {
            float dst = glm::distance(p, _samplePoint);
            if (dst > _radius || dst == 0.0f)
                continue;

            float influence = SmoothingKernel(_radius, dst, scale);
            _density += influence * mass;
        }
    }
    
    inline float CalculatePressureForce(float _density, float _targetDensity, float _pressureMult)
    {
        float densityError = _density - _targetDensity;
        return _pressureMult * densityError;
    }
    //
    // inline float CalculateSharedPressureForce(float _density, float _oDensity, float _targetDensity, float _pressureMult)
    // {
    //     float d1 = CalculatePressureForce(_density, _targetDensity, _pressureMult);
    //     float d2 = CalculatePressureForce(_oDensity, _targetDensity, _pressureMult);
    //     return (d1 + d2) * 0.5f;
    // }
    
    inline ivec2 PositionToCellCoordinates(vec2 _pos, float _radius)
    {
        int cellX = (int)glm::floor(_pos.x / _radius);
        int cellY = (int)glm::floor(_pos.y / _radius);
        return ivec2(cellX, cellY);
    }
    
    inline uint32_t HashCell(ivec2 _cell)
    {
        uint32_t a = (uint32_t)_cell.x * 15823;
        uint32_t b = (uint32_t)_cell.y * 9737333;
        return a + b;
    }
    
    inline uint32_t GetKeyFromHash(uint32_t _hash, uint32_t _lookupLength)
    {
        return _hash % _lookupLength;
    }

}
