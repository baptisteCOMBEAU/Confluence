#pragma once
#include <glm/common.hpp>
#include <glm/gtc/constants.hpp>
#include <glm/exponential.hpp>

namespace ParticleSim
{
    inline float SmoothingInfluence(float _radius, float _dst)
    {
        float volume = (float)(glm::pow(glm::pi<float>(), 8)) / 4.0f;
        float value = glm::max(0.0f, _radius - _dst);
        return value * value * value / volume;
    }
}
