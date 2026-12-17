#pragma once

#include <cstdint>
#include <span>
#include <string_view>

#include "particle-sim/Solver.h"

// Benchmark scenes. Each one is deterministic for a given (particle count, seed), and sizes its
// bounds from the particle count, so every count runs the same scene at the same fluid density.
// +y points down, as on screen: positive gravity pulls towards bounds.max.y (the floor).
namespace Bench
{
    // Fluid parameters shared by every scene (matches the 2D-Playground defaults)
    struct FluidParams
    {
        float smoothingRadius        = 1.6f;
        float targetDensity          = 1.9f;
        float pressureMultiplier     = 50000.0f;
        float nearPressureMultiplier = 50.0f;
        float viscosity              = 0.15f;
        float gravity                = 20.0f;
    };

    struct Scene
    {
        std::string_view name;
        std::string_view stresses;

        // Frames simulated after Setup and before warm-up, to reach the state being measured (e.g. a settled pool)
        int settleFrames = 0;

        void (*setup)(ParticleSim::Solver& _solver, std::size_t _count, uint32_t _seed) = nullptr;

        // Called before every Update, settle frames included (frame counts from 0 after Setup). May be null
        void (*perFrame)(ParticleSim::Solver& _solver, int _frame, float _time) = nullptr;
    };

    std::span<Scene const> AllScenes();
    Scene const* FindScene(std::string_view _name);
}
