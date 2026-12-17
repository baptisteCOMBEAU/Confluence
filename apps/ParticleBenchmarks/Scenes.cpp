#include "Scenes.h"

#include <array>
#include <cmath>
#include <random>
#include <vector>

namespace
{
    using ParticleSim::Bounds;
    using ParticleSim::Solver;

    // Spacing at which a square lattice sits at the target density. The density kernel integrates to 1,
    // so the density is roughly the number of particles per unit area: 1 / spacing^2
    float RestSpacing(Bench::FluidParams const& _p)
    {
        return 1.0f / std::sqrt(_p.targetDensity);
    }

    // Area the fluid occupies at rest
    float FluidArea(std::size_t _count, Bench::FluidParams const& _p)
    {
        float const s = RestSpacing(_p);
        return static_cast<float>(_count) * s * s;
    }

    Bounds CenteredBounds(vec2 _size)
    {
        return { -_size * 0.5f, _size * 0.5f };
    }

    void ApplyParams(Solver& _solver, Bench::FluidParams const& _p)
    {
        _solver.SetSmoothingRadius(_p.smoothingRadius);
        _solver.SetTargetDensity(_p.targetDensity);
        _solver.SetPressureMultiplier(_p.pressureMultiplier);
        _solver.SetNearPressureMultiplier(_p.nearPressureMultiplier);
        _solver.SetViscosity(_p.viscosity);
        _solver.SetGravity(_p.gravity);
        _solver.SetInteraction({});
    }

    // Fills a rectangle row by row, starting at its floor (max.y), with a small seeded jitter so the
    // lattice is not perfectly regular. Stops after _count particles, whether or not the rectangle is full
    std::vector<vec3> FillFromFloor(std::size_t _count, vec2 _min, vec2 _max, float _spacing, uint32_t _seed)
    {
        std::mt19937 rng(_seed);
        std::uniform_real_distribution<float> jitter(-0.05f * _spacing, 0.05f * _spacing);

        int const columns = std::max(1, static_cast<int>((_max.x - _min.x) / _spacing));
        // Centre the lattice horizontally inside the rectangle
        float const xStart = _min.x + ((_max.x - _min.x) - (columns - 1) * _spacing) * 0.5f;

        std::vector<vec3> particles;
        particles.reserve(_count);
        for (std::size_t i = 0; i < _count; ++i)
        {
            int const col = static_cast<int>(i % columns);
            int const row = static_cast<int>(i / columns);
            vec2 const pos = {
                xStart + col * _spacing + jitter(rng),
                _max.y - (row + 0.5f) * _spacing + jitter(rng),
            };
            particles.emplace_back(pos, 0.0f);
        }
        return particles;
    }

    void Build(Solver& _solver, Bounds const& _bounds, std::vector<vec3> const& _particles, Bench::FluidParams const& _p)
    {
        _solver.Init(_particles.size());
        _solver.SetBounds(_bounds);
        _solver.AddParticles(_particles);
        ApplyParams(_solver, _p);
    }

    // Pool filling the bottom _fill fraction of a 16:9 box
    void SetupPool(Solver& _solver, std::size_t _count, uint32_t _seed, float _fill, Bench::FluidParams const& _p)
    {
        float const boxArea = FluidArea(_count, _p) / _fill;
        float const width   = std::sqrt(boxArea * 16.0f / 9.0f);
        float const height  = boxArea / width;

        Bounds const bounds = CenteredBounds({ width, height });
        float const fluidHeight = height * _fill;

        std::vector<vec3> particles = FillFromFloor(_count,
            { bounds.min.x, bounds.max.y - fluidHeight }, bounds.max,
            RestSpacing(_p), _seed);

        Build(_solver, bounds, particles, _p);
    }

    // --- Dam break -----------------------------------------------------------------------------------
    // A column twice as tall as it is wide, against the left wall of a tank 5 columns long.
    // Released at frame 0: it collapses and the front runs along the floor (Martin & Moyce setup)
    void SetupDamBreak(Solver& _solver, std::size_t _count, uint32_t _seed)
    {
        Bench::FluidParams const p;
        float const columnWidth  = std::sqrt(FluidArea(_count, p) / 2.0f);
        float const columnHeight = 2.0f * columnWidth;

        Bounds const bounds = CenteredBounds({ 5.0f * columnWidth, 1.25f * columnHeight });

        std::vector<vec3> particles = FillFromFloor(_count,
            { bounds.min.x, bounds.max.y - columnHeight }, { bounds.min.x + columnWidth, bounds.max.y },
            RestSpacing(p), _seed);

        Build(_solver, bounds, particles, p);
    }

    // --- Resting pool --------------------------------------------------------------------------------
    // Fluid filling 40% of the box, left to settle before measuring
    void SetupRestingPool(Solver& _solver, std::size_t _count, uint32_t _seed)
    {
        SetupPool(_solver, _count, _seed, 0.4f, Bench::FluidParams{});
    }

    // --- High gravity --------------------------------------------------------------------------------
    // The resting pool under 5x gravity: the fluid compresses, so each particle has more neighbours
    void SetupHighGravity(Solver& _solver, std::size_t _count, uint32_t _seed)
    {
        Bench::FluidParams p;
        p.gravity *= 5.0f;
        SetupPool(_solver, _count, _seed, 0.4f, p);
    }

    // --- Stirring ------------------------------------------------------------------------------------
    // A pool half full, stirred by an Interaction that follows a Lissajous curve and switches between
    // pushing and pulling every 2 seconds
    void SetupStirring(Solver& _solver, std::size_t _count, uint32_t _seed)
    {
        SetupPool(_solver, _count, _seed, 0.5f, Bench::FluidParams{});
    }

    void StirringFrame(Solver& _solver, int /*_frame*/, float _time)
    {
        Bounds const& bounds = _solver.GetBounds();
        vec2 const halfSize  = bounds.Size() * 0.5f;

        ParticleSim::Interaction interaction;
        interaction.radius   = 0.2f * std::min(bounds.Size().x, bounds.Size().y);
        // Lower half of the box, where the fluid is
        interaction.pos      = bounds.Center() + vec2(0.7f * halfSize.x * std::sin(0.9f * _time),
                                                      0.5f * halfSize.y + 0.35f * halfSize.y * std::sin(1.7f * _time));
        interaction.strength = (static_cast<int>(_time / 2.0f) % 2 == 0) ? 2.5f : -2.5f;

        _solver.SetInteraction(interaction);
    }

    constexpr std::array kScenes = {
        Bench::Scene{ "dam-break",    "Changing neighbourhoods and high speeds",  0,   SetupDamBreak,    nullptr },
        Bench::Scene{ "resting-pool", "Steady state, the normal cost per step",   180, SetupRestingPool, nullptr },
        Bench::Scene{ "high-gravity", "Worst-case neighbour count",               180, SetupHighGravity, nullptr },
        Bench::Scene{ "stirring",     "Movement driven from outside",             60,  SetupStirring,    StirringFrame },
    };
}

std::span<Bench::Scene const> Bench::AllScenes()
{
    return kScenes;
}

Bench::Scene const* Bench::FindScene(std::string_view _name)
{
    for (Scene const& scene : kScenes)
    {
        if (scene.name == _name)
            return &scene;
    }
    return nullptr;
}
