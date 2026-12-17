// Advection semi-lagrangienne et correction de MacCormack

#include "grid/Solver.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#include "grid/BandDispatcher.h"

namespace
{
    // Clamp de position (champs scalaires, fantômes compris)
    float ClampSample(float _pos, float _maxPos)
    {
        // Guarde pour un possible NaN
        if (!(_pos >= 0.5f))
            return 0.5f;

        return _pos > _maxPos ? _maxPos : _pos;
    }

    float ClampRange(float _value, float _min, float _max)
    {
        // NaN compris
        if (!(_value >= _min))
            return _min;

        return _value > _max ? _max : _value;
    }

    struct BilinearSample
    {
        std::size_t i00, i10, i01, i11;
        float s0, s1, t0, t1;
    };

    BilinearSample BackTrace(FluidGrid const& _grid, int _i, int _j, float _u, float _v, float _dt0, float _maxPos)
    {
        // Remonte la caractéristique
        float const x = ClampSample(static_cast<float>(_i) - _dt0 * _u, _maxPos);
        float const y = ClampSample(static_cast<float>(_j) - _dt0 * _v, _maxPos);

        int const i0 = static_cast<int>(x);
        int const j0 = static_cast<int>(y);

        BilinearSample sample;
        sample.i00 = _grid.Index(i0, j0);
        sample.i10 = _grid.Index(i0 + 1, j0);
        sample.i01 = _grid.Index(i0, j0 + 1);
        sample.i11 = _grid.Index(i0 + 1, j0 + 1);

        sample.s1 = x - static_cast<float>(i0);
        sample.t1 = y - static_cast<float>(j0);
        sample.s0 = 1.0f - sample.s1;
        sample.t0 = 1.0f - sample.t1;
        return sample;
    }

    // Fraction [0, 1] du déplacement (_dx, _dy) parcourable en remontant depuis (_x, _y) avant le premier solide.
    // _reach : distance de Tchebychev au solide le plus proche du point de départ
    float FreePathFraction(FluidGrid const& _grid, std::uint8_t const* _solid, float _x, float _y, float _dx, float _dy,
                           float _reach, float _maxPos)
    {
        float const distance = std::max(std::abs(_dx), std::abs(_dy));

        // Tout le voisinage bilinéaire du point d'arrivée reste à distance < _reach : aucun solide possible
        if (!(distance > 0.5f) || distance + 1.0f < _reach)
            return 1.0f;

        float const maxChecks = static_cast<float>(_grid.CellsPerSide());
        int const checks = static_cast<int>(std::min(std::ceil(distance), maxChecks));

        for (int k = 1; k <= checks; ++k)
        {
            float const t = static_cast<float>(k) / static_cast<float>(checks);
            float const x = ClampSample(_x - t * _dx, _maxPos);
            float const y = ClampSample(_y - t * _dy, _maxPos);

            // Cellule la plus proche du point (les fantômes ne sont jamais solides)
            int const ci = static_cast<int>(x + 0.5f);
            int const cj = static_cast<int>(y + 0.5f);

            if (_solid[_grid.Index(ci, cj)] != 0)
                return static_cast<float>(k - 1) / static_cast<float>(checks);
        }

        return 1.0f;
    }

    BilinearSample BackTraceAroundObstacles(FluidGrid const& _grid, std::uint8_t const* _solid, std::uint8_t const* _solidDistance,
                                            int _i, int _j, float _u, float _v, float _dt0, float _maxPos)
    {
        float const reach = static_cast<float>(_solidDistance[_grid.Index(_i, _j)]);
        float const fraction = FreePathFraction(_grid, _solid, static_cast<float>(_i), static_cast<float>(_j), _dt0 * _u, _dt0 * _v,
                                                reach, _maxPos);

        return BackTrace(_grid, _i, _j, fraction * _u, fraction * _v, _dt0, _maxPos);
    }

    float Interpolate(float const* _d0, BilinearSample const& _s)
    {
        // Interpolation verticale dans chacune des deux colonnes, puis horizontale entre elles
        float const leftColumn  = _s.t0 * _d0[_s.i00] + _s.t1 * _d0[_s.i01];
        float const rightColumn = _s.t0 * _d0[_s.i10] + _s.t1 * _d0[_s.i11];

        return _s.s0 * leftColumn + _s.s1 * rightColumn;
    }

    // Échantillon bilinéaire d'un champ de faces en coordonnées d'indices (_x, _y), bornées à [1, _xMax] × [1, _yMax]
    float SampleFaces(float const* _field, FluidGrid const& _grid, float _x, float _y, float _xMax, float _yMax)
    {
        float const x = ClampRange(_x, 1.0f, _xMax);
        float const y = ClampRange(_y, 1.0f, _yMax);

        // La dernière face est atteinte avec un poids 1 sur la colonne / ligne de gauche + 1, jamais au-delà
        int const i0 = std::min(static_cast<int>(x), static_cast<int>(_xMax) - 1);
        int const j0 = std::min(static_cast<int>(y), static_cast<int>(_yMax) - 1);

        float const s1 = x - static_cast<float>(i0);
        float const t1 = y - static_cast<float>(j0);

        float const left  = (1.0f - t1) * _field[_grid.Index(i0, j0)]     + t1 * _field[_grid.Index(i0, j0 + 1)];
        float const right = (1.0f - t1) * _field[_grid.Index(i0 + 1, j0)] + t1 * _field[_grid.Index(i0 + 1, j0 + 1)];

        return (1.0f - s1) * left + s1 * right;
    }

    // Point atteint en remontant depuis (_x, _y) ; valid = ni obstacle ni bord rencontré en chemin
    struct TracedPoint
    {
        float x, y;
        bool  valid;
    };

    TracedPoint Trace(FluidGrid const& _grid, std::uint8_t const* _solid, bool _obstacles, float _x, float _y, float _dx, float _dy,
                      float _reach, float _maxPos)
    {
        float const x = _x - _dx;
        float const y = _y - _dy;

        // Écrit pour échouer sur NaN
        bool const inside = x >= 0.5f && x <= _maxPos && y >= 0.5f && y <= _maxPos;
        bool const valid = inside && (!_obstacles || FreePathFraction(_grid, _solid, _x, _y, _dx, _dy, _reach, _maxPos) >= 1.0f);
        return { x, y, valid };
    }

    // MacCormack : _advected + ½ (_original − _roundTrip), borné par les quatre valeurs lues à l'aller
    // (sinon la correction crée des extrema, donc des oscillations près des fronts)
    float CorrectedValue(float _advected, float _original, float _roundTrip, float const* _field, std::size_t _i00, std::size_t _stride)
    {
        float const a = _field[_i00];
        float const b = _field[_i00 + 1];
        float const c = _field[_i00 + _stride];
        float const d = _field[_i00 + _stride + 1];

        float const low  = std::min(std::min(a, b), std::min(c, d));
        float const high = std::max(std::max(a, b), std::max(c, d));
        return std::clamp(_advected + 0.5f * (_original - _roundTrip), low, high);
    }

    // Coin de la maille lue par SampleFaces, mêmes bornes
    std::size_t FaceStencil(FluidGrid const& _grid, float _x, float _y, float _xMax, float _yMax)
    {
        int const i0 = std::min(static_cast<int>(ClampRange(_x, 1.0f, _xMax)), static_cast<int>(_xMax) - 1);
        int const j0 = std::min(static_cast<int>(ClampRange(_y, 1.0f, _yMax)), static_cast<int>(_yMax) - 1);
        return _grid.Index(i0, j0);
    }
}

void Solver::AdvectVelocity(FluidGrid& _grid, SolverParams const& _params, float _dt)
{
    float* u = _grid.u.data();
    float* v = _grid.v.data();
    float const* u0 = _grid.u0.data();
    float const* v0 = _grid.v0.data();
    int const n = _grid.CellsPerSide();
    std::size_t const stride = static_cast<std::size_t>(_grid.Stride());

    float const nf = static_cast<float>(n);
    float const dt0 = _dt * nf;
    float const maxPos = nf + 0.5f;
    bool const open = _grid.IsOpen();
    int const lastFace = LastUnknownFaceColumn(_grid);
    bool const obstacles = HasObstacles(_grid);
    std::uint8_t const* solid = _grid.SolidMask().data();
    std::uint8_t const* solidDistance = _grid.SolidDistance().data();

    // Remonte depuis (_x, _y) ; _reach = distance au solide des deux cellules de part et d'autre de la face
    auto backTrace = [&](float _x, float _y, float _velX, float _velY, float _reach, float& _outX, float& _outY) {
        float dx = dt0 * _velX;
        float dy = dt0 * _velY;

        if (obstacles)
        {
            float const fraction = FreePathFraction(_grid, solid, _x, _y, dx, dy, _reach, maxPos);
            dx *= fraction;
            dy *= fraction;
        }

        _outX = _x - dx;
        _outY = _y - dy;
    };

    m_dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
        for (int j = _rowBegin; j < _rowEnd; ++j)
        {
            // Faces verticales intérieures (et de sortie en boîte ouverte), au point (i − ½, j)
            for (int i = 2; i <= lastFace; ++i)
            {
                std::size_t const idx = _grid.Index(i, j);
                float const velY = 0.25f * (v0[idx - 1] + v0[idx] + v0[idx - 1 + stride] + v0[idx + stride]);
                float const reach = static_cast<float>(std::min(solidDistance[idx], solidDistance[idx - 1]));

                float x = 0.0f;
                float y = 0.0f;
                backTrace(static_cast<float>(i) - 0.5f, static_cast<float>(j), u0[idx], velY, reach, x, y);

                // Indices du champ u : la face i est au point x = i − ½
                u[idx] = SampleFaces(u0, _grid, x + 0.5f, y, nf + 1.0f, nf);
            }

            // Faces horizontales intérieures, au point (i, j − ½)
            if (j >= 2)
            {
                for (int i = 1; i <= n; ++i)
                {
                    std::size_t const idx = _grid.Index(i, j);
                    float const velX = 0.25f * (u0[idx - stride] + u0[idx - stride + 1] + u0[idx] + u0[idx + 1]);
                    float const reach = static_cast<float>(std::min(solidDistance[idx], solidDistance[idx - stride]));

                    float x = 0.0f;
                    float y = 0.0f;
                    backTrace(static_cast<float>(i), static_cast<float>(j) - 0.5f, velX, v0[idx], reach, x, y);

                    // Fluide venu d'avant l'entrée : pas de vitesse transverse
                    v[idx] = open && x < 0.5f ? 0.0f : SampleFaces(v0, _grid, x, y + 0.5f, nf, nf + 1.0f);
                }
            }
        }
    });

    SetBoundary(_grid, Boundary::VelocityX, _grid.u);
    SetBoundary(_grid, Boundary::VelocityY, _grid.v);

    if (_params.macCormack)
        CorrectAdvectedVelocity(_grid, _dt);
}

void Solver::CorrectAdvectedVelocity(FluidGrid& _grid, float _dt)
{
    // u0 / v0 : vitesse avant advection ; u / v : résultat semi-lagrangien
    float const* u = _grid.u.data();
    float const* v = _grid.v.data();
    float const* u0 = _grid.u0.data();
    float const* v0 = _grid.v0.data();
    float* uOut = _grid.scratch.data();
    float* vOut = _grid.div.data();

    int const n = _grid.CellsPerSide();
    std::size_t const stride = static_cast<std::size_t>(_grid.Stride());
    float const nf = static_cast<float>(n);
    float const dt0 = _dt * nf;
    float const maxPos = nf + 0.5f;
    int const lastFace = LastUnknownFaceColumn(_grid);
    bool const obstacles = HasObstacles(_grid);
    std::uint8_t const* solid = _grid.SolidMask().data();
    std::uint8_t const* solidDistance = _grid.SolidDistance().data();

    m_dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
        for (int j = _rowBegin; j < _rowEnd; ++j)
        {
            // Faces verticales, au point (i − ½, j)
            for (int i = 2; i <= lastFace; ++i)
            {
                std::size_t const idx = _grid.Index(i, j);
                float const x = static_cast<float>(i) - 0.5f;
                float const y = static_cast<float>(j);
                float const dx = dt0 * u0[idx];
                float const dy = dt0 * 0.25f * (v0[idx - 1] + v0[idx] + v0[idx - 1 + stride] + v0[idx + stride]);
                float const reach = static_cast<float>(std::min(solidDistance[idx], solidDistance[idx - 1]));

                TracedPoint const back = Trace(_grid, solid, obstacles, x, y, dx, dy, reach, maxPos);
                TracedPoint const forth = Trace(_grid, solid, obstacles, x, y, -dx, -dy, reach, maxPos);

                // Contre un bord ou un obstacle, l'aller-retour n'a pas de sens : on garde le semi-lagrangien
                uOut[idx] = u[idx];
                if (back.valid && forth.valid)
                {
                    float const roundTrip = SampleFaces(u, _grid, forth.x + 0.5f, forth.y, nf + 1.0f, nf);
                    uOut[idx] = CorrectedValue(u[idx], u0[idx], roundTrip, u0, FaceStencil(_grid, back.x + 0.5f, back.y, nf + 1.0f, nf), stride);
                }
            }

            // Faces horizontales, au point (i, j − ½)
            if (j >= 2)
            {
                for (int i = 1; i <= n; ++i)
                {
                    std::size_t const idx = _grid.Index(i, j);
                    float const x = static_cast<float>(i);
                    float const y = static_cast<float>(j) - 0.5f;
                    float const dx = dt0 * 0.25f * (u0[idx - stride] + u0[idx - stride + 1] + u0[idx] + u0[idx + 1]);
                    float const dy = dt0 * v0[idx];
                    float const reach = static_cast<float>(std::min(solidDistance[idx], solidDistance[idx - stride]));

                    TracedPoint const back = Trace(_grid, solid, obstacles, x, y, dx, dy, reach, maxPos);
                    TracedPoint const forth = Trace(_grid, solid, obstacles, x, y, -dx, -dy, reach, maxPos);

                    vOut[idx] = v[idx];
                    if (back.valid && forth.valid)
                    {
                        float const roundTrip = SampleFaces(v, _grid, forth.x, forth.y + 0.5f, nf, nf + 1.0f);
                        vOut[idx] = CorrectedValue(v[idx], v0[idx], roundTrip, v0, FaceStencil(_grid, back.x, back.y + 0.5f, nf, nf + 1.0f), stride);
                    }
                }
            }
        }
    });

    std::swap(_grid.u, _grid.scratch);
    std::swap(_grid.v, _grid.div);
    SetBoundary(_grid, Boundary::VelocityX, _grid.u);
    SetBoundary(_grid, Boundary::VelocityY, _grid.v);
}

void Solver::CorrectAdvectedScalar(FluidGrid& _grid, Boundary _b, std::vector<float>& _d, std::vector<float> const& _d0, float _dt)
{
    float const* d = _d.data();
    float const* d0 = _d0.data();
    float const* u = _grid.u.data();
    float const* v = _grid.v.data();
    float* out = _grid.scratch.data();

    int const n = _grid.CellsPerSide();
    std::size_t const stride = static_cast<std::size_t>(_grid.Stride());
    float const dt0 = _dt * static_cast<float>(n);
    float const maxPos = static_cast<float>(n) + 0.5f;
    bool const obstacles = HasObstacles(_grid);
    std::uint8_t const* solid = _grid.SolidMask().data();
    std::uint8_t const* solidDistance = _grid.SolidDistance().data();

    m_dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
        for (int j = _rowBegin; j < _rowEnd; ++j)
        {
            for (int i = 1; i <= n; ++i)
            {
                std::size_t const idx = _grid.Index(i, j);
                float const x = static_cast<float>(i);
                float const y = static_cast<float>(j);
                float const uc = 0.5f * (u[idx] + u[idx + 1]);
                float const vc = 0.5f * (v[idx] + v[idx + stride]);
                float const reach = static_cast<float>(solidDistance[idx]);

                TracedPoint const back = Trace(_grid, solid, obstacles, x, y, dt0 * uc, dt0 * vc, reach, maxPos);
                TracedPoint const forth = Trace(_grid, solid, obstacles, x, y, -dt0 * uc, -dt0 * vc, reach, maxPos);

                out[idx] = d[idx];
                if (back.valid && forth.valid)
                {
                    float const roundTrip = Interpolate(d, BackTrace(_grid, i, j, -uc, -vc, dt0, maxPos));
                    std::size_t const stencil = _grid.Index(static_cast<int>(back.x), static_cast<int>(back.y));
                    out[idx] = CorrectedValue(d[idx], d0[idx], roundTrip, d0, stencil, stride);
                }
            }
        }
    });

    std::swap(_d, _grid.scratch);
    SetBoundary(_grid, _b, _d);
}

void Solver::Advect(FluidGrid const& _grid, Boundary _b, std::vector<float>& _d, std::vector<float> const& _d0,
                    std::vector<float> const& _u, std::vector<float> const& _v, float _dt)
{
    float* d = _d.data();
    float const* d0 = _d0.data();
    float const* u = _u.data();
    float const* v = _v.data();
    int const n = _grid.CellsPerSide();
    std::size_t const stride = static_cast<std::size_t>(_grid.Stride());

    float const dt0 = _dt * static_cast<float>(n);
    float const maxPos = static_cast<float>(n) + 0.5f;
    bool const obstacles = HasObstacles(_grid);
    std::uint8_t const* solid = _grid.SolidMask().data();
    std::uint8_t const* solidDistance = _grid.SolidDistance().data();

    m_dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
        for (int j = _rowBegin; j < _rowEnd; ++j)
        {
            for (int i = 1; i <= n; ++i)
            {
                std::size_t const idx = _grid.Index(i, j);

                // Vitesse au centre = moyenne des deux faces opposées
                float const uc = 0.5f * (u[idx] + u[idx + 1]);
                float const vc = 0.5f * (v[idx] + v[idx + stride]);

                BilinearSample const sample = obstacles
                    ? BackTraceAroundObstacles(_grid, solid, solidDistance, i, j, uc, vc, dt0, maxPos)
                    : BackTrace(_grid, i, j, uc, vc, dt0, maxPos);

                d[idx] = Interpolate(d0, sample);
            }
        }
    });

    SetBoundary(_grid, _b, _d);
}
