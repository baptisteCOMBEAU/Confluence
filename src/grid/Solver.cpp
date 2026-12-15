#include "grid/Solver.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <utility>
#include <vector>

#include "grid/BandDispatcher.h"

// Grille décalée (MAC), mêmes tableaux (N + 2)² que les champs scalaires :
//   u[Index(i, j)] = composante x sur la face gauche de la cellule (i, j), au point (i − ½, j)
//   v[Index(i, j)] = composante y sur la face basse de la cellule (i, j), au point (i, j − ½)
// Faces de paroi (u colonnes 1 et N + 1, v lignes 1 et N + 1) et faces touchant un solide : vitesse nulle.
// Boîte ouverte (WindTunnel) : u colonne 1 = vitesse d'entrée, u colonne N + 1 = inconnue, avec p = 0 dans la colonne
// fantôme de droite. Les lignes 1 et N + 1 de v restent fermées.
// Divergence d'une cellule = (u[i+1] − u[i] + v[j+1] − v[j]) / h : avec le gradient par face, D∘G est exactement
// le Laplacien à 5 points (Neumann aux faces fermées), la projection est donc exacte jusqu'aux parois.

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

    bool HasObstacles(FluidGrid const& _grid)
    {
        return !_grid.ObstacleCells().empty();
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

    void ApplyScalarOuterBoundary(FluidGrid const& _grid, std::vector<float>& _x)
    {
        int const n = _grid.CellsPerSide();

        for (int k = 1; k <= n; ++k)
        {
            _x[_grid.Index(0, k)] = _x[_grid.Index(1, k)];
            _x[_grid.Index(n + 1, k)] = _x[_grid.Index(n, k)];
            _x[_grid.Index(k, 0)] = _x[_grid.Index(k, 1)];
            _x[_grid.Index(k, n + 1)] = _x[_grid.Index(k, n)];
        }

        // Coins = moyenne des deux fantômes adjacents
        _x[_grid.Index(0, 0)] = 0.5f * (_x[_grid.Index(1, 0)] + _x[_grid.Index(0, 1)]);
        _x[_grid.Index(0, n + 1)] = 0.5f * (_x[_grid.Index(1, n + 1)] + _x[_grid.Index(0, n)]);
        _x[_grid.Index(n + 1, 0)] = 0.5f * (_x[_grid.Index(n, 0)] + _x[_grid.Index(n + 1, 1)]);
        _x[_grid.Index(n + 1, n + 1)] = 0.5f * (_x[_grid.Index(n, n + 1)] + _x[_grid.Index(n + 1, n)]);
    }

    // Colorant entrant par le bord gauche d'une boîte ouverte (la sortie reste en Neumann)
    void ApplyInflowDensity(FluidGrid const& _grid, std::vector<float> const& _inflow, std::vector<float>& _x)
    {
        if (!_grid.IsOpen())
            return;

        for (int j = 1; j <= _grid.CellsPerSide(); ++j)
            _x[_grid.Index(0, j)] = _inflow[static_cast<std::size_t>(j)];
    }

    // Pression : Neumann aux parois et à l'entrée (vitesse imposée), nulle derrière une sortie ouverte
    void ApplyPressureOuterBoundary(FluidGrid const& _grid, std::vector<float>& _p)
    {
        ApplyScalarOuterBoundary(_grid, _p);

        if (!_grid.IsOpen())
            return;

        int const n = _grid.CellsPerSide();
        for (int j = 0; j <= n + 1; ++j)
            _p[_grid.Index(n + 1, j)] = 0.0f;
    }

    // Dernière colonne de faces u inconnues : la face de sortie en fait partie en boîte ouverte
    int LastUnknownFaceColumn(FluidGrid const& _grid)
    {
        return _grid.IsOpen() ? _grid.CellsPerSide() + 1 : _grid.CellsPerSide();
    }

    // La diffusion ne traite pas les faces de sortie : elles gardent leur valeur d'avant
    void KeepOutflowFaces(FluidGrid const& _grid, Boundary _b, std::vector<float>& _x, std::vector<float> const& _x0)
    {
        if (_b != Boundary::VelocityX || !_grid.IsOpen())
            return;

        int const n = _grid.CellsPerSide();
        for (int j = 1; j <= n; ++j)
            _x[_grid.Index(n + 1, j)] = _x0[_grid.Index(n + 1, j)];
    }

    // u : faces des parois gauche / droite nulles, rangées fantômes haut / bas copiées (glissement libre)
    void ApplyVelocityXOuterBoundary(FluidGrid const& _grid, std::vector<float>& _u)
    {
        int const n = _grid.CellsPerSide();
        bool const open = _grid.IsOpen();

        for (int j = 0; j <= n + 1; ++j)
        {
            // Entrée à vitesse imposée, sauf face bouchée par un obstacle
            float const inflow = open && !_grid.IsSolid(1, j) ? _grid.GetWindTunnel().inflowSpeed : 0.0f;
            _u[_grid.Index(0, j)] = inflow;
            _u[_grid.Index(1, j)] = inflow;

            // Sortie ouverte : valeur calculée par l'advection et la projection
            if (!open)
                _u[_grid.Index(n + 1, j)] = 0.0f;
        }

        for (int i = 0; i <= n + 1; ++i)
        {
            _u[_grid.Index(i, 0)] = _u[_grid.Index(i, 1)];
            _u[_grid.Index(i, n + 1)] = _u[_grid.Index(i, n)];
        }
    }

    // v : faces des parois basse / haute nulles, colonnes fantômes gauche / droite copiées (glissement libre)
    void ApplyVelocityYOuterBoundary(FluidGrid const& _grid, std::vector<float>& _v)
    {
        int const n = _grid.CellsPerSide();

        for (int i = 0; i <= n + 1; ++i)
        {
            _v[_grid.Index(i, 0)] = 0.0f;
            _v[_grid.Index(i, 1)] = 0.0f;
            _v[_grid.Index(i, n + 1)] = 0.0f;
        }

        for (int j = 0; j <= n + 1; ++j)
        {
            // Le fluide entrant n'a pas de vitesse transverse
            _v[_grid.Index(0, j)] = _grid.IsOpen() ? 0.0f : _v[_grid.Index(1, j)];
            _v[_grid.Index(n + 1, j)] = _v[_grid.Index(n, j)];
        }
    }

    // Applique _fix à chaque cellule fluide de bord des lignes [_rowBegin, _rowEnd[
    template <typename Fix>
    void ForEachFluidBoundaryCell(FluidGrid const& _grid, int _rowBegin, int _rowEnd, Fix&& _fix)
    {
        std::vector<std::size_t> const& cells = _grid.FluidBoundaryCells();
        std::vector<std::size_t> const& rowStart = _grid.FluidBoundaryRowStart();

        for (int j = _rowBegin; j < _rowEnd; ++j)
        {
            std::size_t const end = rowStart[static_cast<std::size_t>(j) + 1];
            for (std::size_t k = rowStart[static_cast<std::size_t>(j)]; k < end; ++k)
                _fix(cells[k], j);
        }
    }

    // Poisson sans obstacle -> moyenne des 4 voisines
    float RelaxPressure(float const* _p, float const* _rhs, std::size_t _idx, std::size_t _stride)
    {
        float const sum = _p[_idx - 1] + _p[_idx + 1] + _p[_idx - _stride] + _p[_idx + _stride];
        return (_rhs[_idx] + sum) * 0.25f;
    }

    // Poisson au contact d'un obstacle -> faces fermées ignorées (Neumann)
    float RelaxPressureNeumann(float const* _p, float const* _rhs, std::uint8_t const* _solid, std::size_t _idx, std::size_t _stride)
    {
        std::size_t const neighbours[4] = { _idx - 1, _idx + 1, _idx - _stride, _idx + _stride };

        float sum = 0.0f;
        int count = 0;

        for (std::size_t nb : neighbours)
        {
            if (_solid[nb] == 0)
            {
                sum += _p[nb];
                ++count;
            }
        }

        // Cellule fluide enfermée entre quatre solides -> pression indéterminée, sans effet
        return count > 0 ? (_rhs[_idx] + sum) / static_cast<float>(count) : 0.0f;
    }

    // (1 − w) × ancienne + w × Gauss-Seidel ; w = 1 rend exactement _relaxed (0 × ancienne = 0)
    float OverRelax(float _old, float _relaxed, float _omega)
    {
        return (1.0f - _omega) * _old + _omega * _relaxed;
    }

    // Cellule de la couleur traitée par la passe _color du rouge-noir
    bool IsColor(FluidGrid const& _grid, std::size_t _idx, int _j, int _color)
    {
        int const i = static_cast<int>(_idx - _grid.Index(0, _j));
        return ((i + _j + _color) & 1) == 0;
    }

    // Bornes des valeurs inconnues d'un champ : les faces de paroi sont fixées par les conditions aux limites
    struct FieldRange
    {
        int firstColumn;
        int firstRow;
    };

    FieldRange RangeOf(Boundary _b)
    {
        switch (_b)
        {
        case Boundary::VelocityX: return { 2, 1 };
        case Boundary::VelocityY: return { 1, 2 };
        case Boundary::Scalar:
        case Boundary::Scalar2:   break;
        }
        return { 1, 1 };
    }

    // Valeur fixée par un solide : la cellule pour un scalaire, une des deux cellules de part et d'autre pour une face
    bool IsFixed(std::uint8_t const* _solid, Boundary _b, std::size_t _idx, std::size_t _stride)
    {
        switch (_b)
        {
        case Boundary::VelocityX: return _solid[_idx] != 0 || _solid[_idx - 1] != 0;
        case Boundary::VelocityY: return _solid[_idx] != 0 || _solid[_idx - _stride] != 0;
        case Boundary::Scalar:
        case Boundary::Scalar2:   break;
        }
        return _solid[_idx] != 0;
    }

    // 2e membre de Poisson = −h × somme des flux sortants (u[i+1] − u[i] + v[j+1] − v[j])
    void ComputeDivergence(BandDispatcher& _dispatcher, FluidGrid& _grid)
    {
        int const n = _grid.CellsPerSide();
        std::size_t const stride = static_cast<std::size_t>(_grid.Stride());
        float const rhsScale = -1.0f / static_cast<float>(n);

        float const* u = _grid.u.data();
        float const* v = _grid.v.data();
        float* div = _grid.div.data();

        // Faces fermées nulles : pas de cas particulier aux parois ni aux obstacles
        _dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
            for (int j = _rowBegin; j < _rowEnd; ++j)
            {
                for (std::size_t idx = _grid.Index(1, j), last = _grid.Index(n, j); idx <= last; ++idx)
                    div[idx] = rhsScale * ((u[idx + 1] - u[idx]) + (v[idx + stride] - v[idx]));
            }
        });
    }

    void PressureIterations(BandDispatcher& _dispatcher, FluidGrid& _grid, SolverParams const& _params)
    {
        int const n = _grid.CellsPerSide();
        std::size_t const stride = static_cast<std::size_t>(_grid.Stride());
        float const* rhs = _grid.div.data();
        std::uint8_t const* solid = _grid.SolidMask().data();
        bool const obstacles = HasObstacles(_grid);
        float const omega = _params.sorWeight;

        // Hors de ]0, 2[ le SOR diverge (NaN compris : la comparaison échoue)
        if (!(omega > 0.0f && omega < 2.0f))
            throw std::invalid_argument("Solver: sorWeight must be in ]0, 2[");

        // Départ à chaud : les fantômes peuvent dater d'avant l'ouverture de la boîte
        if (_grid.IsOpen())
            ApplyPressureOuterBoundary(_grid, _grid.p);

        for (int iteration = 0; iteration < _params.iterations; ++iteration)
        {
            if (_params.linearSolver == LinearSolver::Jacobi)
            {
                float const* src = _grid.p.data();
                float* dst = _grid.scratch.data();

                _dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
                    for (int j = _rowBegin; j < _rowEnd; ++j)
                    {
                        for (std::size_t idx = _grid.Index(1, j), last = _grid.Index(n, j); idx <= last; ++idx)
                            dst[idx] = RelaxPressure(src, rhs, idx, stride);
                    }

                    // Jacobi ne lit que src
                    if (obstacles)
                    {
                        ForEachFluidBoundaryCell(_grid, _rowBegin, _rowEnd, [&](std::size_t _idx, int) {
                            dst[_idx] = RelaxPressureNeumann(src, rhs, solid, _idx, stride);
                        });
                    }
                });

                std::swap(_grid.p, _grid.scratch);
            }
            else
            {
                float* p = _grid.p.data();

                for (int color = 0; color < 2; ++color)
                {
                    _dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
                        // Valeurs Neumann calculées avant la boucle principale, qui écrase p aux cellules de bord :
                        // elles ne lisent que l'autre couleur, inchangée pendant cette passe
                        thread_local std::vector<float> boundaryValues;
                        if (obstacles)
                        {
                            std::vector<std::size_t> const& rowStart = _grid.FluidBoundaryRowStart();
                            boundaryValues.resize(rowStart[static_cast<std::size_t>(_rowEnd)] - rowStart[static_cast<std::size_t>(_rowBegin)]);

                            ForEachFluidBoundaryCell(_grid, _rowBegin, _rowEnd, [&, k = std::size_t(0)](std::size_t _idx, int _j) mutable {
                                if (IsColor(_grid, _idx, _j, color))
                                    boundaryValues[k] = OverRelax(p[_idx], RelaxPressureNeumann(p, rhs, solid, _idx, stride), omega);
                                ++k;
                            });
                        }

                        for (int j = _rowBegin; j < _rowEnd; ++j)
                        {
                            // Première colonne de la couleur sur cette ligne
                            int const firstColumn = 1 + ((j + color + 1) & 1);

                            for (int i = firstColumn; i <= n; i += 2)
                            {
                                std::size_t const idx = _grid.Index(i, j);
                                p[idx] = OverRelax(p[idx], RelaxPressure(p, rhs, idx, stride), omega);
                            }
                        }

                        if (obstacles)
                        {
                            ForEachFluidBoundaryCell(_grid, _rowBegin, _rowEnd, [&, k = std::size_t(0)](std::size_t _idx, int _j) mutable {
                                if (IsColor(_grid, _idx, _j, color))
                                    p[_idx] = boundaryValues[k];
                                ++k;
                            });
                        }
                    });
                }
            }

            // Fantômes = copie : Neumann sur les parois extérieures ; p = 0 derrière une sortie ouverte
            ApplyPressureOuterBoundary(_grid, _grid.p);
        }
    }

    // Gradient par face = (p[cellule] − p[cellule voisine]) / h. Les faces de paroi ne sont pas touchées ;
    // les faces au contact d'un solide reçoivent une valeur que SetBoundary remet à zéro
    void SubtractPressureGradient(BandDispatcher& _dispatcher, FluidGrid& _grid)
    {
        int const n = _grid.CellsPerSide();
        std::size_t const stride = static_cast<std::size_t>(_grid.Stride());
        float const gradientScale = static_cast<float>(n);
        int const lastFace = LastUnknownFaceColumn(_grid);

        float* u = _grid.u.data();
        float* v = _grid.v.data();
        float const* p = _grid.p.data();

        _dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
            for (int j = _rowBegin; j < _rowEnd; ++j)
            {
                // Faces verticales intérieures : colonnes 2..N, plus la sortie en boîte ouverte
                for (std::size_t idx = _grid.Index(2, j), last = _grid.Index(lastFace, j); idx <= last; ++idx)
                    u[idx] -= gradientScale * (p[idx] - p[idx - 1]);

                // Faces horizontales intérieures : lignes 2..N (la ligne j écrit la face basse de ses cellules)
                if (j >= 2)
                {
                    for (std::size_t idx = _grid.Index(1, j), last = _grid.Index(n, j); idx <= last; ++idx)
                        v[idx] -= gradientScale * (p[idx] - p[idx - stride]);
                }
            }
        });
    }
}

Solver::Solver(BandDispatcher& _dispatcher) : m_dispatcher(_dispatcher)
{
}

void Solver::Step(FluidGrid& _grid, SolverParams const& _params, float _dt)
{
    _grid.UpdateObstacles();

    VelocityStep(_grid, _params, _dt);
    DensityStep(_grid, _params, Boundary::Scalar, _grid.dens, _grid.dens0, _dt);
    if (_grid.IsOpen())
        DensityStep(_grid, _params, Boundary::Scalar2, _grid.dens2, _grid.dens20, _dt);

    // Reset pour prochain Step
    ClearSources(_grid);
}

void Solver::Project(FluidGrid& _grid, SolverParams const& _params)
{
    _grid.UpdateObstacles();

    // L'appelant a pu modifier des faces fermées
    SetBoundary(_grid, Boundary::VelocityX, _grid.u);
    SetBoundary(_grid, Boundary::VelocityY, _grid.v);

    ProjectVelocity(_grid, _params);
}

float Solver::MaxDivergence(FluidGrid const& _grid, int _margin)
{
    int const n = _grid.CellsPerSide();
    std::size_t const stride = static_cast<std::size_t>(_grid.Stride());

    int const first = 1 + std::max(0, _margin);
    int const last = n - std::max(0, _margin);

    float const divergenceScale = static_cast<float>(n);
    float maxDiv = 0.0f;

    for (int j = first; j <= last; ++j)
    {
        for (int i = first; i <= last; ++i)
        {
            std::size_t const idx = _grid.Index(i, j);
            if (_grid.IsSolid(idx))
                continue;

            float const div = divergenceScale * ((_grid.u[idx + 1] - _grid.u[idx]) + (_grid.v[idx + stride] - _grid.v[idx]));
            maxDiv = std::max(maxDiv, std::abs(div));
        }
    }
    return maxDiv;
}

void Solver::VelocityStep(FluidGrid& _grid, SolverParams const& _params, float _dt)
{
    // Sources
    AddVelocitySources(_grid, _dt);

    // Diffusion
    if (_params.viscosity > 0.0f)
    {
        std::swap(_grid.u0, _grid.u);
        Diffuse(_grid, _params, Boundary::VelocityX, _grid.u, _grid.u0, _params.viscosity, _dt);

        std::swap(_grid.v0, _grid.v);
        Diffuse(_grid, _params, Boundary::VelocityY, _grid.v, _grid.v0, _params.viscosity, _dt);
    }
    else
    {
        // Sans viscosité la diffusion est l'identité : seuls les bords sont à remettre à jour après les sources
        SetBoundary(_grid, Boundary::VelocityX, _grid.u);
        SetBoundary(_grid, Boundary::VelocityY, _grid.v);
    }

    // Projection
    ProjectVelocity(_grid, _params);

    // Advection
    std::swap(_grid.u0, _grid.u);
    std::swap(_grid.v0, _grid.v);
    AdvectVelocity(_grid, _params, _dt);

    // Projection
    ProjectVelocity(_grid, _params);
}

void Solver::DensityStep(FluidGrid& _grid, SolverParams const& _params, Boundary _b, std::vector<float>& _dens,
                         std::vector<float>& _dens0, float _dt)
{
    AddSource(_grid, _dens, _dens0, _dt);

    if (_params.diffusion > 0.0f)
    {
        std::swap(_dens0, _dens);
        Diffuse(_grid, _params, _b, _dens, _dens0, _params.diffusion, _dt);
    }
    else
    {
        SetBoundary(_grid, _b, _dens);
    }

    std::swap(_dens0, _dens);
    Advect(_grid, _b, _dens, _dens0, _grid.u, _grid.v, _dt);

    if (_params.macCormack)
        CorrectAdvectedScalar(_grid, _b, _dens, _dens0, _dt);
}

void Solver::AddVelocitySources(FluidGrid& _grid, float _dt)
{
    float* u = _grid.u.data();
    float* v = _grid.v.data();
    float const* su = _grid.u0.data();
    float const* sv = _grid.v0.data();
    int const n = _grid.CellsPerSide();

    // Les faces de paroi (colonne / ligne N + 1) restent nulles : SetBoundary suit
    m_dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
        for (int j = _rowBegin; j < _rowEnd; ++j)
        {
            for (std::size_t idx = _grid.Index(1, j), last = _grid.Index(n, j); idx <= last; ++idx)
            {
                u[idx] += _dt * su[idx];
                v[idx] += _dt * sv[idx];
            }
        }
    });
}

void Solver::AddSource(FluidGrid const& _grid, std::vector<float>& _x, std::vector<float> const& _source, float _dt)
{
    float* x = _x.data();
    float const* src = _source.data();
    int const n = _grid.CellsPerSide();

    m_dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
        for (int j = _rowBegin; j < _rowEnd; ++j)
        {
            for (std::size_t idx = _grid.Index(1, j), last = _grid.Index(n, j); idx <= last; ++idx)
            {
                x[idx] += _dt * src[idx];
            }
        }
    });
}

void Solver::Diffuse(FluidGrid& _grid, SolverParams const& _params, Boundary _b, std::vector<float>& _x,
                     std::vector<float> const& _x0, float _coefficient, float _dt)
{
    float const n = static_cast<float>(_grid.CellsPerSide());
    float const a = _dt * _coefficient * n * n;

    LinearSolve(_grid, _params, _b, _x, _x0, a, 1.0f + 4.0f * a);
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

void Solver::ProjectVelocity(FluidGrid& _grid, SolverParams const& _params)
{
    ComputeDivergence(m_dispatcher, _grid);
    SolvePressure(_grid, _params);
    SubtractPressureGradient(m_dispatcher, _grid);

    SetBoundary(_grid, Boundary::VelocityX, _grid.u);
    SetBoundary(_grid, Boundary::VelocityY, _grid.v);
}

void Solver::SolvePressure(FluidGrid& _grid, SolverParams const& _params)
{
    // Warm start
    PressureIterations(m_dispatcher, _grid, _params);
}

void Solver::LinearSolve(FluidGrid& _grid, SolverParams const& _params, Boundary _b, std::vector<float>& _x,
                         std::vector<float> const& _x0, float _a, float _c)
{
    int const n = _grid.CellsPerSide();
    int const stride = _grid.Stride();
    float const invC = 1.0f / _c;
    FieldRange const range = RangeOf(_b);

	// Relaxation de la valeur basée sur ses 4 voisines
    auto relax = [=](float const* _src, float const* _rhs, std::size_t _idx)
    {
        float const neighbourSum = _src[_idx - 1] + _src[_idx + 1] + _src[_idx - stride] + _src[_idx + stride];

        return (_rhs[_idx] + _a * neighbourSum) * invC;
    };

    KeepOutflowFaces(_grid, _b, _x, _x0);

    for (int iteration = 0; iteration < _params.iterations; ++iteration)
    {
        float const* x0 = _x0.data();

        if (_params.linearSolver == LinearSolver::Jacobi)
        {
            float const* src = _x.data();
            float* dst = _grid.scratch.data();

            // Les valeurs fixées (parois, solides) sont réécrites par SetBoundary après l'échange
            m_dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
                for (int j = std::max(_rowBegin, range.firstRow); j < _rowEnd; ++j)
                {
                    for (std::size_t idx = _grid.Index(range.firstColumn, j), last = _grid.Index(n, j); idx <= last; ++idx)
                    {
                        dst[idx] = relax(src, x0, idx);
                    }
                }
            });

            std::swap(_x, _grid.scratch);
        }
        else
        {
            float* x = _x.data();
            std::uint8_t const* solid = _grid.SolidMask().data();
            std::size_t const uStride = static_cast<std::size_t>(stride);

            // Une couleur ne lit que l'autre couleur
            for (int color = 0; color < 2; ++color)
            {
                m_dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
                    for (int j = std::max(_rowBegin, range.firstRow); j < _rowEnd; ++j)
                    {
                        // Première colonne de la couleur sur cette ligne : (i + j + color) pair
                        int const firstColumn = range.firstColumn + ((range.firstColumn + j + color) & 1);

                        for (int i = firstColumn; i <= n; i += 2)
                        {
                            std::size_t const idx = _grid.Index(i, j);

                            // En place : une valeur fausse ici serait lue par l'autre couleur
                            if (IsFixed(solid, _b, idx, uStride))
                                continue;

                            x[idx] = relax(x, x0, idx);
                        }
                    }
                });
            }
        }

        // Jacobi vient d'échanger _x avec scratch
        KeepOutflowFaces(_grid, _b, _x, _x0);
        SetBoundary(_grid, _b, _x);
    }
}

void Solver::ClearSources(FluidGrid& _grid)
{
    float* const fields[] = { _grid.u0.data(), _grid.v0.data(), _grid.dens0.data(), _grid.dens20.data() };
    int const n = _grid.CellsPerSide();
    int const stride = _grid.Stride();

    m_dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
        for (float* x : fields)
            std::fill(x + _grid.Index(0, _rowBegin), x + _grid.Index(0, _rowEnd), 0.0f);
    });

    // Lignes fantômes du haut et du bas
    for (float* x : fields)
    {
        std::fill(x + _grid.Index(0, 0), x + _grid.Index(0, 0) + stride, 0.0f);
        std::fill(x + _grid.Index(0, n + 1), x + _grid.Index(0, n + 1) + stride, 0.0f);
    }
}

void Solver::SetObstacleBoundary(FluidGrid const& _grid, Boundary _b, std::vector<float>& _x)
{
    std::size_t const stride = static_cast<std::size_t>(_grid.Stride());
    float* x = _x.data();

    switch (_b)
    {
    case Boundary::VelocityX:
        // Obstacle immobile : ses faces gauche et droite sont fermées
        for (ObstacleCell const& cell : _grid.ObstacleCells())
        {
            x[cell.idx] = 0.0f;
            x[cell.idx + 1] = 0.0f;
        }
        return;

    case Boundary::VelocityY:
        for (ObstacleCell const& cell : _grid.ObstacleCells())
        {
            x[cell.idx] = 0.0f;
            x[cell.idx + stride] = 0.0f;
        }
        return;

    case Boundary::Scalar:
    case Boundary::Scalar2:
        break;
    }

    for (ObstacleCell const& cell : _grid.ObstacleCells())
    {
        std::size_t const idx = cell.idx;

        // Cellule enfouie : Jacobi / Advect y ont écrit n'importe quoi, et l'advection peut la lire en diagonale
        if (cell.fluidMask == 0)
        {
            x[idx] = 0.0f;
            continue;
        }

        bool const left = (cell.fluidMask & FluidLeft) != 0;
        bool const right = (cell.fluidMask & FluidRight) != 0;
        bool const down = (cell.fluidMask & FluidDown) != 0;
        bool const up = (cell.fluidMask & FluidUp) != 0;

        float const sum = (left ? x[idx - 1] : 0.0f) + (right ? x[idx + 1] : 0.0f) + (down ? x[idx - stride] : 0.0f)
                        + (up ? x[idx + stride] : 0.0f);
        float const count = static_cast<float>(left) + static_cast<float>(right) + static_cast<float>(down) + static_cast<float>(up);

        // Neumann : moyenne des voisines fluides
        x[idx] = sum / count;
    }
}

void Solver::SetOuterBoundary(FluidGrid const& _grid, Boundary _b, std::vector<float>& _x)
{
    switch (_b)
    {
    case Boundary::VelocityX: ApplyVelocityXOuterBoundary(_grid, _x); return;
    case Boundary::VelocityY: ApplyVelocityYOuterBoundary(_grid, _x); return;
    case Boundary::Scalar:
        ApplyScalarOuterBoundary(_grid, _x);
        ApplyInflowDensity(_grid, _grid.InflowDens(), _x);
        return;
    case Boundary::Scalar2:
        ApplyScalarOuterBoundary(_grid, _x);
        ApplyInflowDensity(_grid, _grid.InflowDens2(), _x);
        return;
    }
}

void Solver::SetBoundary(FluidGrid const& _grid, Boundary _b, std::vector<float>& _x)
{
    SetObstacleBoundary(_grid, _b, _x);
    SetOuterBoundary(_grid, _b, _x);
}
