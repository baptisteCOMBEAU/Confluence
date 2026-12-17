// Projection : divergence, pression (Poisson) puis soustraction du gradient

#include "grid/Solver.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <utility>
#include <vector>

#include "grid/BandDispatcher.h"

namespace
{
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

    // Lit p, écrit scratch, puis les échange
    void JacobiPass(BandDispatcher& _dispatcher, FluidGrid& _grid)
    {
        int const n = _grid.CellsPerSide();
        std::size_t const stride = static_cast<std::size_t>(_grid.Stride());
        bool const obstacles = HasObstacles(_grid);
        std::uint8_t const* solid = _grid.SolidMask().data();
        float const* rhs = _grid.div.data();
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

    // Une couleur du rouge-noir, en place : ne lit que l'autre couleur
    void RedBlackPass(BandDispatcher& _dispatcher, FluidGrid& _grid, int _color, float _omega)
    {
        int const n = _grid.CellsPerSide();
        std::size_t const stride = static_cast<std::size_t>(_grid.Stride());
        bool const obstacles = HasObstacles(_grid);
        std::uint8_t const* solid = _grid.SolidMask().data();
        float const* rhs = _grid.div.data();
        float* p = _grid.p.data();

        _dispatcher.Run(n, [&](int _rowBegin, int _rowEnd) {
            // Valeurs Neumann calculées avant la boucle principale, qui écrase p aux cellules de bord :
            // elles ne lisent que l'autre couleur, inchangée pendant cette passe
            thread_local std::vector<float> boundaryValues;
            if (obstacles)
            {
                std::vector<std::size_t> const& rowStart = _grid.FluidBoundaryRowStart();
                boundaryValues.resize(rowStart[static_cast<std::size_t>(_rowEnd)] - rowStart[static_cast<std::size_t>(_rowBegin)]);

                ForEachFluidBoundaryCell(_grid, _rowBegin, _rowEnd, [&, k = std::size_t(0)](std::size_t _idx, int _j) mutable {
                    if (IsColor(_grid, _idx, _j, _color))
                        boundaryValues[k] = OverRelax(p[_idx], RelaxPressureNeumann(p, rhs, solid, _idx, stride), _omega);
                    ++k;
                });
            }

            for (int j = _rowBegin; j < _rowEnd; ++j)
            {
                // Première colonne de la couleur sur cette ligne
                int const firstColumn = 1 + ((j + _color + 1) & 1);

                for (int i = firstColumn; i <= n; i += 2)
                {
                    std::size_t const idx = _grid.Index(i, j);
                    p[idx] = OverRelax(p[idx], RelaxPressure(p, rhs, idx, stride), _omega);
                }
            }

            if (obstacles)
            {
                ForEachFluidBoundaryCell(_grid, _rowBegin, _rowEnd, [&, k = std::size_t(0)](std::size_t _idx, int _j) mutable {
                    if (IsColor(_grid, _idx, _j, _color))
                        p[_idx] = boundaryValues[k];
                    ++k;
                });
            }
        });
    }

    // Poisson, en repartant de la pression du pas précédent (départ à chaud)
    void SolvePressure(BandDispatcher& _dispatcher, FluidGrid& _grid, SolverParams const& _params)
    {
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
                JacobiPass(_dispatcher, _grid);
            }
            else
            {
                for (int color = 0; color < 2; ++color)
                    RedBlackPass(_dispatcher, _grid, color, omega);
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

void Solver::ProjectVelocity(FluidGrid& _grid, SolverParams const& _params)
{
    ComputeDivergence(m_dispatcher, _grid);
    SolvePressure(m_dispatcher, _grid, _params);
    SubtractPressureGradient(m_dispatcher, _grid);

    SetBoundary(_grid, Boundary::VelocityX, _grid.u);
    SetBoundary(_grid, Boundary::VelocityY, _grid.v);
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
