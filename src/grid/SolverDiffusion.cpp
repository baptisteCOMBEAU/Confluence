// Diffusion implicite de la vitesse et des colorants

#include "grid/Solver.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#include "grid/BandDispatcher.h"

namespace
{
    // La diffusion ne traite pas les faces de sortie : elles gardent leur valeur d'avant
    void KeepOutflowFaces(FluidGrid const& _grid, Boundary _b, std::vector<float>& _x, std::vector<float> const& _x0)
    {
        if (_b != Boundary::VelocityX || !_grid.IsOpen())
            return;

        int const n = _grid.CellsPerSide();
        for (int j = 1; j <= n; ++j)
            _x[_grid.Index(n + 1, j)] = _x0[_grid.Index(n + 1, j)];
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
}

void Solver::Diffuse(FluidGrid& _grid, SolverParams const& _params, Boundary _b, std::vector<float>& _x,
                     std::vector<float> const& _x0, float _coefficient, float _dt)
{
    float const n = static_cast<float>(_grid.CellsPerSide());
    float const a = _dt * _coefficient * n * n;

    LinearSolve(_grid, _params, _b, _x, _x0, a, 1.0f + 4.0f * a);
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
