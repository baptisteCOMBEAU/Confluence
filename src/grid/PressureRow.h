#ifndef PRESSURE_ROW_H_INCLUDED
#define PRESSURE_ROW_H_INCLUDED

#include <cstddef>

// Poisson sans obstacle -> moyenne des 4 voisines
inline float RelaxPressure(float const* _p, float const* _rhs, std::size_t _idx, std::size_t _stride)
{
    float const sum = _p[_idx - 1] + _p[_idx + 1] + _p[_idx - _stride] + _p[_idx + _stride];
    return (_rhs[_idx] + sum) * 0.25f;
}

// (1 − w) × ancienne + w × Gauss-Seidel ; w = 1 rend exactement _relaxed (0 × ancienne = 0)
inline float OverRelax(float _old, float _relaxed, float _omega)
{
    return (1.0f - _omega) * _old + _omega * _relaxed;
}

// Met à jour une cellule sur deux d'une ligne : colonnes _firstColumn, _firstColumn + 2, ... <= _lastColumn
// _p et _rhs pointent sur la colonne 0 de la ligne
void RelaxPressureRowScalar(float* _p, float const* _rhs, std::size_t _stride, int _firstColumn, int _lastColumn, float _omega);

// Même résultat au bit près, 8 colonnes à la fois si AVX est disponible
void RelaxPressureRow(float* _p, float const* _rhs, std::size_t _stride, int _firstColumn, int _lastColumn, float _omega);

#endif // !PRESSURE_ROW_H_INCLUDED
