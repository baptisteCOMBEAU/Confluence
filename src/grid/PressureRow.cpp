// Compilé avec AVX sur x86 (voir CMakeLists.txt), ce qui définit __AVX__

#include "grid/PressureRow.h"

#ifdef __AVX__
    #include <immintrin.h>
#endif

void RelaxPressureRowScalar(float* _p, float const* _rhs, std::size_t _stride, int _firstColumn, int _lastColumn, float _omega)
{
    for (int i = _firstColumn; i <= _lastColumn; i += 2)
    {
        std::size_t const idx = static_cast<std::size_t>(i);
        _p[idx] = OverRelax(_p[idx], RelaxPressure(_p, _rhs, idx, _stride), _omega);
    }
}

#ifdef __AVX__

void RelaxPressureRow(float* _p, float const* _rhs, std::size_t _stride, int _firstColumn, int _lastColumn, float _omega)
{
    constexpr int kWidth = 8;              // float par registre
    constexpr int kColorMask = 0b01010101; // une colonne sur deux, à partir de la première

    __m256 const quarter = _mm256_set1_ps(0.25f);
    __m256 const omega = _mm256_set1_ps(_omega);
    __m256 const keep = _mm256_set1_ps(1.0f - _omega);

    // Voisines de droite de l'itération précédente ; au départ, seule compte la colonne à gauche de _firstColumn
    __m256 previousRight = _mm256_set1_ps(_p[_firstColumn - 1]);

    int i = _firstColumn;
    for (; i + kWidth - 1 <= _lastColumn; i += kWidth)
    {
        float* const cell = _p + i;

        // Voisines de gauche = voisines de droite décalées de 2 colonnes. Les relire avec loadu(cell - 1) serait
        // deux fois plus lent que le scalaire : ce bloc chevauche celui que l'itération précédente vient d'écrire
        __m256 const right = _mm256_loadu_ps(cell + 1);
        __m256 const middle = _mm256_permute2f128_ps(previousRight, right, 0x21);       // 4 dernières, 4 premières
        __m256 const left = _mm256_shuffle_ps(middle, right, _MM_SHUFFLE(1, 0, 3, 2));
        previousRight = right;

        // Mêmes opérations dans le même ordre que RelaxPressure : l'arrondi est identique
        __m256 sum = _mm256_add_ps(left, right);
        sum = _mm256_add_ps(sum, _mm256_loadu_ps(cell - _stride));
        sum = _mm256_add_ps(sum, _mm256_loadu_ps(cell + _stride));
        __m256 const relaxed = _mm256_mul_ps(_mm256_add_ps(_mm256_loadu_ps(_rhs + i), sum), quarter);

        // OverRelax
        __m256 const old = _mm256_loadu_ps(cell);
        __m256 const next = _mm256_add_ps(_mm256_mul_ps(keep, old), _mm256_mul_ps(omega, relaxed));

        // L'autre couleur garde sa valeur
        _mm256_storeu_ps(cell, _mm256_blend_ps(old, next, kColorMask));
    }

    // Dernières colonnes
    RelaxPressureRowScalar(_p, _rhs, _stride, i, _lastColumn, _omega);
}

#else

void RelaxPressureRow(float* _p, float const* _rhs, std::size_t _stride, int _firstColumn, int _lastColumn, float _omega)
{
    RelaxPressureRowScalar(_p, _rhs, _stride, _firstColumn, _lastColumn, _omega);
}

#endif
