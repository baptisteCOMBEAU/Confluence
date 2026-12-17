#ifndef STROUHAL_PROBE_H_INCLUDED
#define STROUHAL_PROBE_H_INCLUDED

#include <vector>

#include "grid/FluidGrid.h"

class StrouhalProbe
{
public:
    static constexpr int kPeriods = 5; // moyenne glissante

    void Reset() { *this = StrouhalProbe{}; }

    // À appeler après chaque pas de simulation
    void Sample(FluidGrid const& _grid, float _dt);

    int Periods() const { return m_crossings.empty() ? 0 : static_cast<int>(m_crossings.size()) - 1; }

    // 0 tant que la moyenne n'est pas complète
    float Strouhal() const;

private:
    std::vector<double> m_crossings; // en temps simulé
    double m_time = 0.0;
    float  m_previous = 0.0f;
    float  m_speed = 0.0f;
    int    m_obstacleCells = 0;
    bool   m_armed = false;
};

#endif // !STROUHAL_PROBE_H_INCLUDED
