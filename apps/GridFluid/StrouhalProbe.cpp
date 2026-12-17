#include "StrouhalProbe.h"

#include <cstddef>

#include "Scenes.h"

void StrouhalProbe::Sample(FluidGrid const& _grid, float _dt)
{
    float const speed = _grid.GetWindTunnel().inflowSpeed;
    int const   cells = static_cast<int>(_grid.ObstacleCells().size());

    // Autre vitesse ou autres obstacles : les périodes déjà mesurées ne valent plus rien
    if (speed != m_speed || cells != m_obstacleCells)
    {
        Reset();
        m_speed = speed;
        m_obstacleCells = cells;
    }

    int const   n = _grid.CellsPerSide();
    float const v = _grid.CellVelocity(_grid.Index(static_cast<int>(kProbeX * static_cast<float>(n)) + 1, n / 2)).y;
    m_time += _dt;

    // Le seuil évite de compter le bruit autour de zéro comme des tourbillons
    if (v < -0.05f * speed)
        m_armed = true;

    if (m_armed && m_previous < 0.0f && v >= 0.0f)
    {
        // Instant du passage par zéro, interpolé entre les deux pas
        m_crossings.push_back(m_time - static_cast<double>(_dt * v / (v - m_previous)));
        if (m_crossings.size() > static_cast<std::size_t>(kPeriods) + 1)
            m_crossings.erase(m_crossings.begin());
        m_armed = false;
    }
    m_previous = v;

    // Plus d'oscillation depuis longtemps (St < 0.05) : la mesure est périmée
    if (!m_crossings.empty() && (m_time - m_crossings.back()) * static_cast<double>(speed) > static_cast<double>(20.0f * kDiskDiameter))
        m_crossings.clear();
}

float StrouhalProbe::Strouhal() const
{
    if (Periods() < kPeriods)
        return 0.0f;

    double const period = (m_crossings.back() - m_crossings.front()) / static_cast<double>(kPeriods);
    return static_cast<float>(static_cast<double>(kDiskDiameter) / (period * static_cast<double>(m_speed)));
}
