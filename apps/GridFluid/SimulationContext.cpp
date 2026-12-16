#include "SimulationContext.h"

#include <cstddef>

namespace
{
    int BandsFor(Config const& _config)
    {
        return _config.parallel ? _config.threads * _config.bandsPerThread : 1;
    }
}

void SimulationContext::Rebuild(Config const& _config)
{
    // Ordre inverse des dépendances : le solveur référence le dispatcher, qui pointe sur le pool
    m_solver.reset();
    m_dispatcher.reset();
    m_pool.reset();

    m_parallel = _config.parallel;
    m_threads = _config.threads;
    m_bands = BandsFor(_config);

    // Le thread principal traite une bande : T threads de calcul = pool de T - 1 + thread principal
    if (m_parallel && m_threads > 1)
        m_pool = std::make_unique<ThreadPool>(static_cast<std::size_t>(m_threads - 1));

    m_dispatcher = std::make_unique<BandDispatcher>(m_pool.get(), m_bands);
    m_solver = std::make_unique<Solver>(*m_dispatcher);
}

bool SimulationContext::Matches(Config const& _config) const
{
    if (m_parallel != _config.parallel)
        return false;

    // En séquentiel, les réglages de threads sont ignorés : pas de reconstruction inutile
    return !m_parallel || (m_threads == _config.threads && m_bands == BandsFor(_config));
}
