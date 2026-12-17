#ifndef SIMULATION_CONTEXT_H_INCLUDED
#define SIMULATION_CONTEXT_H_INCLUDED

#include <memory>

#include "AppConfig.h"
#include "core/ThreadPool.hpp"
#include "grid/BandDispatcher.h"
#include "grid/Solver.h"

// Possède le pool, le dispatcher et le solveur
class SimulationContext
{
public:
    explicit SimulationContext(Config const& _config) { Rebuild(_config); }

    void Rebuild(Config const& _config);

    // false : les réglages de parallélisme ont changé, Rebuild est nécessaire
    bool Matches(Config const& _config) const;

    Solver& GetSolver() { return *m_solver; }

private:
    // Déclarés dans l'ordre des dépendances : détruits solveur, puis dispatcher, puis pool
    std::unique_ptr<ThreadPool>     m_pool;
    std::unique_ptr<BandDispatcher> m_dispatcher;
    std::unique_ptr<Solver>         m_solver;

    bool m_parallel = false;
    int  m_threads = 0;
    int  m_bands = 0;
};

#endif // !SIMULATION_CONTEXT_H_INCLUDED
