#ifndef BAND_DISPATCHER_H_INCLUDED
#define BAND_DISPATCHER_H_INCLUDED

#include <functional>

#include "core/Barrier.h"

class ThreadPool;

class BandDispatcher
{
public:
    using Kernel = std::function<void(int _rowBegin, int _rowEnd)>;

    // _pool peut être nullptr (mode séquentiel)
    BandDispatcher(ThreadPool* _pool, int _bandCount);

    // Non-copyable
    BandDispatcher(BandDispatcher const&) = delete;
    BandDispatcher& operator=(BandDispatcher const&) = delete;

    // Bloque jusqu'au traitement de toutes les bandes
    void Run(int _rowCount, Kernel const& _kernel);

    int BandCount() const { return m_bandCount; }
    bool IsParallel() const { return m_pool != nullptr; }

    // Bornes [begin, end[ de _band sur les lignes [1, _rowCount]
    static void BandRows(int _rowCount, int _bandCount, int _band, int& _rowBegin, int& _rowEnd);

private:
    ThreadPool* m_pool;
    int const   m_bandCount;
    Barrier     m_phaseDone;
};

#endif // !BAND_DISPATCHER_H_INCLUDED
