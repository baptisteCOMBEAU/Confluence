#include "grid/BandDispatcher.h"

#include <stdexcept>

#include "core/ThreadPool.h"

namespace
{
    int ValidateBandCount(int _bandCount)
    {
        if (_bandCount < 1)
            throw std::invalid_argument("BandDispatcher: band count must be >= 1");

        return _bandCount;
    }
}

BandDispatcher::BandDispatcher(ThreadPool* _pool, int _bandCount)
    : m_pool(_pool)
    , m_bandCount(ValidateBandCount(_bandCount))
    , m_phaseDone(static_cast<std::size_t>(_bandCount) + 1)
{
}

void BandDispatcher::BandRows(int _rowCount, int _bandCount, int _band, int& _rowBegin, int& _rowEnd)
{
	long long const rows = _rowCount; // Garde pour éviter un débordement 
    _rowBegin = 1 + static_cast<int>(rows * _band / _bandCount);
    _rowEnd = 1 + static_cast<int>(rows * (_band + 1) / _bandCount);
}

void BandDispatcher::Run(int _rowCount, Kernel const& _kernel)
{
    if (m_pool == nullptr)
    {
        // Sequentielle
        for (int band = 0; band < m_bandCount; ++band)
        {
            int begin = 0;
            int end = 0;

            BandRows(_rowCount, m_bandCount, band, begin, end);

            _kernel(begin, end);
        }
        return;
    }

    // Avec un ThreadPool 
    for (int band = 0; band < m_bandCount; ++band)
    {
        int begin = 0;
        int end = 0;

        BandRows(_rowCount, m_bandCount, band, begin, end);

        auto task = [this, &_kernel, begin, end]
        {
            _kernel(begin, end);
            m_phaseDone.Arrive();
        };

        // Pour éviter un deadlock 
        if (m_pool->Submit(task) == false)
            task();
    }

    m_phaseDone.ArriveAndWait();
}
