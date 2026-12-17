#include "grid/BandDispatcher.h"

#include <stdexcept>
#include <thread>

#include "core/ThreadPool.hpp"

// Processeur x86 (Intel / AMD), avec MSVC puis GCC / Clang
#if defined(_M_X64) || defined(_M_IX86) || defined(__x86_64__) || defined(__i386__)
    #define CONFLUENCE_X86
    #include <immintrin.h>
#endif

namespace
{
    int ValidateBandCount(int _bandCount)
    {
        if (_bandCount < 1)
            throw std::invalid_argument("BandDispatcher: band count must be >= 1");

        return _bandCount;
    }

    // Indique au cœur qu'on est dans une boucle d'attente
    inline void CpuRelax()
    {
#ifdef CONFLUENCE_X86
        _mm_pause();
#endif
    }

    // Attente active avant de céder le processeur
    constexpr int kSpinsBeforeYield = 4096;
}

BandDispatcher::BandDispatcher(ThreadPool* _pool, int _bandCount)
    : m_pool(_pool)
    , m_bandCount(ValidateBandCount(_bandCount))
{
}

void BandDispatcher::BandRows(int _rowCount, int _bandCount, int _band, int& _rowBegin, int& _rowEnd)
{
	long long const rows = _rowCount; // Garde pour éviter un débordement
    _rowBegin = 1 + static_cast<int>(rows * _band / _bandCount);
    _rowEnd = 1 + static_cast<int>(rows * (_band + 1) / _bandCount);
}

void BandDispatcher::RunBand(int _band) noexcept
{
    int begin = 0;
    int end = 0;
    BandRows(m_rowCount, m_bandCount, _band, begin, end);

    try
    {
        (*m_kernel)(begin, end);
    }
    catch (...)
    {
        std::lock_guard<std::mutex> lock(m_errorMutex);
        if (!m_error)
            m_error = std::current_exception();
    }
}

void BandDispatcher::WaitForBands() const
{
    for (int spin = 0; m_remaining.load() != 0; ++spin)
    {
        if (spin < kSpinsBeforeYield)
            CpuRelax();
        else
            std::this_thread::yield();
    }
}

void BandDispatcher::Run(int _rowCount, Kernel const& _kernel)
{
    ++m_runCount;

    m_kernel = &_kernel;
    m_rowCount = _rowCount;
    m_error = nullptr;

    if (m_pool == nullptr || m_bandCount == 1)
    {
        // Sequentielle
        for (int band = 0; band < m_bandCount; ++band)
            RunBand(band);
    }
    else
    {
        // Parrallèle : les bandes de 1 à N-1 sont répartis dans le pool, la bande 0 est traité par le thread appelant
        m_remaining.store(m_bandCount - 1);

        for (int band = 1; band < m_bandCount; ++band)
        {
            auto task = [this, band]
            {
                RunBand(band);
                m_remaining.fetch_sub(1);
            };

            // Pour éviter un deadlock !!!
            if (m_pool->Submit(task) == false)
                task();
        }

        RunBand(0);

        // _kernel doit rester en vie pour les tâches
        WaitForBands();
    }

    m_kernel = nullptr;

    if (m_error)
    {
        std::exception_ptr error = m_error;
        m_error = nullptr;
        std::rethrow_exception(error);
    }
}
