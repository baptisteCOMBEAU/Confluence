#include "grid/BandDispatcher.h"

#include <stdexcept>
#include <thread>

#include "core/ThreadPool.h"

#if defined(_M_X64) || defined(_M_IX86) || defined(__x86_64__) || defined(__i386__)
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

    // Indique au cœur qu'on est dans une boucle d'attente (économise l'énergie, libère l'autre hyperthread)
    inline void CpuRelax()
    {
#if defined(_M_X64) || defined(_M_IX86) || defined(__x86_64__) || defined(__i386__)
        _mm_pause();
#endif
    }

    // ~ quelques dizaines de µs d'attente active avant de céder le processeur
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
    for (int spin = 0; m_remaining.load(std::memory_order_acquire) != 0; ++spin)
    {
        if (spin < kSpinsBeforeYield)
            CpuRelax();
        else
            std::this_thread::yield();
    }
}

void BandDispatcher::Run(int _rowCount, Kernel _kernel)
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
        // Parrallèle : les bandes 1..N-1 vont au pool, la bande 0 au thread appelant
        m_remaining.store(m_bandCount - 1, std::memory_order_relaxed);

        for (int band = 1; band < m_bandCount; ++band)
        {
            // Capture de 16 octets : tient dans le petit tampon de std::function, pas d'allocation
            auto task = [this, band]
            {
                RunBand(band);
                m_remaining.fetch_sub(1, std::memory_order_release);
            };

            // Pour éviter un deadlock !!!
            if (m_pool->Submit(task) == false)
                task();
        }

        RunBand(0);

        // Même en cas d'exception : les tâches référencent _kernel, qui vit sur notre pile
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
