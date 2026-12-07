#include "core/Barrier.h"

#include <stdexcept>

Barrier::Barrier(std::size_t _expected) : m_expected(_expected) , m_remaining(_expected)
{
    if (_expected == 0)
        throw std::invalid_argument("Barrier: expected count must be > 0");
}

void Barrier::Arrive()
{
    bool phaseCompleted = false;
    {
        std::lock_guard lock(m_mutex);
        phaseCompleted = ArriveLocked();
    }

    if (phaseCompleted)
        m_phaseDone.notify_all();
}

void Barrier::ArriveAndWait()
{
    std::unique_lock lock(m_mutex);

    std::uint64_t const generation = m_generation;

    if (ArriveLocked())
    {
        lock.unlock();
        m_phaseDone.notify_all();
        return;
    }

    // La génération change seulement quand la phase se termine
    m_phaseDone.wait(lock, [this, generation] { return m_generation != generation; });
}

bool Barrier::ArriveLocked()
{
    if (--m_remaining != 0)
        return false;

    // Dernière arrivée = reset
    m_remaining = m_expected;
    ++m_generation;

    return true;
}
