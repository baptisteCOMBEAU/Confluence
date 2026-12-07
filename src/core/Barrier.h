#ifndef BARRIER_H_INCLUDED
#define BARRIER_H_INCLUDED

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>

class Barrier
{
public:
    explicit Barrier(std::size_t _expected);

    // Non-copyable
    Barrier(Barrier const&) = delete;
    Barrier& operator=(Barrier const&) = delete;

    // Signale une arrivée sans attendre.
    void Arrive();

    // Signale une arrivée puis bloque jusqu'à la fin de la phase en cours.
    void ArriveAndWait();

private:
    // Appelant doit tenir m_mutex. Renvoie true si cette arrivée termine la phase.
    bool ArriveLocked();

    std::mutex              m_mutex;
    std::condition_variable m_phaseDone;
    std::size_t const       m_expected;
    std::size_t             m_remaining;
    std::uint64_t           m_generation = 0;
};

#endif // !BARRIER_H_INCLUDED
