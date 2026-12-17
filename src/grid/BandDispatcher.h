#ifndef BAND_DISPATCHER_H_INCLUDED
#define BAND_DISPATCHER_H_INCLUDED

#include <atomic>
#include <cstdint>
#include <exception>
#include <functional>
#include <mutex>

class ThreadPool;

class BandDispatcher
{
public:
    // Traite les lignes [rowBegin, rowEnd[ d'une bande
    using Kernel = std::function<void(int _rowBegin, int _rowEnd)>;

    // Si _pool = nullptr alors mode séquentiel
    BandDispatcher(ThreadPool* _pool, int _bandCount);

    // Non-copyable
    BandDispatcher(BandDispatcher const&) = delete;
    BandDispatcher& operator=(BandDispatcher const&) = delete;

    // Bloque jusqu'au traitement de toutes les bandes
    void Run(int _rowCount, Kernel const& _kernel);

    int BandCount() const { return m_bandCount; }

    // Nombre d'appels à Run depuis la création (= nombre de synchronisations)
    std::uint64_t RunCount() const { return m_runCount; }

    // Bornes [begin, end[ de _band sur les lignes [1, _rowCount]
    static void BandRows(int _rowCount, int _bandCount, int _band, int& _rowBegin, int& _rowEnd);

private:
    // Exécute la bande _band du Run en cours
    void RunBand(int _band) noexcept;

    // Attend la fin des bandes confiées au pool : attente active, puis en cédant le processeur
    void WaitForBands() const;

    ThreadPool* m_pool;
    int const m_bandCount;

    // État du Run en cours
    Kernel const* m_kernel = nullptr;
    int m_rowCount = 0;

    std::atomic<int> m_remaining{ 0 };

    std::mutex m_errorMutex;
    std::exception_ptr m_error;

    // Run n'est appelé que depuis le thread principal 
    std::uint64_t m_runCount = 0;
};

#endif // !BAND_DISPATCHER_H_INCLUDED
