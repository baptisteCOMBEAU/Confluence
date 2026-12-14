#ifndef BAND_DISPATCHER_H_INCLUDED
#define BAND_DISPATCHER_H_INCLUDED

#include <atomic>
#include <cstdint>
#include <exception>
#include <memory>
#include <mutex>
#include <type_traits>
#include <utility>

class ThreadPool;

// Référence non propriétaire vers un appelable void(int, int) : ni allocation, ni copie.
// L'appelable doit vivre jusqu'à la fin de l'appel qui la reçoit (ici, BandDispatcher::Run)
class BandKernel
{
public:
    template <typename F, typename = std::enable_if_t<!std::is_same_v<std::decay_t<F>, BandKernel>>>
    BandKernel(F&& _function) noexcept
        : m_object(const_cast<void*>(static_cast<void const*>(std::addressof(_function))))
        , m_call([](void* _object, int _rowBegin, int _rowEnd) {
            (*static_cast<std::remove_reference_t<F>*>(_object))(_rowBegin, _rowEnd);
        })
    {
    }

    void operator()(int _rowBegin, int _rowEnd) const { m_call(m_object, _rowBegin, _rowEnd); }

private:
    void* m_object;
    void (*m_call)(void*, int, int);
};

class BandDispatcher
{
public:
    using Kernel = BandKernel;

    // Si _pool = nullptr alors mode séquentiel.
    // Le thread appelant traite lui-même une bande : un pool de T - 1 threads suffit pour T threads de calcul
    BandDispatcher(ThreadPool* _pool, int _bandCount);

    // Non-copyable
    BandDispatcher(BandDispatcher const&) = delete;
    BandDispatcher& operator=(BandDispatcher const&) = delete;

    // Bloque jusqu'au traitement de toutes les bandes.
    // Si un kernel lève une exception, toutes les bandes sont quand même attendues, puis la première est relancée
    void Run(int _rowCount, Kernel _kernel);

    int BandCount() const { return m_bandCount; }

    // Nombre d'appels à Run depuis la création (= nombre de synchronisations)
    std::uint64_t RunCount() const { return m_runCount; }

    // Bornes [begin, end[ de _band sur les lignes [1, _rowCount]
    static void BandRows(int _rowCount, int _bandCount, int _band, int& _rowBegin, int& _rowEnd);

private:
    // Exécute la bande _band du Run en cours ; capture l'exception éventuelle
    void RunBand(int _band) noexcept;

    // Attente active courte puis cession du processeur : une phase dure de quelques µs à quelques ms
    void WaitForBands() const;

    ThreadPool* m_pool;
    int const   m_bandCount;

    // État du Run en cours, publié avant la soumission des tâches (le pool synchronise)
    Kernel const* m_kernel = nullptr;
    int           m_rowCount = 0;

    std::atomic<int> m_remaining{ 0 };

    std::mutex         m_errorMutex;
    std::exception_ptr m_error;

    // Run n'est appelé que depuis le thread principal : pas besoin d'atomique
    std::uint64_t m_runCount = 0;
};

#endif // !BAND_DISPATCHER_H_INCLUDED
