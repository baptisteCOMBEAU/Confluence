#ifndef THREAD_POOL_H_INCLUDED
#define THREAD_POOL_H_INCLUDED

#include <algorithm>
#include <cstddef>
#include <functional>
#include <latch>
#include <thread>
#include <vector>

#include "core/SafeQueue.h"

class ThreadPool
{
public:
    using Task = std::function<void()>;

    explicit ThreadPool(std::size_t _threadCount = 0);
    ~ThreadPool();

	// Non-copyable
    ThreadPool(ThreadPool const&) = delete;
    ThreadPool& operator=(ThreadPool const&) = delete;

	// Renvoie false si le pool est fermé
    bool Submit(Task _task);

    // Ferme la file d'attente, laisse les travailleurs terminer chaque tâche en attente, puis les joint
    void Shutdown();

    std::size_t ThreadCount() const { return m_workers.size(); }

    template <typename Func>
    void ParallelFor(std::size_t _begin, std::size_t _end, Func&& _func);
    
private:
    void WorkerLoop();

    SafeQueue<Task> m_tasks;
    std::vector<std::thread> m_workers;
};

template <typename Func>
void ThreadPool::ParallelFor(std::size_t _begin, std::size_t _end, Func&& _func)
{
    if (_end <= _begin)
        return;
    
    std::size_t count = _end - _begin;
    std::size_t chunks = std::min(count, ThreadCount());
    std::size_t chunkSize = (count + chunks - 1) / chunks; // round up the chunk size
    
    std::latch done(static_cast<std::ptrdiff_t>(chunks)); // explicit cast to signed equivalent of size_t
    
    for (std::size_t c = 0; c < chunks; ++c)
    {
        std::size_t lo = _begin + c * chunkSize;
        std::size_t hi = std::min(_end, lo + chunkSize);
        
        Submit([lo, hi, &_func, &done]()
        {
           for (std::size_t i = lo; i < hi; ++i) 
               _func(i);
            done.count_down();
        });
    }
    
    done.wait();
}

#endif // !THREAD_POOL_H_INCLUDED
