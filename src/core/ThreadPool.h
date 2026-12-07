#ifndef THREAD_POOL_H_INCLUDED
#define THREAD_POOL_H_INCLUDED

#include <cstddef>
#include <functional>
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

private:
    void WorkerLoop();

    SafeQueue<Task> m_tasks;
    std::vector<std::thread> m_workers;
};

#endif // !THREAD_POOL_H_INCLUDED