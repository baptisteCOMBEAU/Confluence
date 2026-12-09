#include "core/ThreadPool.hpp"

#include <algorithm>
#include <utility>

namespace
{
    std::size_t ResolveThreadCount(std::size_t _requested)
    {
        if (_requested != 0)
            return _requested;

        return std::max<std::size_t>(1, std::thread::hardware_concurrency());
    }
}

ThreadPool::ThreadPool(std::size_t _threadCount)
{
    std::size_t const count = ResolveThreadCount(_threadCount);
    m_workers.reserve(count);

    for (std::size_t i = 0; i < count; ++i)
        m_workers.emplace_back([this] { WorkerLoop(); });
}

ThreadPool::~ThreadPool()
{
    Shutdown();
}

bool ThreadPool::Submit(Task _task)
{
    if (!_task)
        return false;

    return m_tasks.Push(std::move(_task));
}

void ThreadPool::Shutdown()
{
    m_tasks.Close();

    for (std::thread& worker : m_workers)
    {
        if (worker.joinable())
            worker.join();
    }
}

void ThreadPool::WorkerLoop()
{
    while (std::optional<Task> task = m_tasks.WaitPop())
    {
        (*task)();
    }
}
