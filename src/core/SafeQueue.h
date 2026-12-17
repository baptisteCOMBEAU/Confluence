#ifndef SAFE_QUEUE_H_INCLUDED
#define SAFE_QUEUE_H_INCLUDED

#include <condition_variable>
#include <deque>
#include <mutex>
#include <optional>
#include <utility>

template <typename T>
class SafeQueue
{
public:
    SafeQueue() = default;

    // Non-copyable
    SafeQueue(SafeQueue const&) = delete;
    SafeQueue& operator=(SafeQueue const&) = delete;

    bool Push(T _value)
    {
        {
            std::lock_guard lock(m_mutex);

            if (m_closed)
                return false;

            m_items.push_back(std::move(_value));
        }
        m_notEmpty.notify_one();

        return true;
    }

    std::optional<T> WaitPop()
    {
        std::unique_lock lock(m_mutex);

        m_notEmpty.wait(lock, [this] { return m_closed || !m_items.empty(); });

        return PopFrontLocked();
    }

    std::optional<T> TryPop()
    {
        std::lock_guard lock(m_mutex);
        return PopFrontLocked();
    }

    void Close()
    {
        {
            std::lock_guard lock(m_mutex);
            m_closed = true;
        }

        m_notEmpty.notify_all();
    }

    // Accepts pushes again after Close(). Only call once no consumer is waiting on the queue
    void Reopen()
    {
        std::lock_guard lock(m_mutex);
        m_closed = false;
    }

    bool IsClosed() const
    {
        std::lock_guard lock(m_mutex);
        return m_closed;
    }

private:
    std::optional<T> PopFrontLocked()
    {
        if (m_items.empty())
            return std::nullopt;

        std::optional<T> front(std::move(m_items.front()));
        m_items.pop_front();

        return front;
    }

    mutable std::mutex      m_mutex;
    std::condition_variable m_notEmpty;
    std::deque<T>           m_items;
    bool                    m_closed = false;
};

#endif // !SAFE_QUEUE_H_INCLUDED