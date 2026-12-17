#include <atomic>
#include <barrier>
#include <chrono>
#include <cstdio>
#include <numeric>
#include <thread>
#include <vector>

#include "core/SafeQueue.h"
#include "core/ThreadPool.hpp"

namespace
{
int g_failures = 0;

#define CHECK(cond)                                                                    \
    do                                                                                 \
    {                                                                                  \
        if (!(cond))                                                                   \
        {                                                                              \
            std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
            ++g_failures;                                                              \
        }                                                                              \
    } while (false)

void Run(char const* _name, void (*_test)())
{
    int const before = g_failures;
    _test();
    std::printf("[%s] %s\n", g_failures == before ? " OK " : "FAIL", _name);
}

void SafeQueue_PreservesFifoOrder()
{
    SafeQueue<int> queue;
    for (int i = 0; i < 5; ++i)
        CHECK(queue.Push(i));
    for (int i = 0; i < 5; ++i)
        CHECK(queue.TryPop() == i);
    CHECK(!queue.TryPop().has_value());
}

void SafeQueue_RejectsPushAfterClose()
{
    SafeQueue<int> queue;
    queue.Close();
    CHECK(queue.IsClosed());
    CHECK(!queue.Push(1));
    CHECK(!queue.WaitPop().has_value());
}

void SafeQueue_DrainsRemainingItemsAfterClose()
{
    SafeQueue<int> queue;
    queue.Push(1);
    queue.Push(2);
    queue.Close();
    CHECK(queue.WaitPop() == 1);
    CHECK(queue.WaitPop() == 2);
    CHECK(!queue.WaitPop().has_value());
}

void SafeQueue_CloseWakesAllBlockedConsumers()
{
    constexpr int kConsumers = 8;
    SafeQueue<int>   queue;
    std::atomic<int> woken{ 0 };
    std::vector<std::thread> consumers;
    for (int i = 0; i < kConsumers; ++i)
        consumers.emplace_back([&] {
            if (!queue.WaitPop().has_value())
                ++woken;
        });

    std::this_thread::sleep_for(std::chrono::milliseconds(50)); // let them block
    queue.Close();
    for (std::thread& t : consumers)
        t.join();
    CHECK(woken == kConsumers);
}

void SafeQueue_StressManyProducersManyConsumers()
{
    constexpr int kProducers = 4;
    constexpr int kConsumers = 4;
    constexpr int kPerProducer = 50'000;

    SafeQueue<int>         queue;
    std::atomic<long long> sum{ 0 };
    std::atomic<int>       count{ 0 };

    std::vector<std::thread> consumers;
    for (int c = 0; c < kConsumers; ++c)
        consumers.emplace_back([&] {
            while (std::optional<int> v = queue.WaitPop())
            {
                sum += *v;
                ++count;
            }
        });

    std::vector<std::thread> producers;
    for (int p = 0; p < kProducers; ++p)
        producers.emplace_back([&] {
            for (int i = 1; i <= kPerProducer; ++i)
                queue.Push(i);
        });

    for (std::thread& t : producers)
        t.join();
    queue.Close();
    for (std::thread& t : consumers)
        t.join();

    long long const expectedSum = kProducers * (static_cast<long long>(kPerProducer) * (kPerProducer + 1) / 2);
    CHECK(count == kProducers * kPerProducer);
    CHECK(sum == expectedSum);
}


void ThreadPool_DefaultUsesAtLeastOneThread()
{
    ThreadPool pool;
    CHECK(pool.ThreadCount() >= 1);
}

void ThreadPool_RunsEveryTaskBeforeShutdownReturns()
{
    constexpr int kTasks = 10'000;
    std::atomic<int> done{ 0 };
    {
        ThreadPool pool(4);
        CHECK(pool.ThreadCount() == 4);
        for (int i = 0; i < kTasks; ++i)
            CHECK(pool.Submit([&] { ++done; }));
    } // destructor: close + drain + join
    CHECK(done == kTasks);
}

void ThreadPool_RejectsTasksAfterShutdown()
{
    ThreadPool pool(2);
    pool.Shutdown();
    pool.Shutdown(); // idempotent
    CHECK(!pool.Submit([] {}));
    CHECK(!pool.Submit(nullptr));
}

// Solver pattern: K bands > N workers, each phase synchronised by a reusable std::barrier.
void ThreadPool_BarrierDispatchMoreBandsThanThreads()
{
    constexpr int kThreads = 2;
    constexpr int kBands   = 8;
    constexpr int kPhases  = 100;

    ThreadPool       pool(kThreads);
    std::barrier     phaseDone(kBands + 1);
    std::vector<int> bands(kBands, 0);

    for (int phase = 0; phase < kPhases; ++phase)
    {
        for (int b = 0; b < kBands; ++b)
            pool.Submit([&, b] {
                ++bands[b]; // each task writes only its own band
                (void)phaseDone.arrive();
            });
        phaseDone.arrive_and_wait();

        // After the barrier every band has completed exactly `phase + 1` steps.
        for (int value : bands)
            CHECK(value == phase + 1);
    }
    CHECK(std::accumulate(bands.begin(), bands.end(), 0) == kBands * kPhases);
}

// Resizing must join the old workers (no std::terminate), keep pending work, and leave the pool usable.
void ThreadPool_SetThreadLimitResizesAndStaysUsable()
{
    ThreadPool pool(2);
    std::atomic<int> ran{0};
    for (int i = 0; i < 100; ++i)
        pool.Submit([&] { ++ran; });

    pool.SetThreadLimit(4);
    CHECK(ran == 100); // pending tasks drained before the old workers were joined
    CHECK(pool.ThreadCount() == 4);

    std::vector<int> values(1000, 0);
    pool.ParallelFor(0, values.size(), [&](std::size_t i) { values[i] = 1; });
    CHECK(std::accumulate(values.begin(), values.end(), 0) == 1000);

    pool.SetThreadLimit(1);
    CHECK(pool.ThreadCount() == 1);
    CHECK(pool.Submit([] {}));

    pool.Shutdown();
    pool.SetThreadLimit(3); // reopens a shut-down pool
    CHECK(pool.ThreadCount() == 3);
    CHECK(pool.Submit([] {}));
}

// After Shutdown there are no workers: ParallelFor must run inline, not divide by zero or hang.
void ThreadPool_ParallelForAfterShutdownRunsInline()
{
    ThreadPool pool(2);
    pool.Shutdown();
    int sum = 0;
    pool.ParallelFor(0, 10, [&](std::size_t i) { sum += static_cast<int>(i); });
    CHECK(sum == 45);
}
} // namespace

int main()
{
    Run("SafeQueue preserves FIFO order", SafeQueue_PreservesFifoOrder);
    Run("SafeQueue rejects push after close", SafeQueue_RejectsPushAfterClose);
    Run("SafeQueue drains remaining items after close", SafeQueue_DrainsRemainingItemsAfterClose);
    Run("SafeQueue close() wakes all blocked consumers", SafeQueue_CloseWakesAllBlockedConsumers);
    Run("SafeQueue stress 4 producers / 4 consumers", SafeQueue_StressManyProducersManyConsumers);
    Run("ThreadPool default uses at least one thread", ThreadPool_DefaultUsesAtLeastOneThread);
    Run("ThreadPool runs every task before shutdown returns", ThreadPool_RunsEveryTaskBeforeShutdownReturns);
    Run("ThreadPool rejects tasks after shutdown", ThreadPool_RejectsTasksAfterShutdown);
    Run("ThreadPool SetThreadLimit resizes and stays usable", ThreadPool_SetThreadLimitResizesAndStaysUsable);
    Run("ThreadPool ParallelFor after shutdown runs inline", ThreadPool_ParallelForAfterShutdownRunsInline);
    Run("ThreadPool + std::barrier, 8 bands on 2 threads", ThreadPool_BarrierDispatchMoreBandsThanThreads);

    std::printf("\n%d failure(s)\n", g_failures);
    return g_failures == 0 ? 0 : 1;
}
