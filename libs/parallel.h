// parallel.h - runs independent work items across the CPU cores.

#ifndef PULSEMDL_PARALLEL_H
#define PULSEMDL_PARALLEL_H

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <exception>
#include <mutex>
#include <thread>
#include <vector>

#include "perf.h"

namespace pulse {

// Calls fn(i) for every i below count and returns once all are done. Items must not write to
// anything another item reads. The first exception skips the items left and is rethrown here.
template <typename Fn>
void ParallelFor(std::size_t count, Fn&& fn) {
    const std::size_t workers =
        std::min<std::size_t>(count, std::max(1u, std::thread::hardware_concurrency()));
    if (workers <= 1) {
        for (std::size_t i = 0; i < count; ++i) fn(i);
        return;
    }

    std::atomic<std::size_t> next{0};
    std::mutex failureMutex;
    std::exception_ptr failure;
    auto run = [&] {
        try {
            for (std::size_t i = next++; i < count; i = next++) fn(i);
        } catch (...) {
            std::lock_guard<std::mutex> lock(failureMutex);
            if (!failure) failure = std::current_exception();
            next = count;
        }
    };

    {
        std::vector<std::jthread> pool;
        pool.reserve(workers - 1);
        for (std::size_t w = 1; w < workers; ++w)
            pool.emplace_back([&run] {
                perf::DeferThisThread();
                run();
            });
        run();
    }

    if (failure) std::rethrow_exception(failure);
}

} // namespace pulse

#endif // PULSEMDL_PARALLEL_H
