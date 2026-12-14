#pragma once
#include <array>
#include <condition_variable>
#include <exception>
#include <functional>
#include <mutex>
#include <thread>

namespace avm {
// One synchronous group at a time. The caller runs the fourth camera.
// Do not release an input slot or propagate a failure until all readers have finished.
class CameraBatch
{
    std::mutex gate;
    std::condition_variable changed;
    unsigned generation = 0, finished = 0;
    bool stop = false;
    std::exception_ptr error;
    std::function<void(int)> job;
    std::array<std::thread, 3> workers;

    void process(int index)
    {
        try {
            job(index);
        } catch (...) {
            std::lock_guard<std::mutex> lock(gate);
            if (!error)
                error = std::current_exception();
        }
    }

    void work(int i)
    {
        unsigned seen = 0;
        std::unique_lock<std::mutex> lock(gate);
        for (;;) {
            changed.wait(lock, [&] { return stop || seen != generation; });
            if (stop)
                return;
            seen = generation;
            lock.unlock();
            process(i);
            lock.lock();
            if (++finished == workers.size())
                changed.notify_all();
        }
    }

    void shutdown()
    {
        {
            std::lock_guard<std::mutex> lock(gate);
            stop = true;
        }
        changed.notify_all();
        for (auto& w : workers)
            if (w.joinable())
                w.join();
    }

public:
    CameraBatch()
    {
        try {
            for (int i = 0; i < 3; i++)
                workers[i] = std::thread(&CameraBatch::work, this, i);
        } catch (...) {
            shutdown();
            throw;
        }
    }

    ~CameraBatch()
    {
        shutdown();
    }

    void run(std::function<void(int)> f)
    {
        {
            std::lock_guard<std::mutex> lock(gate);
            job = std::move(f);
            finished = 0;
            error = nullptr;
            generation++;
        }
        changed.notify_all();
        process(3);
        std::unique_lock<std::mutex> lock(gate);
        changed.wait(lock, [&] { return finished == workers.size(); });
        job = {};
        if (error)
            std::rethrow_exception(error);
    }
};

} // namespace avm
