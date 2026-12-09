/**
 * @file thread_pool.hpp
 * @brief thread pool
 * @author DeepRobotics
 * @version 1.0
 * @date 2026-01-07
 *
 * @copyright Copyright (c) 2025  DeepRobotics
 *
 */
#pragma once
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <memory>
#include <mutex>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

class ThreadPool {
public:
    ThreadPool(size_t numThreads) : stop(false) {
        for (size_t i = 0; i < numThreads; ++i) {
            workers.emplace_back([this]() {
                while (true) {
                    std::unique_ptr<TaskBase> task;
                    {
                        std::unique_lock<std::mutex> lock(this->queueMutex);
                        this->condition.wait(lock, [this] { return this->stop || this->head < this->tasks.size(); });
                        if (this->stop && this->head >= this->tasks.size()) return;
                        task = std::move(this->tasks[this->head]);
                        ++this->head;
                        if (this->head == this->tasks.size()) {
                            this->tasks.clear();
                            this->head = 0;
                        } else if (this->head >= 64 && this->head * 2 >= this->tasks.size()) {
                            this->tasks.erase(this->tasks.begin(), this->tasks.begin() + static_cast<std::ptrdiff_t>(this->head));
                            this->head = 0;
                        }
                    }
                    task->run();
                }
            });
        }
    }

    ~ThreadPool() {
        {
            std::unique_lock<std::mutex> lock(queueMutex);
            stop = true;
        }
        condition.notify_all();
        for (std::thread& worker : workers) worker.join();
    }

    template <typename F>
    void enqueue(F&& task) {
        auto queuedTask = std::make_unique<TaskModel<typename std::decay<F>::type>>(std::forward<F>(task));
        {
            std::unique_lock<std::mutex> lock(queueMutex);
            tasks.push_back(std::move(queuedTask));
        }
        condition.notify_one();
    }

private:
    struct TaskBase {
        virtual ~TaskBase() = default;
        virtual void run() = 0;
    };

    template <typename F>
    struct TaskModel final : TaskBase {
        F func;
        template <typename G>
        explicit TaskModel(G&& fn) : func(std::forward<G>(fn)) {}
        void run() override { func(); }
    };

    std::vector<std::thread> workers;
    std::vector<std::unique_ptr<TaskBase>> tasks;
    size_t head = 0;

    std::mutex queueMutex;
    std::condition_variable condition;
    std::atomic<bool> stop;
};
