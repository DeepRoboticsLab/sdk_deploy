/**
 * @file thread_pool.hpp
 * @brief Lightweight POSIX thread pool (zero <functional>/<queue>/<condition_variable>/<thread>)
 * @author DeepRobotics
 * @version 1.0
 * @date 2026-01-07
 *
 * @copyright Copyright (c) 2025  DeepRobotics
 *
 */
#pragma once

#include <cstddef>
#include <pthread.h>
#include <vector>

class ThreadPool {
public:
    struct Task {
        void (*fn)(void*);
        void* arg;
    };

    explicit ThreadPool(size_t numThreads) : stop_(false) {
        pthread_mutex_init(&mutex_, nullptr);
        pthread_cond_init(&cond_, nullptr);
        workers_.reserve(numThreads);
        for (size_t i = 0; i < numThreads; ++i) {
            pthread_t tid{};
            if (pthread_create(&tid, nullptr, &ThreadPool::WorkerEntry, this) == 0) {
                workers_.push_back(tid);
            }
        }
    }

    ~ThreadPool() {
        pthread_mutex_lock(&mutex_);
        stop_ = true;
        pthread_cond_broadcast(&cond_);
        pthread_mutex_unlock(&mutex_);
        for (pthread_t tid : workers_) {
            pthread_join(tid, nullptr);
        }
        pthread_cond_destroy(&cond_);
        pthread_mutex_destroy(&mutex_);
    }

    ThreadPool(const ThreadPool&) = delete;
    ThreadPool& operator=(const ThreadPool&) = delete;

    void enqueue(void (*fn)(void*), void* arg) {
        pthread_mutex_lock(&mutex_);
        tasks_.push_back(Task{fn, arg});
        pthread_cond_signal(&cond_);
        pthread_mutex_unlock(&mutex_);
    }

private:
    static void* WorkerEntry(void* arg) {
        static_cast<ThreadPool*>(arg)->WorkerLoop();
        return nullptr;
    }

    void WorkerLoop() {
        while (true) {
            Task task{nullptr, nullptr};
            pthread_mutex_lock(&mutex_);
            while (!stop_ && head_ >= tasks_.size()) {
                pthread_cond_wait(&cond_, &mutex_);
            }
            if (stop_ && head_ >= tasks_.size()) {
                pthread_mutex_unlock(&mutex_);
                return;
            }
            task = tasks_[head_++];
            if (head_ >= tasks_.size()) {
                tasks_.clear();
                head_ = 0;
            } else if (head_ >= 64) {
                tasks_.erase(tasks_.begin(), tasks_.begin() + static_cast<ptrdiff_t>(head_));
                head_ = 0;
            }
            pthread_mutex_unlock(&mutex_);
            if (task.fn) {
                task.fn(task.arg);
            }
        }
    }

    std::vector<pthread_t> workers_;
    std::vector<Task> tasks_;
    size_t head_ = 0;
    pthread_mutex_t mutex_{};
    pthread_cond_t cond_{};
    bool stop_ = false;
};
