// SPDX-License-Identifier: BSD-2-Clause-Patent
// Who finishes the Metal driver's command buffers: each once, in order, and no waiter held up by another's handler.
#include "../../userland/metal/driver/Retirement.h"

#include <atomic>
#include <cstdio>
#include <functional>
#include <memory>
#include <random>
#include <thread>
#include <unistd.h>

namespace {

struct Gpu {
    std::mutex lock;
    std::condition_variable moved;
    uint64_t value = 0, submitted = 0;
    bool gone = false;

    void reach(uint64_t to) {
        { std::lock_guard held(lock); value = to; }
        moved.notify_all();
    }
    void lose() {
        { std::lock_guard held(lock); gone = true; }
        moved.notify_all();
    }
};

struct Timeline {
    Gpu *gpu;
    uint64_t completed() const { std::lock_guard held(gpu->lock); return gpu->value; }
    bool lost() const { std::lock_guard held(gpu->lock); return gpu->gone; }
    void wait(uint64_t value) const {
        std::unique_lock held(gpu->lock);
        gpu->moved.wait(held, [&] { return gpu->value >= value || gpu->gone; });
    }
};

struct Work {
    uint64_t value = 0;
    std::function<void()> handler;
    void finish(const Timeline &) { handler(); }
};

int failures;
void expect(const char *what, bool right) {
    if (right) return;
    failures++;
    fprintf(stderr, "%s: no\n", what);
}

// A queue and the work it has finished.
struct Queue {
    Gpu gpu;
    Retirement<Timeline, Work> retirement{Timeline{&gpu}};
    std::vector<int> finished;
    std::thread own;

    void submit(int name, std::function<void()> handler = [] {}) {
        retirement.push({{++gpu.submitted, [this, name, handler] { finished.push_back(name); handler(); }}});
    }
    void refuse(int name) { retirement.push({{0, [this, name] { finished.push_back(name); }}}); }
    void start() {
        own = std::thread([this] { retirement.run(); });
    }
    void stop() {
        retirement.stop();
        own.join();
    }
};

void aWaiterFinishesUpToWhatItWaitsFor() {
    Queue queue;
    for (int name = 1; name <= 3; name++) queue.submit(name);
    queue.gpu.reach(3);
    queue.retirement.wait(2);
    expect("a waiter finishes what came before and its own", queue.finished == std::vector{1, 2});
    queue.retirement.finishDone();
    expect("the rest is finished after it", queue.finished == std::vector{1, 2, 3});
}

void aHandlerWaitsForLaterWork() {
    Queue queue;
    bool finishedWhenItReturned = false;
    queue.submit(1, [&] {
        queue.retirement.wait(2);
        finishedWhenItReturned = queue.finished == std::vector{1, 2};
    });
    queue.submit(2);
    queue.gpu.reach(2);
    queue.start();
    queue.retirement.wait(2);
    queue.stop();
    expect("work that a handler waited for", finishedWhenItReturned);
}

// A client that holds a lock may wait for work whose handlers ran, while the handler of later work wants that lock.
void aWaiterIsNotHeldUpByALaterHandler() {
    Queue queue;
    std::mutex clients;
    std::atomic<bool> running = false;
    queue.submit(1);
    queue.submit(2, [&] { running = true; std::lock_guard wanted(clients); });
    {
        std::lock_guard held(clients);
        queue.start();
        queue.gpu.reach(2);
        while (!running) std::this_thread::yield();
        queue.retirement.wait(1);
    }
    queue.stop();
    expect("both are finished", queue.finished == std::vector{1, 2});
}

void workTheGpuNeverSaw() {
    Queue queue;
    queue.submit(1);
    queue.refuse(2);
    queue.retirement.finishDone();
    expect("it waits for its turn", queue.finished.empty());
    queue.gpu.reach(1);
    queue.retirement.wait(1);
    expect("which comes with the work before it", queue.finished == std::vector{1, 2});
}

void nobodyWaits() {
    Queue queue;
    std::atomic<int> done = 0;
    for (int name = 1; name <= 3; name++) queue.submit(name, [&] { done++; });
    queue.start();
    for (int name = 1; name <= 3; name++) {
        queue.gpu.reach(uint64_t(name));
        while (done < name) std::this_thread::yield();
    }
    queue.gpu.reach(5);                                // before the queue is told of the work
    for (int name = 4; name <= 5; name++) {
        queue.submit(name, [&] { done++; });
        while (done < name) std::this_thread::yield();
    }
    queue.stop();
    expect("the queue's thread finishes each as it is done", queue.finished == std::vector{1, 2, 3, 4, 5});
}

void theGpuIsLost() {
    Queue queue;
    std::atomic<int> done = 0;
    for (int name = 1; name <= 3; name++) queue.submit(name, [&] { done++; });
    queue.start();
    queue.gpu.lose();
    while (done < 3) std::this_thread::yield();
    queue.stop();
    expect("everything ends", queue.finished == std::vector{1, 2, 3});
}

void idleQueueStopsWithoutSubmission() {
    Queue queue;
    queue.start();
    usleep(5000);
    queue.stop();
    expect("an idle queue stops without submitting", queue.gpu.submitted == 0 && queue.finished.empty());
}

void stopAfterCompletedWorkNeedsNoExtraSubmission() {
    Queue queue;
    std::atomic<int> done = 0;
    queue.start();
    queue.submit(1, [&] { done++; });
    queue.gpu.reach(1);
    while (done < 1) std::this_thread::yield();
    usleep(5000);
    queue.stop();
    expect("stopping after completed work needs no synthetic submission", queue.gpu.submitted == 1 && queue.finished == std::vector{1});
}

void whatUsesSomething() {
    Queue queue;
    for (int name = 1; name <= 3; name++) queue.submit(name);
    expect("the newest", queue.retirement.newest([](const Work &work) { return work.value < 3; }) == 2);
    expect("none", queue.retirement.newest([](const Work &work) { return work.value > 3; }) == 0);
}

void everythingOnceAndInOrder() {
    constexpr int count = 3000;
    Queue queue;
    std::atomic<int> submitted = 0;
    queue.start();
    std::vector<std::thread> threads;
    threads.emplace_back([&] { for (int name = 1; name <= count; name++) { submitted = name; queue.submit(name); } });
    threads.emplace_back([&] { for (int at = 0; at < count;) if (submitted > at) queue.gpu.reach(++at); });
    for (unsigned waiter = 0; waiter < 3; waiter++)
        threads.emplace_back([&, waiter] {
            std::mt19937 random(waiter);
            for (int at = 0; at < count;) queue.retirement.wait(at = std::min(count, at + 1 + int(random() % 40)));
        });
    for (std::thread &thread : threads) thread.join();
    queue.stop();
    expect("all of it", queue.finished.size() == size_t(count));
    for (int i = 0; i < int(queue.finished.size()); i++)
        if (queue.finished[size_t(i)] != i + 1) return expect("in the order of submission", false);
}

}  // namespace

int main() {
    alarm(60);                                         // a deadlock is a failure
    aWaiterFinishesUpToWhatItWaitsFor();
    aHandlerWaitsForLaterWork();
    aWaiterIsNotHeldUpByALaterHandler();
    workTheGpuNeverSaw();
    nobodyWaits();
    theGpuIsLost();
    idleQueueStopsWithoutSubmission();
    stopAfterCompletedWorkNeedsNoExtraSubmission();
    whatUsesSomething();
    for (int i = 0; i < 20; i++) everythingOnceAndInOrder();
    return failures != 0;
}
