// SPDX-License-Identifier: BSD-2-Clause-Patent
// Finishes the work of a queue in the order it was submitted, whoever finds it done: a thread that waits for some, up to that, or else
// the queue's own thread, which always waits for the next submission. TIMELINE says how far the GPU has come, and WORK is a command
// buffer with the queue's value once it is done; tests/metal/retirement.cpp has its own of both.
#pragma once
#include <algorithm>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <stdint.h>
#include <vector>

template <typename Timeline, typename Work> class Retirement {
public:
    explicit Retirement(const Timeline &timeline) : _timeline(timeline) {}

    // Work of value zero never reached the GPU: it is done as soon as what came before it.
    void push(std::vector<Work> submitted) {
        {
            std::lock_guard lock(_lock);
            for (Work &work : submitted) {
                if (!work.value) work.value = _pushed;
                _pushed = work.value;
                _work.push_back(std::move(work));
            }
        }
        _changed.notify_all();
    }

    // Returns once VALUE is done. Work up to it is finished then, or another thread is about to: one that finishes work now, or the
    // queue's. Waiting for that thread here could be waiting for a handler that waits for the caller.
    void wait(uint64_t value) {
        while (!done(value)) _timeline.wait(value);
        {
            std::unique_lock lock(_lock);
            _changed.wait(lock, [&] { return _pushed >= value; });
        }
        if (std::unique_lock order(_finishing, std::try_to_lock); order) finish(value);
    }

    void finishDone() {
        std::lock_guard order(_finishing);
        finish(UINT64_MAX);
    }

    // The queue's own thread, until stop.
    void run() {
        for (uint64_t next = 1;;) {
            {
                std::unique_lock lock(_lock);
                _changed.wait(lock, [&] { return _stopping || _pushed >= next; });
                if (_stopping) return;
            }
            _timeline.wait(next);
            uint64_t reached;                          // before looking for work: what comes after is for the next round
            {
                std::unique_lock lock(_lock);
                if (_stopping) return;
                reached = std::min(_timeline.completed(), _pushed);
            }
            finishDone();
            next = std::max(next, reached) + 1;
        }
    }
    // Wait for published work before entering the timeline wait, so stopping an idle queue needs no synthetic submission.
    void stop() {
        {
            std::lock_guard lock(_lock);
            _stopping = true;
        }
        _changed.notify_all();
    }

    // The value of the newest unfinished work for which USES(work) is true, or zero.
    template <typename Uses> uint64_t newest(Uses uses) {
        std::lock_guard lock(_lock);
        const auto found = std::find_if(_work.rbegin(), _work.rend(), uses);
        return found == _work.rend() ? 0 : found->value;
    }

private:
    bool done(uint64_t value) const { return _timeline.completed() >= value || _timeline.lost(); }

    void finish(uint64_t last) {
        for (;;) {
            Work work;
            {
                std::lock_guard lock(_lock);
                if (_work.empty() || _work.front().value > last || !done(_work.front().value)) return;
                work = std::move(_work.front());
                _work.pop_front();
            }
            work.finish(_timeline);
        }
    }

    Timeline _timeline;
    std::recursive_mutex _finishing;                   // held while handlers run; one of them may wait for later work
    std::mutex _lock;
    std::condition_variable _changed;
    std::deque<Work> _work;
    uint64_t _pushed = 0;                              // the newest value of any work, finished or not
    bool _stopping = false;
};
