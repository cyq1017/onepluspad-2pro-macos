// SPDX-License-Identifier: BSD-2-Clause-Patent
// The one place that decides when the GPU has to wait for itself. A command buffer has a HazardTracker. Its work comes in scopes, whose
// commands Metal lets run at once: a render pass, a dispatch, a copy, or the dispatches of a concurrent encoder up to a barrier. The
// barrier in front of a scope makes it wait for exactly the earlier accesses its own conflict with. Within an encoder that holds for all
// memory; from one encoder to the next only for tracked memory, and fences order the rest. Memory is what a resource is known by;
// tests/metal/hazards.cpp has one of its own.
#pragma once
#include <algorithm>
#include <atomic>
#include <bit>
#include <stddef.h>
#include <stdint.h>
#include <utility>
#include <vector>

// A part of the GPU that reads or writes memory. The command processor reads the arguments of indirect draws and dispatches, past the
// caches of the others: waiting for it to see a write takes a flush of them all.
enum Unit : uint8_t { UnitCommand, UnitVertex, UnitFragment, UnitAttachment, UnitCompute, UnitTransfer, UnitCount };
using Units = uint8_t;                                 // a bit per unit
constexpr Units bit(Unit unit) { return Units(1 << unit); }
constexpr Units everyUnit = (1 << UnitCount) - 1;

// The bits of MASK from low to high.
template <typename Mask, typename Visit> inline void forEachBit(Mask mask, Visit visit) {
    for (; mask; mask &= mask - 1) visit(unsigned(std::countr_zero(mask)));
}

// Which units have to wait for which: a bit of waits[s] per unit that waits for unit s.
struct Barrier {
    Units waits[UnitCount] = {};
    bool empty() const {
        return std::ranges::all_of(waits, [](Units to) { return to == 0; });
    }
    void add(Units from, Units to) {
        forEachBit(from, [&](unsigned unit) { waits[unit] |= to; });
    }
    bool operator==(const Barrier &) const = default;
};

struct Access {
    Units reads = 0, writes = 0;
};

// Tables of any State share the place in Memory, so no two tables may have the same serial.
inline uint64_t nextSerial() {
    static std::atomic<uint64_t> serial;
    return ++serial;
}

// The memory one owner has come across, with a State for each. Memory remembers where it is in the last table to have seen it, so
// finding it again takes no search; the index is for when another thread's table has seen it since.
template <typename Memory, typename State> class HazardTable {
public:
    struct Entry {
        Memory *memory;                                // kept alive, when it is an object
        State state;
    };
    HazardTable() : _serial(nextSerial()) {}

    State &operator[](Memory *memory) {
        const uint64_t place = memory->_place.load(std::memory_order_relaxed);
        return place >> indexBits == _serial ? _entries[place & maxIndex].state : find(memory);
    }
    bool contains(const Memory *memory) const { return !_index.empty() && _index[slotOf(memory)]; }
    const std::vector<Entry> &entries() const { return _entries; }
    void clear() {
        _entries.clear();
        std::ranges::fill(_index, 0u);
        _serial = nextSerial();
    }

private:
    static constexpr unsigned indexBits = 24;          // which leaves the serial enough to never come round
    static constexpr uint64_t maxIndex = (uint64_t(1) << indexBits) - 1;
    size_t home(const Memory *memory) const {
        return (uintptr_t(&memory->_place) >> 4) * 0x9e3779b97f4a7c15 >> 32 & (_index.size() - 1);
    }
    size_t next(size_t at) const { return (at + 1) & (_index.size() - 1); }
    // Where in the index MEMORY is, or would go.
    size_t slotOf(const Memory *memory) const {
        size_t at = home(memory);
        while (_index[at] && _entries[_index[at] - 1].memory != memory) at = next(at);
        return at;
    }

    State &find(Memory *memory) {
        if (_index.size() < 2 * (_entries.size() + 1)) {
            _index.assign(std::max<size_t>(64, 2 * _index.size()), 0);
            for (uint32_t i = 0; i < _entries.size(); i++) {
                size_t at = home(_entries[i].memory);
                while (_index[at]) at = next(at);
                _index[at] = i + 1;
            }
        }
        const size_t at = slotOf(memory);
        if (!_index[at]) {
            _entries.push_back({memory, {}});
            _index[at] = uint32_t(_entries.size());
        }
        memory->_place.store(_serial << indexBits | (_index[at] - 1), std::memory_order_relaxed);
        return _entries[_index[at] - 1].state;
    }

    uint64_t _serial;
    std::vector<Entry> _entries;
    std::vector<uint32_t> _index;                      // open addressing, each the place of an entry plus one
};

// What a render pass does to its memory, gathered while it is encoded.
template <typename Memory> using AccessTable = HazardTable<Memory, Access>;

template <typename Memory> class HazardTracker {
public:
    void beginScope() { _scope++; }
    void beginEncoder() { _encoder = ++_scope; }

    // Adds an access of the current scope, before its commands are recorded.
    void access(Memory *memory, Units reads, Units writes) {
        State &state = _table[memory];
        if (!memory->_tracked && state.scope < _encoder) state.forget();
        state.everWritten |= writes != 0;
        if (state.scope != _scope) state.beginScope(_scope);
        reads &= ~state.now.reads;
        writes &= ~state.now.writes;
        if (reads | writes) waitFor(state.writers, state.written, reads | writes);
        if (writes) waitFor(state.readers, state.read, writes);
        state.now.reads |= reads;
        state.now.writes |= writes;
    }
    void access(const AccessTable<Memory> &accesses) {
        for (const auto &entry : accesses.entries()) access(entry.memory, entry.state.reads, entry.state.writes);
    }
    // The current scope waits for all that FROM did so far, whatever it was to.
    void wait(Units from, Units to) { _barrier.add(from, to); }

    // The barrier to record in front of the current scope.
    Barrier take() {
        for (int from = 0; from < UnitCount; from++)
            forEachBit(_barrier.waits[from], [&](unsigned to) { _synchronized[from][to] = _scope; });
        return std::exchange(_barrier, {});
    }

    // Calls VISIT(memory, written) for everything that was accessed.
    template <typename Visit> void forEach(Visit visit) const {
        for (const auto &entry : _table.entries()) visit(entry.memory, entry.state.everWritten);
    }
    bool accessed(const Memory *memory) const { return _table.contains(memory); }

    void clear() {
        _table.clear();
        _scope = _encoder = 1;
        std::ranges::fill(&_synchronized[0][0], &_synchronized[0][0] + UnitCount * UnitCount, 0u);
        _barrier = {};
    }

private:
    struct State {
        uint32_t scope;                                // of the last access
        Access now;                                    // in that scope
        Units writers, readers;                        // in the scopes before it: who wrote last, and who has read since
        uint32_t written, read[UnitCount];             // the last of those scopes
        bool everWritten;

        void forget() {
            now = {};
            writers = readers = 0;
        }
        void beginScope(uint32_t current) {
            if (now.writes) {
                writers = now.writes;
                written = scope;
                readers = 0;
            }
            if (now.reads) {
                readers |= now.reads;
                forEachBit(now.reads, [&](unsigned u) { read[u] = scope; });
            }
            scope = current;
            now = {};
        }
    };

    // Makes TO wait for what FROM did up to scope SINCE, unless it has.
    void waitFor(Units from, uint32_t since, Units to) {
        forEachBit(from, [&](unsigned s) {
            forEachBit(to, [&](unsigned t) {
                if (_synchronized[s][t] <= since) _barrier.waits[s] |= 1 << t;
            });
        });
    }
    void waitFor(Units from, const uint32_t (&since)[UnitCount], Units to) {
        forEachBit(from, [&](unsigned s) {
            forEachBit(to, [&](unsigned t) {
                if (_synchronized[s][t] <= since[s]) _barrier.waits[s] |= 1 << t;
            });
        });
    }

    HazardTable<Memory, State> _table;
    uint32_t _scope = 1, _encoder = 1;                 // the current scope, and the first of the current encoder
    uint32_t _synchronized[UnitCount][UnitCount] = {}; // the last scope in front of which unit t waited for unit s
    Barrier _barrier;
};
