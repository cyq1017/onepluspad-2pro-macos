// SPDX-License-Identifier: BSD-2-Clause-Patent
// Which waits the Metal driver puts between encoders: none missing, and none twice.
#include "../../userland/metal/driver/Hazards.h"

#include <cstdio>
#include <memory>

namespace {

struct Memory {
    std::atomic<uint64_t> _place{0};
    bool _tracked = true;
};
using Tracker = HazardTracker<Memory>;

int failures;

void expect(const char *what, const Barrier &got, const Barrier &wanted) {
    if (got == wanted) return;
    failures++;
    fprintf(stderr, "%s:\n", what);
    for (int from = 0; from < UnitCount; from++)
        if (got.waits[from] != wanted.waits[from]) fprintf(stderr, "  for unit %d: %#x, not %#x\n", from, got.waits[from], wanted.waits[from]);
}

Barrier waiting(Unit from, Units to) {
    Barrier barrier;
    barrier.add(bit(from), to);
    return barrier;
}
Barrier both(Barrier a, const Barrier &b) {
    for (int from = 0; from < UnitCount; from++) a.waits[from] |= b.waits[from];
    return a;
}

// One scope that does a single thing, and the barrier it needs.
Barrier step(Tracker &tracker, Memory &memory, Units reads, Units writes) {
    tracker.beginScope();
    tracker.access(&memory, reads, writes);
    return tracker.take();
}

constexpr Units vertex = bit(UnitVertex), fragment = bit(UnitFragment), attachment = bit(UnitAttachment), compute = bit(UnitCompute),
                transfer = bit(UnitTransfer);

void readsAfterWrites() {
    Tracker tracker;
    Memory image;
    expect("the first use waits for nothing", step(tracker, image, 0, attachment), {});
    expect("a pass that samples what a pass drew", step(tracker, image, fragment, 0), waiting(UnitAttachment, fragment));
    expect("sampling it again", step(tracker, image, fragment, 0), {});
    expect("another unit reading it", step(tracker, image, compute, 0), waiting(UnitAttachment, compute));
    expect("a write waits for the readers and the writer", step(tracker, image, 0, transfer),
           both(both(waiting(UnitAttachment, transfer), waiting(UnitFragment, transfer)), waiting(UnitCompute, transfer)));
    expect("reading what was written since", step(tracker, image, fragment, 0), waiting(UnitTransfer, fragment));
}

void aLaterReaderDoesNotResurrectAnEarlierOne() {
    Tracker tracker;
    Memory buffer;
    step(tracker, buffer, compute, 0);
    // Vertex waits for compute without writing buffer, keeping compute in buffer's readers.
    tracker.beginScope();
    tracker.wait(compute, vertex);
    expect("vertex synchronizes with compute", tracker.take(), waiting(UnitCompute, vertex));
    // Fragment reads buffer later; this must not make compute's older read appear newer than the wait above.
    expect("fragment reads without waiting", step(tracker, buffer, fragment, 0), {});
    expect("vertex waits only for fragment, not compute again", step(tracker, buffer, 0, vertex), waiting(UnitFragment, vertex));
    // A new compute read after the wait must still be waited on by vertex.
    Memory other;
    step(tracker, other, compute, 0);
    expect("compute reads other without waiting", step(tracker, other, compute, 0), {});
    tracker.beginScope();
    tracker.wait(compute, vertex);
    expect("vertex synchronizes with compute again", tracker.take(), waiting(UnitCompute, vertex));
    step(tracker, other, compute, 0);
    expect("vertex waits for the new compute read", step(tracker, other, 0, vertex), waiting(UnitCompute, vertex));
}

void aWriteSettlesWhatWasBeforeIt() {
    Tracker tracker;
    Memory image;
    step(tracker, image, compute, 0);
    step(tracker, image, 0, transfer);
    expect("the next writer waits for the last, not for its readers", step(tracker, image, 0, fragment), waiting(UnitTransfer, fragment));
}

void dispatchesOnOneBuffer() {
    Tracker tracker;
    Memory buffer;
    step(tracker, buffer, compute, compute);
    for (int i = 0; i < 3; i++) expect("a dispatch on the output of the last", step(tracker, buffer, compute, compute), waiting(UnitCompute, compute));
}

void oneBarrierForMany() {
    Tracker tracker;
    Memory first, second, third;
    tracker.beginScope();
    tracker.access(&first, 0, compute);
    tracker.access(&second, 0, compute);
    expect("two writes at once", tracker.take(), {});
    expect("reading the first", step(tracker, first, fragment, 0), waiting(UnitCompute, fragment));
    expect("reading the second, which that wait covered", step(tracker, second, fragment, 0), {});
    expect("something else", step(tracker, third, fragment, 0), {});
    step(tracker, second, 0, compute);
    expect("reading a write made since the wait", step(tracker, second, fragment, 0), waiting(UnitCompute, fragment));
}

void withinAScope() {
    Tracker tracker;
    Memory buffer;
    step(tracker, buffer, 0, transfer);
    tracker.beginScope();
    tracker.access(&buffer, vertex, 0);
    tracker.access(&buffer, fragment, fragment);
    tracker.access(&buffer, vertex, 0);
    expect("reads and writes of one pass wait for what was before it only", tracker.take(), waiting(UnitTransfer, vertex | fragment));
    expect("and all of them are waited for", step(tracker, buffer, 0, transfer),
           both(waiting(UnitVertex, transfer), waiting(UnitFragment, transfer)));
}

void untrackedMemory() {
    Tracker tracker;
    Memory buffer;
    buffer._tracked = false;
    tracker.beginEncoder();
    expect("the first of an encoder's dispatches", step(tracker, buffer, 0, compute), {});
    expect("the next one reads what it wrote", step(tracker, buffer, compute, compute), waiting(UnitCompute, compute));
    tracker.beginEncoder();
    expect("another encoder has to ask", step(tracker, buffer, compute, 0), {});
    expect("and orders its own work", step(tracker, buffer, 0, compute), waiting(UnitCompute, compute));
    tracker.beginEncoder();
    tracker.wait(compute, fragment);
    tracker.access(&buffer, fragment, 0);
    expect("as a fence does", tracker.take(), waiting(UnitCompute, fragment));
    int seen = 0;
    tracker.forEach([&](Memory *memory, bool written) { seen += memory == &buffer && written; });
    if (seen != 1) failures++, fprintf(stderr, "untracked memory is not among what was used\n");
}

void whatWasAccessed() {
    Tracker tracker;
    Memory used, unused;
    if (tracker.accessed(&used)) failures++, fprintf(stderr, "nothing was accessed yet\n");
    step(tracker, used, compute, 0);
    if (!tracker.accessed(&used) || tracker.accessed(&unused)) failures++, fprintf(stderr, "only what was accessed is\n");
}

void manyResourcesAndTwoThreads() {
    Tracker mine, other;
    std::vector<std::unique_ptr<Memory>> memory;
    for (int i = 0; i < 1000; i++) memory.push_back(std::make_unique<Memory>());
    mine.beginScope();
    for (auto &one : memory) mine.access(one.get(), 0, compute);
    mine.take();
    // A command buffer that another thread encodes sees the same resources in between.
    for (auto &one : memory) step(other, *one, compute, 0);
    for (size_t i = 0; i < memory.size(); i++)
        expect("a resource of a thousand", step(mine, *memory[i], fragment, 0), i ? Barrier{} : waiting(UnitCompute, fragment));
    expect("another command buffer has its own order", step(other, *memory[0], fragment, 0), {});
    mine.clear();
    expect("a new command buffer starts over", step(mine, *memory[0], fragment, 0), {});
}

void whatAPassGathered() {
    Tracker tracker;
    Memory drawn, sampled;
    step(tracker, sampled, 0, attachment);
    AccessTable<Memory> accesses;
    accesses[&sampled].reads |= fragment;
    accesses[&drawn].writes |= attachment;
    accesses[&sampled].reads |= vertex;
    tracker.beginScope();
    tracker.access(accesses);
    expect("a pass whose accesses come at its end", tracker.take(), waiting(UnitAttachment, vertex | fragment));
}

// Memory remembers its place in one table; no other may take that for its own.
void tablesOfBothKinds() {
    Memory memory;
    AccessTable<Memory> passes[100];
    AccessTable<Memory> &pass = passes[99];
    for (int i = 0; i < 200; i++) {
        pass[&memory].writes |= attachment;
        Tracker tracker;
        tracker.beginScope();
        tracker.access(pass);
        if (!tracker.accessed(&memory)) failures++;
    }
}

}  // namespace

int main() {
    readsAfterWrites();
    aLaterReaderDoesNotResurrectAnEarlierOne();
    aWriteSettlesWhatWasBeforeIt();
    dispatchesOnOneBuffer();
    oneBarrierForMany();
    withinAScope();
    untrackedMemory();
    whatWasAccessed();
    manyResourcesAndTwoThreads();
    whatAPassGathered();
    tablesOfBothKinds();
    return failures != 0;
}
