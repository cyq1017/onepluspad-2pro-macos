// SPDX-License-Identifier: BSD-2-Clause-Patent
// Which pipelines the Metal driver makes again for coded textures or a larger threadgroup, and what it remembers of those it could not make.
#include "../../userland/metal/driver/PipelineVariants.h"

#include <cstdio>
#include <memory>

namespace {

struct Pipeline {};

int failures;
void expect(const char *what, bool right) {
    if (right) return;
    failures++;
    fprintf(stderr, "%s: no\n", what);
}

struct Maker {
    PipelineVariants<const Pipeline *> variants;
    int made = 0;

    std::optional<const Pipeline *> find(uint64_t wanted, std::optional<const Pipeline *> outcome) {
        return variants.find(wanted, [&] { made++; return outcome; });
    }
};

void eachSetIsMadeOnce() {
    Maker maker;
    Pipeline one, other;
    expect("the first", maker.find(1, &one) == &one);
    expect("another set's", maker.find(2, &other) == &other);
    expect("both again", maker.find(1, &other) == &one && maker.find(2, &one) == &other && maker.made == 2);
}

void aRefusalStays() {
    Maker maker;
    Pipeline one;
    expect("refused", maker.find(1, nullptr) == nullptr);
    expect("without asking again", maker.find(1, &one) == nullptr && maker.made == 1);
}

void aLackOfMemoryPasses() {
    Maker maker;
    Pipeline one;
    expect("nothing yet", !maker.find(1, std::nullopt) && !maker.find(1, std::nullopt));
    expect("once there is memory", maker.find(1, &one) == &one);
    expect("and from then on", maker.find(1, std::nullopt) == &one && maker.made == 3);
}

void concurrentInsertKeepsFirst() {
    PipelineVariants<std::shared_ptr<Pipeline>> variants;
    auto first = std::make_shared<Pipeline>();
    auto second = std::make_shared<Pipeline>();
    std::optional<std::shared_ptr<Pipeline>> inner;
    const auto outer = variants.find(1, [&]() -> std::optional<std::shared_ptr<Pipeline>> {
        // Lock is released while make() runs: simulate another thread inserting the same key first.
        inner = variants.find(1, [&] { return first; });
        return second;
    });
    expect("inner inserted first", inner && *inner == first);
    expect("outer returns first", outer && *outer == first);
    expect("duplicate second not retained", second.use_count() == 1);
    const auto again = variants.find(1, [&] { return second; });
    expect("subsequent lookup keeps first", again && *again == first && first.use_count() == 5);

    // Concurrent refusal (nullptr) winning the race must also not retain a late duplicate.
    PipelineVariants<std::shared_ptr<Pipeline>> refused;
    auto late = std::make_shared<Pipeline>();
    std::optional<std::shared_ptr<Pipeline>> innerRefusal;
    const auto outerAfterRefusal = refused.find(7, [&]() -> std::optional<std::shared_ptr<Pipeline>> {
        innerRefusal = refused.find(7, [&] { return std::shared_ptr<Pipeline>{}; });
        return late;
    });
    expect("inner refusal kept", innerRefusal && !*innerRefusal);
    expect("outer returns refusal", outerAfterRefusal && !*outerAfterRefusal);
    expect("late pipeline not retained after refusal", late.use_count() == 1);
}

}  // namespace

int main() {
    eachSetIsMadeOnce();
    aRefusalStays();
    aLackOfMemoryPasses();
    concurrentInsertKeepsFirst();
    return failures != 0;
}
