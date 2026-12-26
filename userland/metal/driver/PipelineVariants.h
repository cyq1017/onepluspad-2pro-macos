// SPDX-License-Identifier: BSD-2-Clause-Patent
// The variants of a pipeline for what it has met: a set of coded textures, or a threadgroup's size. PIPELINE is a pointer;
// tests/metal/pipeline_variants.cpp has its own.
#pragma once
#include <algorithm>
#include <mutex>
#include <optional>
#include <stdint.h>
#include <vector>

template <typename Pipeline> class PipelineVariants {
public:
    // MAKE returns a pipeline for WANTED, null when the compiler refuses it, or nothing when there is no memory for one now. A refusal
    // is final, and compiling again for each draw is slow; memory comes back, and the code is still in Metal's cache then.
    template <typename Make> std::optional<Pipeline> find(uint64_t wanted, Make make) {
        {
            std::lock_guard lock(_lock);
            const auto known = std::ranges::find(_variants, wanted, &Variant::wanted);
            if (known != _variants.end()) return known->pipeline;
        }
        const std::optional<Pipeline> made = make();
        if (made) {
            std::lock_guard lock(_lock);
            if (const auto known = std::ranges::find(_variants, wanted, &Variant::wanted); known != _variants.end())
                return known->pipeline;
            _variants.push_back({wanted, *made});
        }
        return made;
    }

private:
    struct Variant {
        uint64_t wanted;
        Pipeline pipeline;
    };
    std::mutex _lock;
    std::vector<Variant> _variants;
};
