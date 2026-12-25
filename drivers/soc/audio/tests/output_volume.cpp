/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include "OutputVolume.h"
#include "Sm8750Audio/AudioLevelDictionary.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>

static unsigned gChecks;
#define CHECK(expr)                                                                                 \
    do {                                                                                            \
        if (!(expr)) {                                                                              \
            std::fprintf(stderr, "%s:%d: check failed: %s\n", __FILE__, __LINE__, #expr);           \
            std::exit(1);                                                                           \
        }                                                                                           \
        ++gChecks;                                                                                  \
    } while (0)

namespace {

struct Array;

struct Dictionary {
    std::map<std::string, uint64_t> numbers;
    std::map<std::string, unsigned> bits;
    std::map<std::string, Array *> arrays;

    static Dictionary *withCapacity(unsigned) { return new Dictionary(); }
    void setObject(const char *key, Array *a) { arrays[key] = a; }
    void release() { delete this; }
};

struct Array {
    std::vector<Dictionary *> items;

    static Array *withCapacity(unsigned) { return new Array(); }
    void setObject(Dictionary *d)
    {
        auto *copy = new Dictionary(*d);
        items.push_back(copy);
    }
    void release() { /* freed explicitly after inspection in test */ }
};

static void setNumber(Dictionary *d, const char *key, uint64_t value, unsigned width)
{
    d->numbers[key] = value;
    d->bits[key] = width;
}

static double decodeFixed64(uint64_t raw)
{
    return double(int32_t(raw >> 32)) + std::ldexp(double(uint32_t(raw)), -32);
}

struct Curve {
    int32_t first;
    int32_t last;
    float dbFirst;
    float dbLast;
};

static float decibels(const Curve &c, int32_t raw)
{
    int32_t clamped = raw < c.first ? c.first : (raw > c.last ? c.last : raw);
    float slope = (c.dbLast - c.dbFirst) / float(c.last - c.first);
    return std::fma(float(clamped - c.first), slope, c.dbFirst);
}

} // namespace

int main()
{
    CHECK(ERHAI_OUTPUT_VOLUME_FLOOR_DB == -60);
    CHECK(ERHAI_OUTPUT_VOLUME_STEPS == 100);
    CHECK(ERHAI_OUTPUT_VOLUME_Q15_ONE == 32767);

    Dictionary *dict = Dictionary::withCapacity(16);
    CHECK((erhai_output_level_dictionary<Dictionary, Array>(dict, 6U, setNumber, 2U)));
    CHECK(dict->numbers["minimum value"] == 0);
    CHECK(dict->numbers["maximum value"] == 100);
    CHECK(dict->numbers["transfer function"] == 5);
    CHECK(dict->numbers["left value"] == 6);
    CHECK(dict->numbers["center value"] == 6);
    CHECK(dict->numbers["right value"] == 6);
    CHECK(dict->numbers["left channel"] == 1);
    CHECK(dict->numbers["right channel"] == 2);

    Array *map = dict->arrays["range map"];
    CHECK(map != nullptr && map->items.size() == 1);
    Dictionary *range = map->items[0];
    CHECK(range->bits["start int value"] == 32 && range->numbers["start int value"] == 0);
    CHECK(range->bits["integer steps"] == 32 && range->numbers["integer steps"] == 100);
    CHECK(range->bits["start db value"] == 64);
    CHECK(range->bits["db per step"] == 64);

    const double dbStart = decodeFixed64(range->numbers["start db value"]);
    const double dbStep = decodeFixed64(range->numbers["db per step"]);
    const Curve curve = {
        int32_t(range->numbers["start int value"]),
        int32_t(range->numbers["start int value"] + range->numbers["integer steps"]),
        float(dbStart),
        float(dbStart + double(range->numbers["integer steps"]) * dbStep),
    };
    CHECK(curve.first == 0 && curve.last == 100);
    CHECK(curve.dbFirst == -60.0f);
    CHECK(curve.dbLast <= 0.0f && std::fabs(curve.dbLast) < 5e-6f);

    CHECK(erhai_output_volume_q15(-1) == 0);
    CHECK(erhai_output_volume_q15(0) == 0);
    CHECK(erhai_output_volume_q15(100) == 32767);
    CHECK(erhai_output_volume_q15(101) == 32767);

    for (int r = 1; r <= 100; ++r) {
        const int32_t q = erhai_output_volume_q15(r);
        CHECK(q > erhai_output_volume_q15(r - 1));
        const double targetDb = -60.0 + 0.6 * double(r);
        const long long expectedQ15 = std::llround(32767.0 * std::pow(10.0, targetDb / 20.0));
        CHECK(q == expectedQ15);

        const double actualDb = 20.0 * std::log10(double(q) / 32767.0);
        const double halDb = double(decibels(curve, r));
        CHECK(std::fabs(actualDb - halDb) < 0.1);
    }

    struct KeyPoint {
        int raw;
        int32_t q15;
        double db;
    };
    const KeyPoint points[] = {
        {1, 35, -59.4},
        {6, 50, -56.4},
        {25, 184, -45.0},
        {50, 1036, -30.0},
        {75, 5827, -15.0},
        {100, 32767, 0.0},
    };
    for (const KeyPoint &kp : points) {
        const int32_t q = erhai_output_volume_q15(kp.raw);
        CHECK(q == kp.q15);
        const double actualDb = 20.0 * std::log10(double(q) / 32767.0);
        CHECK(std::fabs(actualDb - kp.db) < 0.1);
        CHECK(std::fabs(double(decibels(curve, kp.raw)) - kp.db) < 0.01);
    }

    CHECK(erhai_output_scale_sample(32767, erhai_output_volume_q15(0)) == 0);
    CHECK(erhai_output_scale_sample(32767, erhai_output_volume_q15(100)) == 32767);
    CHECK(erhai_output_scale_sample(-32768, erhai_output_volume_q15(100)) == -32768);
    const int16_t scaled6 = erhai_output_scale_sample(32767, erhai_output_volume_q15(6));
    CHECK(scaled6 == 50);
    CHECK(std::fabs(20.0 * std::log10(double(scaled6) / 32767.0) - (-56.4)) < 0.1);
    CHECK(erhai_output_scale_sample(31, erhai_output_volume_q15(50)) == 1);
    CHECK(erhai_output_scale_sample(-31, erhai_output_volume_q15(50)) == -1);

    delete range;
    delete map;
    dict->release();

    /* The microphone's level: one range whose top stays at or below 0 dB in the HAL's Float32. */
    for (uint32_t channels : {1U, 2U}) {
        dict = Dictionary::withCapacity(16);
        CHECK((sm8750_audio_level_dictionary<Dictionary, Array>(dict, 60U, setNumber, channels)));
        CHECK(dict->numbers["minimum value"] == 0 && dict->numbers["maximum value"] == 100);
        CHECK(dict->numbers["left value"] == 60 && dict->numbers["right value"] == 60);
        CHECK(dict->numbers["left channel"] == 1 && dict->numbers["right channel"] == channels);
        map = dict->arrays["range map"];
        CHECK(map != nullptr && map->items.size() == 1);
        range = map->items[0];
        CHECK(range->numbers["start int value"] == 0 && range->numbers["integer steps"] == 100);
        const double first = decodeFixed64(range->numbers["start db value"]);
        const float last = float(first + 100 * decodeFixed64(range->numbers["db per step"]));
        CHECK(first == -36.0 && last <= 0.0f && last > -5e-6f);
        delete range;
        delete map;
        dict->release();
    }

    std::printf("audio output volume host: %u checks (floor -60 dB, 101-entry table, HAL/DSP match)\n", gChecks);
    return 0;
}
