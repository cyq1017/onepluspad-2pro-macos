/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#ifndef ERHAI_AUDIO_OUTPUT_VOLUME_H
#define ERHAI_AUDIO_OUTPUT_VOLUME_H

#include <stdint.h>

/* Built-in speaker output shares one -60..0 dB linear-in-dB curve between
 * the IOAudio2 range map published to the HAL (0.6 dB/step) and the PCM gain
 * applied in ErhaiAudio::fill(). Raw 0 is exact silence; raw 1..100 maps
 * -59.4..0 dB as Q15 (32767 = 0 dB). */
#define ERHAI_OUTPUT_VOLUME_FLOOR_DB (-60)
#define ERHAI_OUTPUT_VOLUME_STEPS 100
#define ERHAI_OUTPUT_VOLUME_Q15_ONE 32767
/* kAudioLevelControlTranferFunction2Over1: the slider is the square of the raw value, so half of it is -18 dB. Android's speaker
 * curve is at -16 dB there; a slider linear in dB is at -30. */
#define ERHAI_OUTPUT_VOLUME_TRANSFER 5

static inline int32_t erhai_output_volume_q15(int percent)
{
    static const int16_t gain[101] = {
        0, 35, 38, 40, 43, 46, 50, 53, 57, 61,
        65, 70, 75, 80, 86, 92, 99, 106, 114, 122,
        130, 140, 150, 160, 172, 184, 197, 212, 227, 243,
        260, 279, 299, 320, 343, 368, 394, 422, 452, 485,
        519, 556, 596, 639, 685, 734, 786, 842, 902, 967,
        1036, 1110, 1190, 1275, 1366, 1464, 1568, 1680, 1801, 1929,
        2067, 2215, 2374, 2544, 2725, 2920, 3129, 3353, 3593, 3850,
        4125, 4420, 4736, 5075, 5438, 5827, 6244, 6690, 7169, 7681,
        8231, 8819, 9450, 10126, 10850, 11626, 12458, 13349, 14303, 15326,
        16422, 17597, 18855, 20204, 21649, 23197, 24856, 26634, 28539, 30580,
        32767
    };
    if (percent <= 0)
        return 0;
    if (percent >= ERHAI_OUTPUT_VOLUME_STEPS)
        return ERHAI_OUTPUT_VOLUME_Q15_ONE;
    return gain[percent];
}

static inline int16_t erhai_output_scale_sample(int16_t sample, int32_t gain_q15)
{
    const int32_t product = (int32_t)sample * gain_q15;
    const int32_t half = ERHAI_OUTPUT_VOLUME_Q15_ONE / 2;
    return (int16_t)((product + (product < 0 ? -half : half)) / ERHAI_OUTPUT_VOLUME_Q15_ONE);
}

#ifdef __cplusplus
template <class Dictionary, class Array, class SetNumber>
static bool erhai_output_level_dictionary(Dictionary *d, uint32_t value, SetNumber number, uint32_t channels = 2)
{
    Dictionary *range = Dictionary::withCapacity(4);
    Array *map = Array::withCapacity(1);
    if (!range || !map) {
        if (range)
            range->release();
        if (map)
            map->release();
        return false;
    }
    number(range, "start int value", 0, 32);
    number(range, "start db value", uint64_t((int64_t)ERHAI_OUTPUT_VOLUME_FLOOR_DB) << 32, 64);
    number(range, "integer steps", ERHAI_OUTPUT_VOLUME_STEPS, 32);
    /* Round down to 24 fractional bits so Float32 endpoints stay <= 0 dB. */
    number(range, "db per step", (((uint64_t)(uint32_t)(-ERHAI_OUTPUT_VOLUME_FLOOR_DB) << 24) / ERHAI_OUTPUT_VOLUME_STEPS) << 8, 64);
    map->setObject(range);
    d->setObject("range map", map);
    range->release();
    map->release();
    number(d, "minimum value", 0, 32);
    number(d, "maximum value", ERHAI_OUTPUT_VOLUME_STEPS, 32);
    number(d, "transfer function", ERHAI_OUTPUT_VOLUME_TRANSFER, 32);
    number(d, "left value", value, 32);
    number(d, "center value", value, 32);
    number(d, "right value", value, 32);
    number(d, "left channel", 1, 32);
    number(d, "right channel", channels == 1 ? 1 : 2, 32);
    return true;
}
#endif

#endif
