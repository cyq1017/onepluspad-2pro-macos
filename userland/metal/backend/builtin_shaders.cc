// SPDX-License-Identifier: BSD-2-Clause-Patent
// Runs at build time. Prints the header of Turnip's turnip-builtin-shaders option: its builtin shaders and, for steps.cc and acceleration.cc,
// the backend's own.
#include <cstdio>
#include <iterator>
#include <vector>
#include "../nir_commands.h"
#include "builders.h"
#include "gpu_abi.h"
#include "steps.h"
#include "tu_clear_blit.h"
#include "tu_device.h"
#include "tu_shader.h"
#include "ir3/ir3_nir.h"
#include "nir/nir_builder.h"
#include "util/blob.h"

namespace {

// ---- the shaders of adreno::step

nir_def *descriptor(nir_builder *b, nir_def *slot) { return nir_bindless_resource_ir3(b, 32, slot, .desc_set = 0); }

// CURVE, which goes on below zero as its mirror image.
nir_def *mirrored(nir_builder *b, nir_def *x, nir_def *(*curve)(nir_builder *, nir_def *)) {
    return nir_fmul(b, nir_fsign(b, x), curve(b, nir_fabs(b, x)));
}
nir_def *toLinear(nir_builder *b, nir_def *x) {
    return nir_bcsel(b, nir_fle_imm(b, x, 0.04045), nir_fdiv_imm(b, x, 12.92),
                     nir_fpow(b, nir_fdiv_imm(b, nir_fadd_imm(b, x, 0.055), 1.055), nir_imm_float(b, 2.4f)));
}
nir_def *fromLinear(nir_builder *b, nir_def *x) {
    return nir_bcsel(b, nir_fle_imm(b, x, 0.0031308), nir_fmul_imm(b, x, 12.92),
                     nir_fadd_imm(b, nir_fmul_imm(b, nir_fpow(b, x, nir_imm_float(b, 1 / 2.4f)), 1.055), -0.055));
}

// The 10 bits of an extended range are 384 for black and 510 more for white.
constexpr double black = 384, range = 510;

struct Rows {
    nir_builder *b;
    nir_def *record, *at;                              // a texel

    nir_def *load(uint32_t offset, unsigned words) const {
        return nir_load_global(b, words, 32, nir_iadd_imm(b, record, offset), .access = ACCESS_NON_WRITEABLE, .align_mul = 4);
    }
    nir_def *word(uint32_t offset) const { return load(offset, 1); }
    nir_def *address(uint32_t offset) const { return nir_pack_64_2x32(b, load(offset, 2)); }
    nir_def *texel(uint32_t base, uint32_t bytesPerRow, nir_def *bytes) const {
        nir_def *offset = nir_iadd(b, nir_imul(b, nir_channel(b, at, 1), word(bytesPerRow)), nir_imul(b, nir_channel(b, at, 0), bytes));
        return nir_iadd(b, address(base), nir_u2u64(b, offset));
    }
    nir_def *texel(uint32_t base, uint32_t bytesPerRow, unsigned bytes) const { return texel(base, bytesPerRow, nir_imm_int(b, bytes)); }
    nir_def *packed() const { return texel(offsetof(adreno::CodedRows, colors), offsetof(adreno::CodedRows, bytesPerRow), 4); }
    nir_def *words() const { return texel(offsetof(adreno::CodedRows, colors), offsetof(adreno::CodedRows, bytesPerRow), 8); }
    nir_def *alpha() const { return texel(offsetof(adreno::CodedRows, alpha), offsetof(adreno::CodedRows, alphaBytesPerRow), 1); }
    nir_def *hasAlpha() const { return nir_ine_imm(b, address(offsetof(adreno::CodedRows, alpha)), 0); }
    nir_def *hasWords() const { return nir_ine_imm(b, word(offsetof(adreno::CodedRows, words)), 0); }
    nir_def *isCurved() const { return nir_ine_imm(b, word(offsetof(adreno::CodedRows, srgb)), 0); }
    nir_def *slot() const { return word(offsetof(adreno::CodedRows, texture)); }
};

void decode(const Rows &rows) {
    nir_builder *b = rows.b;
    nir_push_if(b, rows.hasWords());
    nir_def *w = nir_unpack_64_4x16(b, nir_pack_64_2x32(b, nir_load_global(b, 2, 32, rows.words(), .align_mul = 8)));
    nir_def *wide = nir_fmul_imm(b, nir_u2f32(b, w), 1 / 64.0);
    wide = nir_vec4(b, nir_channel(b, wide, 2), nir_channel(b, wide, 1), nir_channel(b, wide, 0), nir_channel(b, wide, 3));
    wide = nir_fmul_imm(b, nir_fadd_imm(b, wide, -black), 1 / range);
    nir_push_else(b, nullptr);
    nir_def *p = nir_load_global(b, 1, 32, rows.packed(), .align_mul = 4);
    nir_def *codes = nir_iand_imm(b, nir_vec3(b, nir_ushr_imm(b, p, 20), nir_ushr_imm(b, p, 10), p), 1023);
    nir_def *narrow = nir_fmul_imm(b, nir_fadd_imm(b, nir_u2f32(b, codes), -black), 1 / range);
    nir_def *opaque = nir_imm_float(b, 1);
    nir_push_if(b, rows.hasAlpha());
    nir_def *stored = nir_fmul_imm(b, nir_u2f32(b, nir_load_global(b, 1, 8, rows.alpha(), .align_mul = 1)), 1 / 255.0);
    nir_pop_if(b, nullptr);
    nir_def *alpha = nir_if_phi(b, stored, opaque);
    narrow = nir_vec4(b, nir_channel(b, narrow, 0), nir_channel(b, narrow, 1), nir_channel(b, narrow, 2), alpha);
    nir_pop_if(b, nullptr);
    nir_def *texel = nir_if_phi(b, wide, narrow);

    nir_def *rgb = nir_trim_vector(b, texel, 3);
    rgb = nir_bcsel(b, rows.isCurved(), mirrored(b, rgb, toLinear), rgb);
    texel = nir_vec4(b, nir_channel(b, rgb, 0), nir_channel(b, rgb, 1), nir_channel(b, rgb, 2), nir_channel(b, texel, 3));
    nir_def *zero = nir_imm_int(b, 0);
    nir_bindless_image_store(b, descriptor(b, nir_iadd_imm(b, rows.slot(), shader::writableSlot(0))), nir_pad_vec4(b, rows.at), zero, texel, zero,
                             .image_dim = GLSL_SAMPLER_DIM_2D, .format = PIPE_FORMAT_R16G16B16A16_FLOAT, .access = ACCESS_NON_READABLE,
                             .src_type = nir_type_float32);
}

// Of the first level, or of SAMPLE. The last of three coordinates is a layer.
nir_def *fetch(nir_builder *b, nir_def *slot, nir_def *at, nir_def *sample, nir_alu_type type) {
    nir_tex_instr *fetch = nir_tex_instr_create(b->shader, 3);
    fetch->op = sample ? nir_texop_txf_ms : nir_texop_txf;
    fetch->sampler_dim = sample ? GLSL_SAMPLER_DIM_MS : GLSL_SAMPLER_DIM_2D;
    fetch->coord_components = at->num_components;
    fetch->is_array = at->num_components == 3;
    fetch->dest_type = type;
    fetch->src[0] = nir_tex_src_for_ssa(nir_tex_src_coord, at);
    fetch->src[1] = nir_tex_src_for_ssa(sample ? nir_tex_src_ms_index : nir_tex_src_lod, sample ? sample : nir_imm_int(b, 0));
    fetch->src[2] = nir_tex_src_for_ssa(nir_tex_src_texture_handle, descriptor(b, slot));
    nir_def_init(&fetch->instr, &fetch->def, 4, 32);
    nir_builder_instr_insert(b, &fetch->instr);
    return &fetch->def;
}

void encode(const Rows &rows) {
    nir_builder *b = rows.b;
    nir_def *stored = fetch(b, rows.slot(), rows.at, nullptr, nir_type_float32);
    nir_def *rgb = nir_trim_vector(b, stored, 3), *alpha = nir_channel(b, stored, 3);
    rgb = nir_bcsel(b, rows.isCurved(), mirrored(b, rgb, fromLinear), rgb);
    nir_def *texel = nir_vec4(b, nir_channel(b, rgb, 0), nir_channel(b, rgb, 1), nir_channel(b, rgb, 2), alpha);
    texel = nir_fadd_imm(b, nir_fmul_imm(b, texel, range), black);
    nir_def *codes = nir_f2u32(b, nir_fround_even(b, nir_fmin_imm(b, nir_fmax_imm(b, texel, 0), 1023)));
    nir_def *red = nir_channel(b, codes, 0), *green = nir_channel(b, codes, 1), *blue = nir_channel(b, codes, 2);
    nir_push_if(b, rows.hasWords());
    nir_def *low = nir_ior(b, nir_ishl_imm(b, blue, 6), nir_ishl_imm(b, green, 22));
    nir_def *high = nir_ior(b, nir_ishl_imm(b, red, 6), nir_ishl_imm(b, nir_channel(b, codes, 3), 22));
    nir_store_global(b, nir_vec2(b, low, high), rows.words(), .align_mul = 8);
    nir_push_else(b, nullptr);
    nir_def *packed = nir_ior(b, nir_ior(b, blue, nir_ishl_imm(b, green, 10)), nir_ior_imm(b, nir_ishl_imm(b, red, 20), 3u << 30));
    nir_store_global(b, packed, rows.packed(), .align_mul = 4);
    nir_push_if(b, rows.hasAlpha());
    nir_def *byte = nir_f2u32(b, nir_fround_even(b, nir_fmul_imm(b, nir_fsat(b, alpha), 255)));
    nir_store_global(b, nir_u2u8(b, byte), rows.alpha(), .align_mul = 1);
    nir_pop_if(b, nullptr);
    nir_pop_if(b, nullptr);
}

void copy(const Rows &rows) {
    nir_builder *b = rows.b;
    nir_def *from = rows.texel(offsetof(adreno::CopiedRows, from), offsetof(adreno::CopiedRows, bytesPerRowFrom),
                               rows.word(offsetof(adreno::CopiedRows, bytesPerWordFrom)));
    nir_def *to = rows.texel(offsetof(adreno::CopiedRows, to), offsetof(adreno::CopiedRows, bytesPerRowTo), 4);
    nir_store_global(b, nir_load_global(b, 1, 32, from, .align_mul = 4), to, .align_mul = 4);
}

void nanoseconds(const Rows &rows) {
    nir_builder *b = rows.b;
    nir_def *from = rows.texel(offsetof(adreno::CopiedRows, from), offsetof(adreno::CopiedRows, bytesPerRowFrom), 8);
    nir_def *to = rows.texel(offsetof(adreno::CopiedRows, to), offsetof(adreno::CopiedRows, bytesPerRowTo), 8);
    nir_def *ticks = nir_pack_64_2x32(b, nir_load_global(b, 2, 32, from, .align_mul = 8));
    nir_def *time = nir_udiv_imm(b, nir_imul_imm(b, ticks, GpuClockNs), GpuClockTicks);
    time = nir_bcsel(b, nir_ieq_imm(b, ticks, UINT64_MAX), ticks, time);
    nir_store_global(b, nir_unpack_64_2x32(b, time), to, .align_mul = 4);       // Metal's minConstantBufferAlignmentBytes
}

void pickSample(const Rows &rows) {
    using Samples = adreno::DepthSamples;
    nir_builder *b = rows.b;
    nir_def *y = nir_channel(b, rows.at, 1), *height = rows.word(offsetof(Samples, rows));
    nir_def *at = nir_vec3(b, nir_channel(b, rows.at, 0), nir_umod(b, y, height), nir_udiv(b, y, height));
    nir_def *slot = rows.word(offsetof(Samples, depthTexture)), *samples = rows.word(offsetof(Samples, samples));
    nir_def *greatest = nir_ine_imm(b, rows.word(offsetof(Samples, greatest)), 0);
    const auto depthOf = [&](unsigned i) { return nir_channel(b, fetch(b, slot, at, nir_imm_int(b, i), nir_type_float32), 0); };
    nir_def *picked = nir_imm_int(b, 0), *depth = depthOf(0);
    for (unsigned known = 1; known < 8; known *= 2) {
        nir_push_if(b, nir_ult(b, nir_imm_int(b, known), samples));
        nir_def *closer = depth, *which = picked;
        for (unsigned i = known; i < 2 * known; i++) {
            nir_def *other = depthOf(i);
            nir_def *better = nir_bcsel(b, greatest, nir_flt(b, closer, other), nir_flt(b, other, closer));
            closer = nir_bcsel(b, better, other, closer);
            which = nir_bcsel(b, better, nir_imm_int(b, i), which);
        }
        nir_pop_if(b, nullptr);
        depth = nir_if_phi(b, closer, depth);
        picked = nir_if_phi(b, which, picked);
    }

    nir_push_if(b, nir_ine_imm(b, rows.address(offsetof(Samples, depth)), 0));
    nir_push_if(b, nir_ieq_imm(b, rows.word(offsetof(Samples, depthBytes)), 4));
    nir_store_global(b, depth, rows.texel(offsetof(Samples, depth), offsetof(Samples, depthBytesPerRow), 4), .align_mul = 4);
    nir_push_else(b, nullptr);
    nir_def *code = nir_f2u32(b, nir_fround_even(b, nir_fmul_imm(b, depth, 65535)));
    nir_store_global(b, nir_u2u16(b, code), rows.texel(offsetof(Samples, depth), offsetof(Samples, depthBytesPerRow), 2), .align_mul = 2);
    nir_pop_if(b, nullptr);
    nir_pop_if(b, nullptr);
    nir_push_if(b, nir_ine_imm(b, rows.address(offsetof(Samples, stencil)), 0));
    nir_def *stencil = nir_channel(b, fetch(b, rows.word(offsetof(Samples, stencilTexture)), at, picked, nir_type_uint32), 0);
    nir_store_global(b, nir_u2u8(b, stencil), rows.texel(offsetof(Samples, stencil), offsetof(Samples, stencilBytesPerRow), 1), .align_mul = 1);
    nir_pop_if(b, nullptr);
}

void writeDispatch(const Rows &rows) {
    const auto load = [&](uint32_t offset) {
        return nir_load_global(rows.b, 3, 32, nir_iadd_imm(rows.b, rows.address(offsetof(adreno::WrittenDispatch, from)), offset), .align_mul = 4);
    };
    shader::writeDispatch(rows.b, rows.address(offsetof(adreno::WrittenDispatch, to)), load(0), load(3 * sizeof(uint32_t)));
}
void instances(const Rows &rows) {
    using adreno::InstanceRows;
    nir_builder *b = rows.b;
    nir_def *index = nir_iadd(b, nir_channel(b, rows.at, 0), rows.word(offsetof(InstanceRows, first)));
    const auto element = [&](uint32_t base, nir_def *bytes) { return nir_iadd(b, rows.address(base), nir_umul_2x32_64(b, index, bytes)); };
    nir_def *descriptor = element(offsetof(InstanceRows, descriptors), rows.word(offsetof(InstanceRows, bytesPerDescriptor)));
    nir_def *instance = element(offsetof(InstanceRows, instances), nir_imm_int(b, sizeof(VkAccelerationStructureInstanceKHR)));
    const auto words = [&](nir_def *address, unsigned count) {
        return nir_load_global(b, count, 32, address, .access = ACCESS_NON_WRITEABLE, .align_mul = 4);
    };

    nir_def *most = rows.word(offsetof(InstanceRows, most)), *counter = rows.address(offsetof(InstanceRows, count));
    nir_push_if(b, nir_ine_imm(b, counter, 0));
    nir_def *counted = words(counter, 1);
    nir_pop_if(b, nullptr);
    nir_push_if(b, nir_ult(b, index, nir_if_phi(b, counted, most)));

    nir_def *columns[4], *rowMajor = nir_ine_imm(b, rows.word(offsetof(InstanceRows, rowMajor)), 0);
    for (unsigned c = 0; c < 4; c++)
        columns[c] = words(nir_iadd_imm(b, descriptor, c * 12), 3);
    for (unsigned r = 0; r < 3; r++) {
        nir_def *row[4];
        for (unsigned c = 0; c < 4; c++)
            row[c] = nir_bcsel(b, rowMajor, nir_channel(b, columns[(r * 4 + c) / 3], (r * 4 + c) % 3), nir_channel(b, columns[c], r));
        nir_store_global(b, nir_vec(b, row, 4), nir_iadd_imm(b, instance, r * 16), .align_mul = 16);
    }

    // MTLIndirectAccelerationStructureInstanceDescriptor has the address where the others end, behind an index.
    nir_def *fields = words(nir_iadd_imm(b, descriptor, 48), 4), *structures = rows.address(offsetof(InstanceRows, structures));
    nir_push_if(b, nir_ine_imm(b, structures, 0));
    nir_def *chosen = words(nir_iadd(b, structures, nir_u2u64(b, nir_imul_imm(b, nir_channel(b, fields, 3), 8))), 2);
    nir_push_else(b, nullptr);
    nir_def *given = words(nir_iadd_imm(b, descriptor, 64), 2);
    nir_pop_if(b, nullptr);
    nir_def *structure = nir_if_phi(b, chosen, given);

    // Metal's options are Vulkan's flags, bit by bit. The mask here has what tu_nir_lower_ray_query.cc makes of a ray's.
    nir_def *mask = nir_channel(b, fields, 1), *tableOffset = nir_channel(b, fields, 2), *folded = mask;
    folded = nir_ior(b, folded, nir_ushr_imm(b, folded, 16));
    folded = nir_ior(b, folded, nir_ushr_imm(b, folded, 8));
    nir_store_global(b, nir_vec4(b, nir_ishl_imm(b, folded, 24), nir_ishl_imm(b, nir_channel(b, fields, 0), 24),
                                 nir_channel(b, structure, 0), nir_channel(b, structure, 1)),
                     nir_iadd_imm(b, instance, 48), .align_mul = 16);

    nir_def *userWord = rows.word(offsetof(InstanceRows, userWord)), *none = nir_imm_int(b, 0);
    nir_push_if(b, nir_ine_imm(b, userWord, 0));
    nir_def *user = words(nir_iadd(b, descriptor, nir_u2u64(b, nir_imul_imm(b, userWord, 4))), 1);
    nir_pop_if(b, nullptr);
    user = nir_if_phi(b, user, none);
    nir_def *kept = element(offsetof(InstanceRows, structure), nir_imm_int(b, sizeof(struct tu_instance_descriptor)));
    nir_store_global(b, nir_vec3(b, user, mask, tableOffset),
                     nir_iadd_imm(b, kept, sizeof(struct tu_accel_struct_header) + offsetof(struct tu_instance_descriptor, user_index)), .align_mul = 4);

    nir_push_else(b, nullptr);
    for (unsigned at = 0; at < sizeof(VkAccelerationStructureInstanceKHR); at += 16)      // without a structure, so left out
        nir_store_global(b, nir_imm_ivec4(b, 0, 0, 0, 0), nir_iadd_imm(b, instance, at), .align_mul = 16);
    nir_pop_if(b, nullptr);
}
static_assert(sizeof(VkAccelerationStructureInstanceKHR) == 64 && offsetof(VkAccelerationStructureInstanceKHR, accelerationStructureReference) == 56);

void makeMeshRoom(const Rows &rows) { shader::makeMeshRoom(rows.b, rows.record); }
void makeMeshletDraws(const Rows &rows) { shader::makeMeshletDraw(rows.b, rows.record, nir_channel(rows.b, nir_load_workgroup_id(rows.b), 0)); }

nir_shader *step(const nir_shader_compiler_options *options, void (*work)(const Rows &)) {
    nir_builder b = nir_builder_init_simple_shader(MESA_SHADER_COMPUTE, options, "step");
    b.shader->info.workgroup_size[0] = b.shader->info.workgroup_size[1] = adreno::stepThreads;
    b.shader->info.workgroup_size[2] = 1;
    b.shader->info.api_subgroup_size = b.shader->info.max_subgroup_size = b.shader->info.min_subgroup_size = 64;
    nir_def *record = nir_load_push_constant(&b, 2, 32, nir_imm_int(&b, shader::recordAddressOffset(shader::Stage::Compute)), .base = 0,
                                             .range = shader::pushConstantBytes(false));
    nir_def *at = nir_iadd(&b, nir_imul_imm(&b, nir_load_workgroup_id(&b), adreno::stepThreads), nir_load_local_invocation_id(&b));
    work({&b, nir_pack_64_2x32(&b, record), nir_trim_vector(&b, at, 2)});
    return b.shader;
}

// ---- printing

void print(const char *name, unsigned index, std::span<const uint8_t> bytes) {
    printf("alignas(8) [[maybe_unused]] static const uint8_t %s_%u[] = {", name, index);
    for (uint8_t byte : bytes)
        printf("%u,", byte);
    printf("};\n");
}

size_t print(unsigned index, const struct ir3_shader_variant *shader) {
    struct blob blob;
    blob_init(&blob);
    ir3_blob_write writer{&blob};
    writer.variant(shader);
    print("tu_builtin_shader", index, {blob.data, blob.size});
    const size_t size = blob.size;
    blob_finish(&blob);
    return size;
}

size_t print(const char *name, unsigned index, struct tu_shader *shader) {
    struct blob blob;
    blob_init(&blob);
    tu_shader_write(shader, &blob);
    print(name, index, {blob.data, blob.size});
    const size_t size = blob.size;
    blob_finish(&blob);
    return size;
}

size_t printStep(struct tu_compiler &compiler, unsigned index, void (*work)(const Rows &)) {
    nir_shader *nir = step(ir3_get_compiler_options(compiler.ir3), work), *stages[MESA_SHADER_STAGES] = {nullptr};
    struct tu_shader_key keys[MESA_SHADER_STAGES] = {};
    struct tu_shader *compiled[MESA_SHADER_STAGES] = {nullptr};
    VkPipelineCreationFeedback feedback[MESA_SHADER_STAGES] = {};
    struct tu_pipeline_layout layout = {};
    layout.push_constant_size = shader::pushConstantBytes(false);
    stages[MESA_SHADER_COMPUTE] = nir;
    tu_shader_key_subgroup_size(&keys[MESA_SHADER_COMPUTE], false, false, nullptr, &compiler);
    tu_preprocess_nir(&compiler, nir, &keys[MESA_SHADER_COMPUTE]);
    if (tu_compile_nir(&compiler, stages, keys, &layout, nullptr, false, compiled, nullptr, feedback) != VK_SUCCESS)
        return 0;
    return print("adreno_step", index, compiled[MESA_SHADER_COMPUTE]);
}

bool printBuilders(const struct tu_compiler &compiler, uint32_t threads) {
    std::vector<size_t> keys, sizes;
    const bool compiled = builders::compile(compiler, threads, [&](std::span<const uint8_t> key, struct tu_shader *shader) {
        const size_t index = keys.size();
        print("adreno_builder_key", unsigned(index), key);
        keys.push_back(key.size());
        sizes.push_back(print("adreno_builder", unsigned(index), shader));
    });
    printf("[[maybe_unused]] static const struct { const uint8_t *key; size_t keySize; const uint8_t *data; size_t size; } adreno_builders[] = {\n");
    for (size_t i = 0; i < keys.size(); i++)
        printf("{adreno_builder_key_%zu, %zu, adreno_builder_%zu, %zu},\n", i, keys[i], i, sizes[i]);
    printf("};\n");
    return compiled;
}

}  // namespace

int main() {
    const struct fd_dev_id id = {.chip_id = shader::chipID};
    const struct fd_dev_info info = fd_dev_info(&id);
    const struct tu_compiler_options options = {};
    struct tu_compiler compiler;
    if (tu_compiler_init(&compiler, &id, &info, &options, info.props.max_sets - 1, info.props.supports_double_threadsize, shader::ucheTrapBase,
                         vk_default_allocator()) != VK_SUCCESS)
        return 1;

    // The shaders are stored as the structures in memory, so the two compilers must lay them out alike.
    printf("static_assert(sizeof(struct ir3_shader_variant) == %zu && sizeof(struct ir3_const_state) == %zu && "
           "sizeof(struct tu_const_state) == %zu);\n",
           sizeof(struct ir3_shader_variant), sizeof(struct ir3_const_state), sizeof(struct tu_const_state));
    size_t sizes[GLOBAL_SH_COUNT + 1];
    for (unsigned i = 0; i < GLOBAL_SH_COUNT; i++)
        sizes[i] = print(i, tu_global_shader(compiler.ir3, static_cast<enum global_shader>(i)));
    sizes[GLOBAL_SH_COUNT] = print(GLOBAL_SH_COUNT, tu_empty_fs(compiler.ir3));
    printf("[[maybe_unused]] static const struct { const uint8_t *data; size_t size; } tu_builtin_shaders[] = {\n");
    for (unsigned i = 0; i <= GLOBAL_SH_COUNT; i++)
        printf("{tu_builtin_shader_%u, %zu},\n", i, sizes[i]);
    printf("};\n");

    void (*const steps[])(const Rows &) = {decode, encode, copy, nanoseconds, pickSample, writeDispatch, instances, makeMeshRoom, makeMeshletDraws};
    static_assert(std::size(steps) == size_t(adreno::Step::Count));
    size_t bytes[std::size(steps)];
    for (unsigned i = 0; i < std::size(steps); i++)
        if (!(bytes[i] = printStep(compiler, i, steps[i])))
            return 1;
    printf("[[maybe_unused]] static const struct { const uint8_t *data; size_t size; } adreno_steps[] = {\n");
    for (unsigned i = 0; i < std::size(steps); i++)
        printf("{adreno_step_%u, %zu},\n", i, bytes[i]);
    printf("};\n");
    return printBuilders(compiler, info.threadsize_base) ? 0 : 1;
}
