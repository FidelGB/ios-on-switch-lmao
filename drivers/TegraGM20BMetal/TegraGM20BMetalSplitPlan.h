// SPDX-License-Identifier: MIT
#pragma once
#import "TegraGM20BMetalInternal.h"
#include "raster_area.h"
#include "rotation.h"

// The pipeline a draw of `state` takes
inline gm20b::Pipeline *nativeOf(const gm20b::RasterState &state)
{
    __unsafe_unretained SwitchMetalPipeline *pipeline = (__bridge SwitchMetalPipeline *)state.pipeline;
    auto *variant = static_cast<gm20b::Variant<gm20b::Pipeline> *>(state.nativeVariant);
    gm20b::Pipeline *drawn = variant                ? variant->value()
                             : state.nativePipeline ? static_cast<gm20b::Pipeline *>(state.nativePipeline)
                             : pipeline             ? pipeline->_raw
                                                    : nullptr;
    return drawn;
}

// The colors the pass's draws bind as storage images, and of those as 2D arrays (gm20b::PassDesc::storageMask,
// arrayedStorageMask)
__attribute__((objc_externally_retained)) inline void passStorageMasks(SwitchMetalCommandBuffer *cb, size_t begin,
                                                                       gm20b::PassDesc &p, bool own = false)
{
    const void *lastPipe = nullptr, *lastNative = nullptr, *lastVar = nullptr;
    gm20b::Pipeline *lastDrawn = nullptr;
    bool haveLast = false;
    cb->_plan.forEachRasterGroup(
        begin,
        [&](const gm20b::RasterState &state, uint32_t) {
            gm20b::Pipeline *native = lastDrawn;
            if (!haveLast || state.pipeline != lastPipe || state.nativePipeline != lastNative ||
                state.nativeVariant != lastVar) {
                lastPipe = state.pipeline;
                lastNative = state.nativePipeline;
                lastVar = state.nativeVariant;
                native = lastDrawn = nativeOf(state);
                haveLast = true;
            }
            if (native) {
                p.storageMask |= native->storageBits;
                if (native->fetchBits)
                    p.mayFetch = true;
                if (native->storageBits && gm20b::layeredRecord(native->rec->arrayLengthWord))
                    p.arrayedStorageMask |= native->storageBits;
            } else {
                p.mayFetch = true;
            }
        },
        own);
}

inline void splitPassArea(const SwitchMetalPass &pass, uint32_t &areaW, uint32_t &areaH, bool &turned)
{
    areaW = 0;
    areaH = 0;
    turned = false;
    const auto consider = [&](const gm20b::Texture &t, NSUInteger level) {
        const auto mipSide = [level](uint32_t s) {
            return level < 32 ? std::max(s >> level, 1u) : 1u;
        };
        uint32_t w = mipSide(t.width), h = mipSide(t.height);
        if (t.rotation) {
            const gm20b::Rotation r = gm20b::frameOf(t);
            w = mipSide(r.width);
            h = mipSide(r.height);
            turned = true;
        }
        areaW = areaW ? std::min(areaW, w) : w;
        areaH = areaH ? std::min(areaH, h) : h;
    };
    const uint8_t mask = pass.colorMask ? pass.colorMask : 0xffu;
    for (uint8_t m = mask; m; m &= uint8_t(m - 1)) {
        const unsigned j = unsigned(__builtin_ctz(m));
        if (__unsafe_unretained SwitchMetalTexture *t = (SwitchMetalTexture *)pass.color[j].texture)
            consider(t->_raw, pass.color[j].level);
    }
    if (__unsafe_unretained SwitchMetalTexture *z = (SwitchMetalTexture *)pass.depth)
        consider(z->_raw, pass.zeta[0].texture ? pass.zeta[0].level : pass.zeta[1].level);
    if (pass.width) {
        const uint32_t pw = uint32_t(std::min<NSUInteger>(pass.width, UINT32_MAX));
        areaW = areaW ? std::min(areaW, pw) : pw;
    }
    if (pass.height) {
        const uint32_t ph = uint32_t(std::min<NSUInteger>(pass.height, UINT32_MAX));
        areaH = areaH ? std::min(areaH, ph) : ph;
    }
}

__attribute__((objc_externally_retained)) inline void planSplitPrograms(SwitchMetalCommandBuffer *cb, size_t begin,
                                                                        gm20b::RenderEncoder &encoder, bool own = false)
{
    SWITCH_METAL_ENCODE_SPAN(SplitPlan);
#if !defined(SWITCH_DEBUG) || SWITCH_DEBUG
    if (cb->_forceWholePrograms) {
        encoder.beginSplitPlan();
        encoder.setSplitPlanScannedTo(SIZE_MAX);
        return;
    }
#endif
    if (begin < encoder.splitPlanScannedTo())
        return;
    encoder.beginSplitPlan();
    bool added = false;
    const auto planCandidate = [&](gm20b::Pipeline *cand, uint32_t draws, uint64_t pixels, const void *owner) {
        if (!cand)
            return;
        if (__atomic_load_n(&cand->splitSource, __ATOMIC_ACQUIRE)) {
            encoder.addSplitCandidates(cand, draws, pixels, owner);
            added = true;
        }
    };
    const auto addPass = [&](size_t passAt, uint32_t areaW, uint32_t areaH, bool turned, bool ownRead) {
        const void *lastPipe = nullptr, *lastNative = nullptr, *lastVar = nullptr;
        gm20b::Pipeline *lastDrawn = nullptr;
        const gm20b::SplitSource *lastSource = nullptr;
        bool haveLast = false;
        cb->_plan.forEachRasterGroupArea(
            passAt,
            [&](const gm20b::RasterState &state, uint32_t draws, bool scissorBounded, uint32_t maxScissorPixels) {
                if (!haveLast || state.pipeline != lastPipe || state.nativePipeline != lastNative ||
                    state.nativeVariant != lastVar) {
                    lastPipe = state.pipeline;
                    lastNative = state.nativePipeline;
                    lastVar = state.nativeVariant;
                    lastDrawn = nativeOf(state);
                    lastSource = lastDrawn ? __atomic_load_n(&lastDrawn->splitSource, __ATOMIC_ACQUIRE) : nullptr;
                    haveLast = true;
                }
                if (!lastDrawn)
                    return;
                uint64_t pixels = gm20b::rasterPixelLimit(state, areaW, areaH);
                if (scissorBounded && uint64_t(maxScissorPixels) < pixels)
                    pixels = maxScissorPixels;
                if (lastSource && !(turned && lastDrawn->turnedVariant)) {
                    encoder.addSplitCandidates(lastDrawn, draws, pixels, lastDrawn);
                    added = true;
                }
                if (const gm20b::VariantTable *vt = __atomic_load_n(&lastDrawn->variantTable, __ATOMIC_ACQUIRE)) {
                    for (const auto &vp : vt->pipelines)
                        planCandidate(vp.get(), draws, pixels, lastDrawn);
                }
                if (lastDrawn->storageBits) {
                    planCandidate(__atomic_load_n(&lastDrawn->fetchFree, __ATOMIC_ACQUIRE), draws, pixels, lastDrawn);
                    planCandidate(__atomic_load_n(&lastDrawn->blendTwin, __ATOMIC_ACQUIRE), draws, pixels, lastDrawn);
                    planCandidate(__atomic_load_n(&lastDrawn->barrierTwin, __ATOMIC_ACQUIRE), draws, pixels, lastDrawn);
                }
            },
            ownRead);
    };
    if (own) {
        size_t segEnd = cb->_plan.size();
        if (cb->_segNext < cb->_segs.size()) {
            const size_t to = cb->_segs[cb->_segNext].to;
            if (to > begin && to < segEnd)
                segEnd = to;
        }
        for (size_t k = begin; k < segEnd;) {
            const Op op = cb->_plan.ownOperation(k).op;
            if (op == OpRender) {
                if (k == begin) {
                    addPass(k, encoder.areaWidth(), encoder.areaHeight(), encoder.turned(), true);
                } else {
                    const SwitchMetalPass &pass = cb->_passes.own(cb->_plan.ownBegin(k).pass);
                    uint32_t areaW = 0, areaH = 0;
                    bool passTurned = false;
                    splitPassArea(pass, areaW, areaH, passTurned);
                    addPass(k, areaW, areaH, passTurned, true);
                }
            }
            const size_t next = SwitchMetalCommandPlan::isEncoderBegin(op) ? cb->_plan.ownBegin(k).end : k + 1;
            k = next > k ? next : k + 1;
        }
        if (added)
            encoder.finishSplitPlan();
        encoder.setSplitPlanScannedTo(segEnd);
    } else {
        addPass(begin, encoder.areaWidth(), encoder.areaHeight(), encoder.turned(), false);
        if (added)
            encoder.finishSplitPlan();
        encoder.setSplitPlanScannedTo(cb->_plan.begin(begin).end);
    }
}
