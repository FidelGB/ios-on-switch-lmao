// SPDX-License-Identifier: MIT
// A pass's reads and writes for rule barrier.pass_pixel (pass_hazard.h): what TegraGM20BMetalEncode found in its recording
// (its samples and named uses), with the targets, depth and area the encoder holds; a memoryless target's backing as its
// scratch. A pass the encode never described, one rendered through shadow images, a memoryless target with no backing of
// the pass's or a turned plane, or one whose storage forms read and write a target through the SMs' data cache (which
// only the drain drops; no held cell drew one), is unknown and keeps the drain.
#pragma once

namespace gm20b {

const PassUses &RenderEncoder::passUses()
{
    PassUses &uses = planned_;
    uses.vertexSamples = vertexSamples_;
    uses.areaWidth = areaW_;
    uses.areaHeight = areaH_;
    uses.depthStencil = pass_.depthStencil.texture != nullptr;
    if (pass_.depthStencil.texture)
        uses.depth = hazardImage(*pass_.depthStencil.texture);
    if (cb_->passBufferWrites_ || passShaderWrites_ || uses.shaderWrites || separate_.depth || separate_.stencil)
        uses.known = false;
    for (uint32_t j = 0; j < pass_.count && j < 8 && uses.known; j++) {
        const Texture *t = pass_.color[j].texture;
        if (!t)
            continue;
        if (shadowOf_[j] || (t->memoryless && !memoryless_[j]))
            uses.known = false;
        else if (memoryless_[j])
            uses.scratchWrite(hazardImage(*t));
        else {
            HazardImage image = hazardImage(*t);
            const Texture *owner = pass_.color[j].image ? pass_.color[j].image : t;
            if (owner->chain && owner->layers == 1 && owner->depth == 1) {
                const uint32_t level = pass_.color[j].level;
                if (const uint64_t span = mipLevelRangeBytes(owner->chain->layout, level, 1)) {
                    image.va = owner->chain->va + owner->chain->layout.level[level].offset;
                    image.bytes = span;
                }
            } else if (t->view && t->blockLinear && !t->span.bytes && uses.colorWriteBytes[j] &&
                       uses.colorWriteBytes[j] < image.bytes) {
                image.bytes = uses.colorWriteBytes[j];
            }
            if (pass_.storageMask >> j & 1)
                image.plain = false;
            uses.write(image);
        }
    }
    return uses;
}

PassForm RenderEncoder::passRule(BarrierEngine before, const PassUses &uses) const
{
    if (before != BarrierEngine::ThreeD)
        return PassForm::Today;
    if (passesIndependent(cb_->scratch_->chain, uses))
        return PassForm::None;
    return pixelBarrierHolds(cb_->scratch_->chain, uses) ? PassForm::PixelOrdered : PassForm::Today;
}

}  // namespace gm20b
