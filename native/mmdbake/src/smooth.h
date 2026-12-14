// Post-bake temporal smoothing for physics bones.
//
// Why: jitter on hair / skirt chains is the highest-frequency component of the baked
// motion. A 3-tap low-pass removes most of it without touching the solve (zero cost in
// the physics step) and without moving the motion anywhere near as much as raising the
// solver iteration count would.
//
// Applied only to bones with a non-zero physType: animation-driven bones have no jitter
// to remove, and smoothing them would quietly blur the input motion.
#ifndef MMDB_SMOOTH_H_
#define MMDB_SMOOTH_H_

#include <cmath>
#include <cstring>
#include <vector>

// all: [frameCount][boneCount*7] floats, q.w q.x q.y q.z t.x t.y t.z
// w:   0 = no-op, 1 = full replacement by the neighbour average. Endpoints keep their
//      original value so clips do not get pulled flat at the first/last frame.
// returns the number of physics bones that were smoothed.
inline size_t SmoothPhysicsFrames(std::vector<float>& all, int frameCount, size_t boneCount,
                                  const std::vector<unsigned char>& physType, float w)
{
    if (w <= 0.0f || frameCount < 3 || all.empty()) return 0;
    const size_t stride = boneCount * 7;

    // 1) Unify quaternion hemispheres. q and -q are the same rotation, so a sign flip
    //    between neighbouring frames would make the component-wise average meaningless.
    for (size_t b = 0; b < boneCount; b++)
    {
        if (!physType[b]) continue;
        for (int f = 1; f < frameCount; f++)
        {
            float* q = &all[(size_t)f * stride + b * 7];
            const float* p = &all[(size_t)(f - 1) * stride + b * 7];
            float d = q[0] * p[0] + q[1] * p[1] + q[2] * p[2] + q[3] * p[3];
            if (d < 0.0f) { q[0] = -q[0]; q[1] = -q[1]; q[2] = -q[2]; q[3] = -q[3]; }
        }
    }

    // 2) x' = x + w * (0.5*(prev + next) - x), computed from the unsmoothed neighbours into a
    //    copy so the filter stays symmetric instead of degenerating into a one-sided one.
    std::vector<float> out(all.size());
    std::memcpy(out.data(), all.data(), sizeof(float) * all.size());
    size_t n = 0;
    for (size_t b = 0; b < boneCount; b++)
    {
        if (!physType[b]) continue;
        n++;
        for (int f = 1; f < frameCount - 1; f++)
        {
            const float* pv = &all[(size_t)(f - 1) * stride + b * 7];
            const float* cu = &all[(size_t)f * stride + b * 7];
            const float* nx = &all[(size_t)(f + 1) * stride + b * 7];
            float* dst = &out[(size_t)f * stride + b * 7];
            for (int k = 0; k < 4; k++)
            {
                float avg = 0.5f * (pv[k] + nx[k]);
                dst[k] = cu[k] + w * (avg - cu[k]);
            }
            float len = std::sqrt(dst[0] * dst[0] + dst[1] * dst[1] + dst[2] * dst[2] + dst[3] * dst[3]);
            if (len > 1e-8f) { dst[0] /= len; dst[1] /= len; dst[2] /= len; dst[3] /= len; }
            for (int k = 4; k < 7; k++)
            {
                float avg = 0.5f * (pv[k] + nx[k]);
                dst[k] = cu[k] + w * (avg - cu[k]);
            }
        }
    }
    all.swap(out);
    return n;
}

#endif   // MMDB_SMOOTH_H_