//
//  Shaders.metal
//  Stray Scanner
//
//  Created by Kenneth Blomqvist on 11/28/20.
//  Copyright © 2020 Stray Robots. All rights reserved.
//

#include <metal_stdlib>
#import "ShaderTypes.h"

using namespace metal;

constant float MinDepth = 0.05;
constant float InvMaxDepth = 1.0 / 10.0;
constant float InvE3 = 1.0 / (M_E_F * M_E_F * M_E_F);

struct VertexIn {
    float2 vertexCoordinates [[attribute(0)]]; // Position index 0.
    float2 textureCoordinates [[attribute(1)]]; // Texture coordinate index 1.
};

struct VertexOut {
    float4 vertexCoordinate [[position]];
    float2 textureCoordinate;
};

struct ImageColorOut {
    float4 color;
    float2 textureCoordinate;
};

vertex VertexOut drawRectangle(const device VertexIn* vertexIn[[ buffer(0) ]],
    uint vertexIndex [[ vertex_id ]]) {
    VertexOut out;
    VertexIn v = vertexIn[vertexIndex];
    out.vertexCoordinate = float4(v.vertexCoordinates, 0.0, 1.0);
    out.textureCoordinate = v.textureCoordinates;
    return out;
}

fragment half4 displayTexture(VertexOut in [[stage_in]],
                            texture2d<float, access::sample> capturedImageTextureY [[ texture(kTextureIndexY) ]],
                            texture2d<float, access::sample> capturedImageTextureCbCr [[ texture(kTextureIndexCbCr) ]]) {

    constexpr sampler colorSampler(address::clamp_to_edge, filter::linear);

    half4 ycbcr = half4(half(capturedImageTextureY.sample(colorSampler, in.textureCoordinate).r),
                        half2(capturedImageTextureCbCr.sample(colorSampler, in.textureCoordinate).rg), 1.0);

    const half4x4 ycbcrToRGBTransform = half4x4(
        half4(+1.0000f, +1.0000f, +1.0000f, +0.0000f),
        half4(+0.0000f, -0.3441f, +1.7720f, +0.0000f),
        half4(+1.4020f, -0.7141f, +0.0000f, +0.0000f),
        half4(-0.7010f, +0.5291f, -0.8860f, +1.0000f)
    );

    return ycbcrToRGBTransform * ycbcr;
}

fragment half4 depthFragment(VertexOut in [[stage_in]], depth2d<float, access::sample> depthFrame [[ texture(0) ]]) {
    constexpr sampler depthSampler(address::clamp_to_edge, filter::bicubic);
    float depth = depthFrame.sample(depthSampler, in.textureCoordinate);

    depth = max(depth - MinDepth, 0.0);
    depth = min(depth * InvMaxDepth, M_E_F - InvE3);
    half clamped = 0.1 + (1.0 - (log(InvE3 + depth) + 3.0) / 4.0) * 0.8;
    return half4(clamped, clamped, clamped, 1.0);
}

// The camera image with the depth laid over it as colour: near is red, then yellow, green,
// and blue at 10 m and beyond. The image stays visible underneath.
fragment half4 depthOverlayFragment(VertexOut in [[stage_in]],
                            texture2d<float, access::sample> capturedImageTextureY [[ texture(kTextureIndexY) ]],
                            texture2d<float, access::sample> capturedImageTextureCbCr [[ texture(kTextureIndexCbCr) ]],
                            depth2d<float, access::sample> depthFrame [[ texture(2) ]],
                            constant float &strength [[ buffer(0) ]]) {
    constexpr sampler colorSampler(address::clamp_to_edge, filter::linear);
    constexpr sampler depthSampler(address::clamp_to_edge, filter::linear);

    half4 ycbcr = half4(half(capturedImageTextureY.sample(colorSampler, in.textureCoordinate).r),
                        half2(capturedImageTextureCbCr.sample(colorSampler, in.textureCoordinate).rg), 1.0);
    const half4x4 ycbcrToRGBTransform = half4x4(
        half4(+1.0000f, +1.0000f, +1.0000f, +0.0000f),
        half4(+0.0000f, -0.3441f, +1.7720f, +0.0000f),
        half4(+1.4020f, -0.7141f, +0.0000f, +0.0000f),
        half4(-0.7010f, +0.5291f, -0.8860f, +1.0000f)
    );
    half4 image = ycbcrToRGBTransform * ycbcr;

    // The same logarithmic scale as the grey depth view: 0 near, 1 far.
    float depth = depthFrame.sample(depthSampler, in.textureCoordinate);
    depth = max(depth - MinDepth, 0.0);
    depth = min(depth * InvMaxDepth, M_E_F - InvE3);
    float far = clamp((log(InvE3 + depth) + 3.0) / 4.0, 0.0, 1.0);
    // Hue from red (near) to blue (far), full saturation.
    float h = far * 4.0;   // 0 red, 1 yellow, 2 green, 3 cyan, 4 blue
    float3 tint = clamp(float3(2.0 - h, min(h, 4.0 - h), h - 2.0), 0.0, 1.0);
    float3 mixed = mix(float3(image.rgb), tint, strength);
    return half4(half3(mixed), 1.0);
}

// MARK: - Point tracker on the GPU (LiveTracker.swift, switch "Points followed on the GPU")
//
// The image pyramid and Lucas-Kanade of LiveTracker, step for step: the same samples, gradients,
// window, levels, iterations, stop and rejections as `LiveTracker.lucasKanade` and `follow`. Each
// pixel is computed with the same operations in the same order (no fused multiply-add, no fast
// maths below), so the pyramid comes out as on the processor; what differs is the order in which
// the sums over a window are added (a tree here, one after another there), so a followed point
// can differ in the last digits. One thread group per point; one thread per pixel of the window.
// The two structs are mirrored in TrackerGPU (LiveTracker.swift).

#pragma METAL fp math_mode(safe)
#pragma METAL fp contract(off)

struct KltLevel {
    uint offset;     // first value of the level in the pyramid's buffer
    int width;
    int height;
    float scale;     // working resolution / this level
};

struct KltParams {
    int window;      // odd
    int iterations;
    int levels;
    float minTexture;
    float insideWidth;   // a followed point must lie inside this picture, `border` from its edges
    float insideHeight;
    float border;
    int count;       // points
};

// Two floats as one number of twice the precision: the box sums come out as the processor's,
// which adds them in double precision (exact for these pictures), rounded once.
static inline void klt_add(thread float &hi, thread float &lo, float v) {
    float s = hi + v;
    float b = s - hi;
    lo += (hi - (s - b)) + (v - b);
    hi = s;
}

// Sums over a row, `radius` to each side and cut at the edges.
kernel void klt_rows(device const float *src [[buffer(0)]],
                     device float2 *rows [[buffer(1)]],
                     constant int3 &size [[buffer(2)]],          // width, height, radius
                     uint2 g [[thread_position_in_grid]]) {
    int w = size.x, h = size.y, r = size.z, x = int(g.x), y = int(g.y);
    if (x >= w || y >= h) return;
    int x0 = max(0, x - r), x1 = min(w, x + r + 1);
    float hi = 0, lo = 0;
    for (int i = x0; i < x1; i++) klt_add(hi, lo, src[y * w + i]);
    rows[y * w + x] = float2(hi, lo);
}

// The picture divided by its local mean (GrayImage.gainNormalised), into level 0.
kernel void klt_gain(device const float *src [[buffer(0)]],
                     device const float2 *rows [[buffer(1)]],
                     device float *dst [[buffer(2)]],
                     constant int3 &size [[buffer(3)]],
                     uint2 g [[thread_position_in_grid]]) {
    int w = size.x, h = size.y, r = size.z, x = int(g.x), y = int(g.y);
    if (x >= w || y >= h) return;
    int y0 = max(0, y - r), y1 = min(h, y + r + 1);
    int x0 = max(0, x - r), x1 = min(w, x + r + 1);
    float hi = 0, lo = 0;
    for (int j = y0; j < y1; j++) {
        float2 p = rows[j * w + x];
        klt_add(hi, lo, p.x);
        lo += p.y;
    }
    float mean = (hi + lo) / float((y1 - y0) * (x1 - x0));
    dst[y * w + x] = min(255.0f, 96.0f * (src[y * w + x] + 8.0f) / (mean + 8.0f));
}

// One level from the one above (GrayImage.halved).
kernel void klt_halve(device float *pyramid [[buffer(0)]],
                      constant int4 &size [[buffer(1)]],          // source offset, source width, offset, width
                      constant int &height [[buffer(2)]],
                      uint2 g [[thread_position_in_grid]]) {
    int x = int(g.x), y = int(g.y);
    if (x >= size.w || y >= height) return;
    int a = size.x + (2 * y) * size.y + 2 * x;
    pyramid[size.z + y * size.w + x] = 0.25f * (pyramid[a] + pyramid[a + 1] + pyramid[a + size.y] + pyramid[a + size.y + 1]);
}

// LiveTracker.sample: bilinear.
static inline float klt_sample(device const float *p, int width, float x, float y) {
    int x0 = int(x), y0 = int(y);
    float ax = x - float(x0), ay = y - float(y0);
    int i = y0 * width + x0;
    float top = p[i] + ax * (p[i + 1] - p[i]);
    float bottom = p[i + width] + ax * (p[i + width + 1] - p[i + width]);
    return top + ay * (bottom - top);
}

// The sum over the thread group, the same in every thread. `size` is a power of two.
static inline float3 klt_sum(float3 v, threadgroup float3 *buf, uint tid, uint size) {
    buf[tid] = v;
    threadgroup_barrier(mem_flags::mem_threadgroup);
    for (uint s = size / 2; s > 0; s >>= 1) {
        if (tid < s) buf[tid] += buf[tid + s];
        threadgroup_barrier(mem_flags::mem_threadgroup);
    }
    float3 r = buf[0];
    threadgroup_barrier(mem_flags::mem_threadgroup);
    return r;
}

// LiveTracker.lucasKanade on one level. Every thread takes the same branches, since every
// test is on numbers all threads share.
static bool klt_lucasKanade(device const float *a, int aw, int ah, device const float *b, int bw, int bh,
                            float2 p, thread float2 &q, constant KltParams &prm,
                            threadgroup float3 *buf, uint tid, uint size) {
    int n = prm.window, hw = n / 2;
    float margin = float(hw + 2);
    float wa = float(aw), ha = float(ah);
    if (!(p.x >= margin && p.y >= margin && p.x < wa - margin - 1 && p.y < ha - margin - 1)) return false;
    bool mine = tid < uint(n * n);
    int i = int(tid) % n, j = int(tid) / n;
    float tpl = 0, gx = 0, gy = 0;
    if (mine) {
        // The pixel of the window and its four neighbours, at the same places as the patch.
        float x = p.x + float(i - hw), y = p.y + float(j - hw);
        tpl = klt_sample(a, aw, x, y);
        gx = 0.5f * (klt_sample(a, aw, p.x + float(i + 1 - hw), y) - klt_sample(a, aw, p.x + float(i - 1 - hw), y));
        gy = 0.5f * (klt_sample(a, aw, x, p.y + float(j + 1 - hw)) - klt_sample(a, aw, x, p.y + float(j - 1 - hw)));
    }
    float3 g = klt_sum(float3(gx * gx, gx * gy, gy * gy), buf, tid, size);
    float gxx = g.x, gxy = g.y, gyy = g.z;
    float det = gxx * gyy - gxy * gxy;
    float trace = gxx + gyy;
    float minEig = 0.5f * (trace - precise::sqrt(trace * trace - 4 * det)) / float(n * n);
    if (!(minEig > prm.minTexture && det > 1e-9f)) return false;
    float wb = float(bw), hb = float(bh);
    for (int it = 0; it < prm.iterations; it++) {
        if (!(q.x >= margin && q.y >= margin && q.x < wb - margin - 1 && q.y < hb - margin - 1)) return false;
        float e = 0;
        if (mine) e = klt_sample(b, bw, q.x + float(i - hw), q.y + float(j - hw)) - tpl;
        float3 s = klt_sum(float3(e * gx, e * gy, 0), buf, tid, size);
        float dx = -(gyy * s.x - gxy * s.y) / det;
        float dy = -(gxx * s.y - gxy * s.x) / det;
        q.x += dx;
        q.y += dy;
        if (dx * dx + dy * dy < 0.0009f) break;
    }
    return true;
}

// LiveTracker.follow: coarse level first.
static bool klt_follow_levels(device const float *pa, constant KltLevel *la, device const float *pb, constant KltLevel *lb,
                              float2 point, float2 start, thread float2 &q, constant KltParams &prm,
                              threadgroup float3 *buf, uint tid, uint size) {
    q = start;
    for (int level = prm.levels - 1; level >= 0; level--) {
        float s = la[level].scale;
        float2 r = q / s;
        if (!klt_lucasKanade(pa + la[level].offset, la[level].width, la[level].height,
                             pb + lb[level].offset, lb[level].width, lb[level].height, point / s, r, prm, buf, tid, size)) return false;
        q = r * s;
    }
    return true;
}

// One point from picture A into picture B and back, as LiveTracker does it: the way back only
// if the point arrived inside the picture. status: 0 both ways found, 1 lost on the way there,
// 2 arrived outside, 3 lost on the way back.
kernel void klt_follow(device const float *pa [[buffer(0)]],
                       device const float *pb [[buffer(1)]],
                       constant KltLevel *la [[buffer(2)]],
                       constant KltLevel *lb [[buffer(3)]],
                       constant KltParams &prm [[buffer(4)]],
                       device const float4 *jobs [[buffer(5)]],      // the point, where to start
                       device float4 *found [[buffer(6)]],           // where it arrived, where it came back to
                       device int *status [[buffer(7)]],
                       uint job [[threadgroup_position_in_grid]],
                       uint tid [[thread_index_in_threadgroup]],
                       uint size [[threads_per_threadgroup]]) {
    threadgroup float3 buf[1024];
    if (int(job) >= prm.count) return;
    float4 v = jobs[job];
    float2 q = 0, back = 0;
    int st = 0;
    float bd = prm.border;
    if (!klt_follow_levels(pa, la, pb, lb, v.xy, v.zw, q, prm, buf, tid, size)) st = 1;
    else if (!(q.x >= bd && q.x < prm.insideWidth - bd && q.y >= bd && q.y < prm.insideHeight - bd)) st = 2;
    else if (!klt_follow_levels(pb, lb, pa, la, q, v.xy, back, prm, buf, tid, size)) st = 3;
    if (tid == 0) {
        found[job] = float4(q, back);
        status[job] = st;
    }
}
