// ============================================================================
//  tinycast.h - TinyCast time-series foundation model, streaming port for ESP32
//
//  Model : raws-labs/tinycast (Armin Steinhauser, 2026), Apache-2.0
//          146,505 pretrained parameters, zero-shot, 2048-step context,
//          48-step horizon, 9 quantiles.  https://arxiv.org/abs/2608.15767
//  Port  : the encoder is causal, so instead of holding all 2048 x 64
//          activations for every layer we walk through time and keep only the
//          2*dilation past vectors each layer needs, stored as INT8
//          (6 bit for the three deepest layers, which hold 88 % of them).
//          Weights are INT8 per output channel and stay in flash.
//
//  This file has no Arduino dependency: it also compiles on a PC for testing.
// ============================================================================
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#ifdef ESP_PLATFORM
#include <esp_heap_caps.h>
#endif

#ifndef TC_HEAP_RESERVE
#define TC_HEAP_RESERVE 20000   // RAM always left free for Wi-Fi
#endif
#define TC_L 2048   // context steps
#define TC_H 48     // forecast steps
#define TC_D 64     // channels
#define TC_K 4      // max. number of periods
#define TC_NB 16    // phase bins
#define TC_Q 9      // quantiles 0.1 ... 0.9
#define TC_PE (2 * TC_K + 5)

struct TcMat {        // y = W x + b,  W = w * s[row]
  const int8_t* w;
  const float* s;
  const float* b;
  uint16_t rows, cols;
};
struct TcBlock {      // depthwise conv + pointwise conv + 2 RMSNorm
  TcMat dw, pw;
  const float *n1, *n2;
};
struct TcModel {
  TcMat in, encUp, encDown, phaseMix, query, decUp, decDown, out, fcIn, fcUp, fcDown, fcOut;
  const float* decNorm;
  const TcBlock* enc;   // 10 blocks, dilation 1..512
  const TcBlock* fc;    // 6 blocks, dilation 1..32
};

struct TcForecast {
  float q10[TC_H], q50[TC_H], q90[TC_H];
  int period;           // strongest period found (steps), 0 = none
};

typedef float (*TcInput)(int i, void* ctx);   // i = 0 (oldest) ... 2047 (now)
typedef void (*TcYield)();                    // called often, to feed the RTOS

namespace tcx {

static const int PAGE_VECS = 64;              // small pages survive heap fragmentation

// Ring pages are only touched as 32-bit words, so spare IRAM can be used too.
inline uint32_t* pageAlloc(size_t n) {
#ifdef ESP_PLATFORM
  void* p = heap_caps_malloc(n, MALLOC_CAP_EXEC | MALLOC_CAP_32BIT);
  if (!p && heap_caps_get_free_size(MALLOC_CAP_8BIT) > n + TC_HEAP_RESERVE) p = heap_caps_malloc(n, MALLOC_CAP_8BIT);
  return (uint32_t*)p;
#else
  return (uint32_t*)malloc(n);
#endif
}

struct Store {                                // growable array of compressed vectors
  uint32_t* page[16];
  int pages = 0;
  bool six = false;                           // 6 instead of 8 bits per value
  int words() const { return (six ? 12 : 16) + 1; }     // values + 1 float scale
  bool alloc(int vecs, bool sixBit = false) {
    six = sixBit;
    int want = (vecs + PAGE_VECS - 1) / PAGE_VECS;
    for (pages = 0; pages < want; pages++) {
      int left = vecs - pages * PAGE_VECS;                // the last page is cut to size
      page[pages] = pageAlloc((left < PAGE_VECS ? left : PAGE_VECS) * words() * 4);
      if (!page[pages]) { release(); return false; }
    }
    return true;
  }
  void release() { while (pages > 0) free(page[--pages]); }
  volatile uint32_t* at(int i) { return page[i / PAGE_VECS] + (i % PAGE_VECS) * words(); }
  void put(int i, const float* x) {
    const float top = six ? 31.0f : 127.0f;
    float m = 1e-12f;
    for (int c = 0; c < TC_D; c++) { float a = fabsf(x[c]); if (a > m) m = a; }
    float inv = top / m, sc = m / top;
    uint32_t buf[17];
    int8_t q[TC_D];
    for (int c = 0; c < TC_D; c++) { float v = x[c] * inv; q[c] = (int8_t)(v >= 0 ? v + 0.5f : v - 0.5f); }
    const int n = words();
    if (six) {
      uint8_t* o = (uint8_t*)buf;
      for (int c = 0; c < TC_D; c += 4, o += 3) {
        uint32_t w = (q[c] & 63) | (q[c + 1] & 63) << 6 | (q[c + 2] & 63) << 12 | (uint32_t)(q[c + 3] & 63) << 18;
        o[0] = w; o[1] = w >> 8; o[2] = w >> 16;
      }
    } else memcpy(buf, q, TC_D);
    memcpy(&buf[n - 1], &sc, 4);
    volatile uint32_t* d = at(i);
    for (int k = 0; k < n; k++) d[k] = buf[k];
  }
  float get(int i, int8_t* q) {               // returns the scale
    uint32_t buf[17];
    const int n = words();
    volatile uint32_t* s = at(i);
    for (int k = 0; k < n; k++) buf[k] = s[k];
    if (six) {
      const uint8_t* p = (const uint8_t*)buf;
      for (int c = 0; c < TC_D; c += 4, p += 3) {
        uint32_t w = p[0] | p[1] << 8 | (uint32_t)p[2] << 16;
        for (int j = 0; j < 4; j++) q[c + j] = (int8_t)((w >> (6 * j)) << 2) >> 2;
      }
    } else memcpy(q, buf, TC_D);
    float sc; memcpy(&sc, &buf[n - 1], 4);
    return sc;
  }
};

inline void matVec(const TcMat& m, const float* x, float* y) {
  int16_t q[256];
  float mx = 1e-12f;
  for (int i = 0; i < m.cols; i++) { float a = fabsf(x[i]); if (a > mx) mx = a; }
  float inv = 32767.0f / mx, sx = mx / 32767.0f;
  for (int i = 0; i < m.cols; i++) { float v = x[i] * inv; q[i] = (int16_t)(v >= 0 ? v + 0.5f : v - 0.5f); }
  const int8_t* w = m.w;
  for (int r = 0; r < m.rows; r++) {
    int32_t acc = 0;
    int i = 0;
    for (; i + 4 <= m.cols; i += 4, w += 4)
      acc += w[0] * q[i] + w[1] * q[i + 1] + w[2] * q[i + 2] + w[3] * q[i + 3];
    for (; i < m.cols; i++) acc += *w++ * q[i];
    y[r] = (float)acc * sx * m.s[r] + m.b[r];
  }
}

inline void rmsNorm(float* x, const float* g) {
  float s = 0;
  for (int c = 0; c < TC_D; c++) s += x[c] * x[c];
  float k = 1.0f / sqrtf(s / TC_D + 1.1920929e-07f);
  for (int c = 0; c < TC_D; c++) x[c] *= k * g[c];
}

inline void swigluAdd(const TcMat& up, const TcMat& down, float* x) {   // x += FFN(x)
  float u[2 * TC_D], v[TC_D];
  matVec(up, x, u);
  for (int c = 0; c < TC_D; c++) v[c] = u[c] / (1.0f + expf(-u[c])) * u[TC_D + c];
  matVec(down, v, u);
  for (int c = 0; c < TC_D; c++) x[c] += u[c];
}

// One time step through one dilated block. 'ring' holds the last 2*d inputs.
inline void blockStep(const TcBlock& b, const TcMat& up, const TcMat& down, Store& ring, int d, int t, float* x) {
  float y[TC_D], z[TC_D];
  int8_t a[TC_D], e[TC_D];
  int i0 = t % (2 * d), i1 = (t + d) % (2 * d);
  float s0 = t >= 2 * d ? ring.get(i0, a) : 0;      // x[t-2d]
  float s1 = t >= d ? ring.get(i1, e) : 0;          // x[t-d]
  const int8_t* w = b.dw.w;
  for (int c = 0; c < TC_D; c++, w += 3) {
    float v = w[2] * x[c];
    if (t >= 2 * d) v += w[0] * a[c] * s0;
    if (t >= d) v += w[1] * e[c] * s1;
    y[c] = v * b.dw.s[c] + b.dw.b[c];
  }
  ring.put(i0, x);
  matVec(b.pw, y, z);
  for (int c = 0; c < TC_D; c++) x[c] += z[c];
  rmsNorm(x, b.n1);
  swigluAdd(up, down, x);
  rmsNorm(x, b.n2);
}

inline void posEnc(int t, const int* per, float* o) {
  for (int k = 0; k < TC_K; k++) {
    if (per[k] > 0) {
      float ph = 6.283185307f * (float)(t % per[k]) / (float)per[k];
      o[2 * k] = sinf(ph); o[2 * k + 1] = cosf(ph);
    } else o[2 * k] = o[2 * k + 1] = 0;
  }
  float d = (float)(t - (TC_L - 1)) / TC_L, a = fabsf(d);
  float* r = o + 2 * TC_K;
  r[0] = d;
  r[1] = (d > 0 ? 1.f : d < 0 ? -1.f : 0.f) * log1pf(a) / 0.69314718f;
  r[2] = expf(-0.5f * a); r[3] = expf(-2.f * a); r[4] = expf(-8.f * a);
}

inline int phaseBin(int t, int p) {
  if (p < 1) return 0;
  int b = (int)((float)(t % p) / (float)p * TC_NB);
  return b > TC_NB - 1 ? TC_NB - 1 : b;
}

inline void fft(float* re, float* im, int n) {       // radix-2, in place
  for (int i = 1, j = 0; i < n; i++) {
    int bit = n >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) { float a = re[i]; re[i] = re[j]; re[j] = a; a = im[i]; im[i] = im[j]; im[j] = a; }
  }
  for (int len = 2; len <= n; len <<= 1)
    for (int k = 0; k < len / 2; k++) {
      float an = -6.283185307f * k / len, wr = cosf(an), wi = sinf(an);
      for (int i = k; i < n; i += len) {
        int j = i + len / 2;
        float xr = re[j] * wr - im[j] * wi, xi = re[j] * wi + im[j] * wr;
        re[j] = re[i] - xr; im[j] = im[i] - xi; re[i] += xr; im[i] += xi;
      }
    }
}

// Significant periods from the normalised periodogram (no learned weights).
inline bool findPeriods(TcInput in, void* ctx, float lo, float inv, int* per) {
  float* re = (float*)malloc(TC_L * sizeof(float));
  float* im = (float*)calloc(TC_L, sizeof(float));
  for (int k = 0; k < TC_K; k++) per[k] = 0;
  if (!re || !im) { free(re); free(im); return false; }
  float mean = 0;
  for (int i = 0; i < TC_L; i++) { re[i] = (in(i, ctx) - lo) * inv; mean += re[i]; }
  mean /= TC_L;
  for (int i = 0; i < TC_L; i++) re[i] -= mean;
  fft(re, im, TC_L);
  const int nb = TC_L / 2;
  float total = 0;
  for (int k = 1; k <= nb; k++) { re[k] = re[k] * re[k] + im[k] * im[k]; total += re[k]; }
  if (total < 1e-12f) total = 1e-12f;
  float thr = logf(nb / 0.05f) / nb, best[TC_K] = {0, 0, 0, 0};
  for (int k = 2; k < nb; k++) {              // period = 2048/k, from 1024 down to 2
    float p = re[k] / total;
    if (!(re[k] > re[k - 1] && re[k] > re[k + 1]) || p < thr) continue;
    for (int j = 0; j < TC_K; j++)
      if (p > best[j]) {
        for (int m = TC_K - 1; m > j; m--) { best[m] = best[m - 1]; per[m] = per[m - 1]; }
        best[j] = p; per[j] = (int)rintf((float)TC_L / k);
        break;
      }
  }
  free(re); free(im);
  return true;
}

struct Work {                                 // everything that lives on the heap
  Store ring[10], seed;
  float chunk[16][TC_D];
  float mean[TC_D], last[TC_D];
  float* fold[TC_K];
  int cnt[TC_K][TC_NB];
  void release() {
    for (auto& r : ring) r.release();
    seed.release();
    for (auto& f : fold) { free(f); f = nullptr; }
  }
};

inline bool run(const TcModel& M, TcInput in, void* ctx, TcForecast& out, TcYield yield, Work& W) {
  float lo = 1e30f, hi = -1e30f;
  for (int i = 0; i < TC_L; i++) { float v = in(i, ctx); if (v < lo) lo = v; if (v > hi) hi = v; }
  float range = hi - lo; if (range < 1e-5f) range = 1e-5f;
  float inv = 1.0f / range;
  int per[TC_K];
  if (!findPeriods(in, ctx, lo, inv, per)) return false;
  out.period = per[0];
  if (yield) yield();

  for (int l = 0; l < 10; l++) if (!W.ring[l].alloc(2 << l, l >= 7)) return false;
  if (!W.seed.alloc(128)) return false;
  for (int k = 0; k < TC_K; k++)
    if (per[k] > 0 && !(W.fold[k] = (float*)calloc(TC_NB * TC_D, sizeof(float)))) return false;

  float fillSum[TC_NB] = {0}, xSum = 0; int fillCnt[TC_NB] = {0};

  // ---- encoder: 16 steps at a time so that weights stay in the flash cache ----
  const int CH = 16;
  for (int t0 = 0; t0 < TC_L; t0 += CH) {
    for (int j = 0; j < CH; j++) {
      float f[1 + TC_PE];
      f[0] = (in(t0 + j, ctx) - lo) * inv;
      int b = phaseBin(t0 + j, per[0]);
      fillSum[b] += f[0]; fillCnt[b]++; xSum += f[0];
      posEnc(t0 + j, per, f + 1);
      matVec(M.in, f, W.chunk[j]);
    }
    for (int l = 0; l < 10; l++)
      for (int j = 0; j < CH; j++)
        blockStep(M.enc[l], M.encUp, M.encDown, W.ring[l], 1 << l, t0 + j, W.chunk[j]);
    for (int j = 0; j < CH; j++) {
      const float* h = W.chunk[j];
      int t = t0 + j;
      for (int c = 0; c < TC_D; c++) W.mean[c] += h[c] / TC_L;
      for (int k = 0; k < TC_K; k++) if (per[k] > 0) {
        int b = phaseBin(t, per[k]);
        W.cnt[k][b]++;
        float* s = W.fold[k] + b * TC_D;
        for (int c = 0; c < TC_D; c++) s[c] += h[c];
      }
      if (t >= TC_L - 128) W.seed.put(t - (TC_L - 128), h);
      if (t == TC_L - 1) memcpy(W.last, h, sizeof(W.last));
    }
    if (yield) yield();
  }
  for (auto& r : W.ring) r.release();

  // ---- decoder: continue a small causal conv from the past into the future ----
  for (int l = 0; l < 6; l++) if (!W.ring[l].alloc(2 << l)) return false;
  float z[TC_D];
  for (int t = 0; t < 128; t++) {
    int8_t q[TC_D]; float s = W.seed.get(t, q);
    for (int c = 0; c < TC_D; c++) z[c] = q[c] * s;
    for (int l = 0; l < 6; l++) blockStep(M.fc[l], M.fcUp, M.fcDown, W.ring[l], 1 << l, t, z);
    if (yield && t % 16 == 15) yield();
  }
  for (int h = 0; h < TC_H; h++) {
    int t = TC_L + h;
    float f[1 + TC_PE], g[TC_K * TC_D], qi[TC_PE + 3 * TC_D], q[TC_D], y[TC_Q];
    int b = phaseBin(t, per[0]);
    f[0] = fillCnt[b] ? fillSum[b] / fillCnt[b] : xSum / TC_L;
    posEnc(t, per, f + 1);
    matVec(M.fcIn, f, z);
    for (int l = 0; l < 6; l++) blockStep(M.fc[l], M.fcUp, M.fcDown, W.ring[l], 1 << l, 128 + h, z);
    for (int k = 0; k < TC_K; k++) {
      int pb = phaseBin(t, per[k]);
      for (int c = 0; c < TC_D; c++)
        g[k * TC_D + c] = (per[k] > 0 && W.cnt[k][pb]) ? W.fold[k][pb * TC_D + c] / W.cnt[k][pb] : W.mean[c];
    }
    memcpy(qi, f + 1, sizeof(float) * TC_PE);
    memcpy(qi + TC_PE, W.mean, sizeof(W.mean));
    memcpy(qi + TC_PE + TC_D, W.last, sizeof(W.last));
    matVec(M.phaseMix, g, qi + TC_PE + 2 * TC_D);
    matVec(M.query, qi, q);
    float zo[TC_D];
    matVec(M.fcOut, z, zo);
    for (int c = 0; c < TC_D; c++) q[c] += zo[c];
    swigluAdd(M.decUp, M.decDown, q);
    rmsNorm(q, M.decNorm);
    matVec(M.out, q, y);
    for (int i = 0; i < TC_Q; i++) {
      if (y[i] > 5) y[i] = 5;
      if (y[i] < -5) y[i] = -5;
      for (int j = i; j > 0 && y[j] < y[j - 1]; j--) { float a = y[j]; y[j] = y[j - 1]; y[j - 1] = a; }
    }
    out.q10[h] = y[0] * range + lo; out.q50[h] = y[4] * range + lo; out.q90[h] = y[8] * range + lo;
    if (yield && h % 8 == 7) yield();
  }
  return true;
}
}  // namespace tcx

// Returns false (and frees everything) if there is not enough RAM.
inline bool tinycastForecast(const TcModel& M, TcInput in, void* ctx, TcForecast& out, TcYield yield = nullptr) {
  tcx::Work* W = (tcx::Work*)calloc(1, sizeof(tcx::Work));
  if (!W) return false;
  bool ok = tcx::run(M, in, ctx, out, yield, *W);
  W->release();
  free(W);
  return ok;
}
