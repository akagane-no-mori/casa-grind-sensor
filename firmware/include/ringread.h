// ringread - reads the angle from the tape (127 cells of stripes) and the mark. Runs on ESP32 and on a PC
// Generated with Claude (claude-opus-5-6), 2026-12-31 20:35 JST, updated 2027-01-01 / License: MIT
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "grinder.h"
#ifdef ARDUINO
#pragma GCC optimize("O3")                // the Arduino default optimizes for size and is slow here
#endif

namespace ringread {
static const int N = 127, BINS = 1016, HW = 127, NS = 2 * HW + 1;  // +-45 degrees from the front
static const float DEG = 360.0f / BINS, PI_F = 3.14159265f;

struct Geom { float cx, R, lD, y0, slope, bow; };  // px, lD = log(camera distance / radius - 1)
struct Image { const uint8_t *p; int w, h; };
static const int MAXE = 110;
struct Result {
  bool ok = false; const char *reason = "";
  float tape = 0, mark = 0;                 // tape angle at the front, mark angle [deg]
  float score = 0, second = 0, edgeRms = 0, markScore = 0;
  float ea[MAXE], ex[MAXE]; int8_t ep[MAXE]; float en[MAXE];  // edges: angle, image x, polarity, position on the tape
  float gap = 0, bias = 0, lean = 0; int lineN = 0; bool gapSeen = false;
  bool crossing() const { bool a = false, b = false; for (int i = 0; i < edgesGood; i++) { a |= en[i] < 60; b |= en[i] > 300; } return a && b; }
  int edges = 0, edgesGood = 0; float mx = 0, my0 = 0, my1 = 0;
};

class Reader {
 public:
  float bodyRatio = GRINDER_BODY_RATIO;                 // radius of the fixed cylinder / radius of the tape
  float roll = 0;                           // camera roll, held constant so it is not confused with a slanted tape
  float focal = CAMERA_FOCAL;                      // focal length [px at 640 wide]
  float gap = 0;                            // gap at the seam [deg], negative if overlapping
  int tapeKind = 0;                         // 1: M-sequence, 2: at most 2 equal cells in a row
  void begin(int kind) {
    static const char *const T2 = "0110010100110110100101010101100101011010011010010110100101010110110011010100110010010010011001101001010010101010100110011001101";
    tapeKind = kind; gap = 0; lastN_ = 0; memset(pat_, 0, sizeof pat_);
    uint8_t c[N] = {1};
    for (int i = 1; i < N; i++) c[i] = i < 7 ? 0 : c[i - 6] ^ c[i - 7];
    if (kind == 2) for (int i = 0; i < N; i++) c[i] = T2[i] - '0';
    memcpy(code_, c, N);
    ne_ = 0;
    for (int i = 0; i < N; i++) { int d = c[i] - c[(i + N - 1) % N]; if (d) e_[ne_++] = {i * 360.0f / N, (int8_t)d}; }
    maxTurns_ = (int)(0.47f * ne_);
    static float raw[BINS];
    for (int i = 0; i < BINS; i++) raw[i] = c[i / 8] ? 1.0f : -1.0f;
    for (int i = 0; i < BINS; i++) {        // light blur; two turns are stored to avoid wrapping
      float s = 0; for (int k = -3; k <= 3; k++) s += raw[(i + k + BINS) % BINS];
      t_[i] = t_[i + BINS] = s / 7;
    }
    for (int k = 0; k < BINS; k++) {
      float m = 0, q = 0;
      for (int i = 0; i < NS; i++) { m += t_[k + i]; q += t_[k + i] * t_[k + i]; }
      m /= NS; tn_[k] = sqrtf(q - NS * m * m);
    }
    for (int k = 0; k < BINS / 4; k++)      // black/white patterns for the coarse search
      for (int j = 0; j < M; j++) if (t_[4 * k + 3 * j] > 0) pat_[k][j >> 5] |= 1u << (j & 31);
    for (int i = 0; i < NS; i++) { float a = (i - HW) * DEG * PI_F / 180; sn_[i] = sinf(a); cs_[i] = cosf(a); }
  }

  // Search the whole image. g gets the most plausible position; returns true if it is certain
  bool locate(const Image &im, Geom &g, float *score = nullptr) {
    Cand top[NC]; int nt = 0; 
    for (float R = 0.19f * im.w; R < 0.46f * im.w; R *= 1.06f) {
      const float lD = lDof(im, R); spread(lD);
      for (float y = 15; y < im.h - 15; y += 0.08f * R)
        for (float cx = 0.28f * im.w; cx < 0.72f * im.w; cx += 0.11f * R)
          consider(im, level(im, cx, R, lD, y), top, nt);
    }
    return finish(im, top, nt, 4, g, score);
  }

  // Search only near the last good position g. Much faster than searching everything
  bool locateNear(const Image &im, Geom &g, float *score = nullptr) {
    Cand top[NC]; int nt = 0; const Geom o = g;
    for (int q = -1; q <= 1; q++) {
      float R = o.R * (1 + 0.07f * q), lD = lDof(im, R); spread(lD);
      for (int dy = -56; dy <= 56; dy += 8)
        for (int dx = -3; dx <= 3; dx++) consider(im, level(im, o.cx + dx * 0.1f * R, R, lD, o.y0 + o.bow + dy, 0.5f * o.slope), top, nt);
    }
    return finish(im, top, nt, 3, g, score);
  }

  // Waveforms for display. raw = brightness, norm = after removing uneven light (above 128 = black). Returns the matched position
  int view(const Image &im, const Geom &g, uint8_t *raw, uint8_t *norm, uint8_t *want) {
    if (!profile(im, g)) { memset(raw, 0, NS); memset(norm, 128, NS); return -1; }
    int k; float a, b; full(k, a, b);
    for (int i = 0; i < NS; i++) {
      float x, y; at(g, 1, (i - HW) * DEG, x, y); raw[i] = (uint8_t)px(im, x, y);
      float v = 128 + p_[i] * 1000; norm[i] = v < 0 ? 0 : v > 255 ? 255 : (uint8_t)v;
      want[i] = code_[((k + i) % BINS) / 8];
    }
    return k;
  }

  // Turning the dial shifts the tape's tilt and height slightly, so re-align just those
  void track(const Image &im, Geom &g) {
    if (!profile(im, g)) return;
    int k; float a, b; full(k, a, b);
    if (a < 0.55f) return;
    Geom t = g; float s = refine(im, t, k, 2, 45);
    if (s > a) g = t;
    center(im, g, k);
  }

  // The center and size in g are overwritten with values refined from the stripe edges
  Result read(const Image &im, Geom &g) {
    Result r;
    if (!profile(im, g)) { r.reason = "Part of the tape is outside the image"; return r; }
    int k; full(k, r.score, r.second);
    r.tape = (k + HW + 0.5f) * DEG;         // still a printed angle at this point
    solve(im, g, r);
    bool quick = false;
    if (lastN_ > 0) {                       // a similar line in the same place: no need to search again
      Result q = r; q.mx = lastX_; q.my0 = q.my1 = lastY_;
      if (line(im, g, q) && q.lineN > 0.8f * lastN_ && fabsf(q.markScore / lastC_ - 1) < 0.35f && fabsf(q.lean - lastLean_) < 0.03f) { r = q; quick = true; }
    }
    if (!quick) { marker(im, g, r); if (r.markScore >= 0.25f && !line(im, g, r)) r.markScore = 0; }
    if (r.markScore >= 0.25f) { lastX_ = r.mx; lastY_ = 0.5f * (r.my0 + r.my1); lastN_ = r.lineN; lastC_ = r.markScore; lastLean_ = r.lean; } else lastN_ = 0;
    r.tape = fmodf(r.tape + 720, 360);
    if (r.score < 0.80f || r.score - r.second < 0.25f) r.reason = "Cannot read the tape";
    else if (r.edges < 8 || r.edgesGood < 0.85f * r.edges || r.edgeRms > 0.35f) r.reason = "The stripes do not line up";
    else if (r.markScore < 0.25f) r.reason = "Mark not found";
    else r.ok = true;
    return r;
  }

 private:
  struct Cand { float s; Geom g; int k; };
  static const int NC = 12;                 // candidates to keep
  static const int M = 85;                  // points used in the coarse search
  struct Edge { float ang; int8_t pol; };
  uint8_t code_[N]; Edge e_[N]; int ne_ = 0, maxTurns_ = 30, lastN_ = 0; float lastX_ = 0, lastY_ = 0, lastC_ = 1, lastLean_ = 0;
  uint32_t pat_[BINS / 4][3] = {};
  float xs_[M];
  float t_[2 * BINS + 8], tn_[BINS], sn_[NS], cs_[NS], p_[NS];

  float lDof(const Image &im, float R) const { float q = focal * im.w / 640 / R; return logf(sqrtf(1 + q * q) - 1); }
  static float px(const Image &im, float x, float y) {
    int i = (int)x, j = (int)y; float u = x - i, v = y - j;
    const uint8_t *q = im.p + j * im.w + i;
    return (1 - v) * ((1 - u) * q[0] + u * q[1]) + v * ((1 - u) * q[im.w] + u * q[im.w + 1]);
  }
  bool profile(const Image &im, const Geom &g) {
    float D = 1 + expf(g.lD), k = g.R * sqrtf(D * D - 1);
    float H = 0.045f * g.R; if (H > 12) H = 12;   // read 3 lines within the stripe height
    for (int i = 0; i < NS; i++) {
      float x = g.cx + k * sn_[i] / (D - cs_[i]), y = g.y0 + g.slope * (x - g.cx) + g.bow * cs_[i];
      if (x < 1 || x > im.w - 3 || y < 14 || y > im.h - 15) return false;
      p_[i] = (px(im, x, y - H) + px(im, x, y) + px(im, x, y + H)) / 3;
    }
    static float s1[NS + 1], s2[NS + 1];    // remove local brightness differences
    s1[0] = s2[0] = 0;
    for (int i = 0; i < NS; i++) { s1[i + 1] = s1[i] + p_[i]; s2[i + 1] = s2[i] + p_[i] * p_[i]; }
    float m = 0, q = 0;
    for (int i = 0; i < NS; i++) {
      int a = i - 72 < 0 ? 0 : i - 72, b = i + 73 > NS ? NS : i + 73; float n = b - a;
      float mu = (s1[b] - s1[a]) / n, var = (s2[b] - s2[a]) / n - mu * mu;
      p3(p_[i], mu, var);
      m += p_[i]; q += p_[i] * p_[i];
    }
    m /= NS; float nrm = sqrtf(q - NS * m * m) + 1e-6f;
    for (int i = 0; i < NS; i++) p_[i] = (p_[i] - m) / nrm;
    return true;
  }
  void spread(float lD) {                   // table of the cylinder projection, reused while the depth is the same
    float D = 1 + expf(lD), q = sqrtf(D * D - 1);
    for (int j = 0; j < M; j++) xs_[j] = q * sn_[3 * j] / (D - cs_[3 * j]);
  }
  // Coarse match for the search. Darker than the surrounding average = black; only the black/white pattern is compared
  float quick(const Image &im, const Geom &g, int &kb) const {
    int v[M], s1[M + 1], lo = 255, hi = 0; s1[0] = 0;
    float y0 = g.y0 + 0.5f;
    if (g.cx + g.R * xs_[0] < 1 || g.cx + g.R * xs_[M - 1] > im.w - 3) return -1;
    for (int j = 0; j < M; j++) {
      float dx = g.R * xs_[j]; int x = (int)(g.cx + dx), y = (int)(y0 + g.slope * dx + g.bow * cs_[3 * j]);
      if (y < 5 || y > im.h - 6) return -1;
      int p = im.p[y * im.w + x]; v[j] = p; s1[j + 1] = s1[j] + p; if (p < lo) lo = p; if (p > hi) hi = p;
    }
    if (hi - lo < 10 || 2 * (hi - lo) < hi) return -1;      // less contrast than paper and ink would give
    uint32_t w[3] = {0, 0, 0}; int turns = 0, prev = 0;
    for (int j = 0; j < M; j++) {
      int a = j < 24 ? 0 : j - 24, b = j + 25 > M ? M : j + 25, black = v[j] * (b - a) < s1[b] - s1[a];
      if (black) w[j >> 5] |= 1u << (j & 31);
      turns += j && black != prev; prev = black;
    }
    if (turns < 6 || turns > maxTurns_) return -1;
    int best = M; kb = 0;
    for (int k = 0; k < BINS / 4; k++) {
      const uint32_t *t = pat_[k];
      int d = bits(w[0] ^ t[0]) + bits(w[1] ^ t[1]) + bits(w[2] ^ t[2]);
      if (d < best) { best = d; kb = 4 * k; }
    }
    return 1 - 2.0f * best / M;
  }
  static int bits(uint32_t v) {
    v -= (v >> 1) & 0x55555555; v = (v & 0x33333333) + ((v >> 2) & 0x33333333);
    return (((v + (v >> 4)) & 0x0F0F0F0F) * 0x01010101) >> 24;
  }
  void consider(const Image &im, const Geom &c, Cand *top, int &nt) const {
    int k; float s = quick(im, c, k);
    if (s < 0.45f) return;
    for (int j = 0; j < nt; j++)            // of similar candidates keep only the better one
      if (fabsf(top[j].g.y0 - c.y0) < 16 && fabsf(top[j].g.R - c.R) < 20 && fabsf(top[j].g.cx - c.cx) < 20) { if (s > top[j].s) top[j] = {s, c, k}; return; }
    if (nt < NC) { top[nt++] = {s, c, k}; return; }
    int w = 0; for (int q = 1; q < NC; q++) if (top[q].s < top[w].s) w = q;
    if (s > top[w].s) top[w] = {s, c, k};
  }
  // Difference from the local mean divided by the local spread, with a soft limit so shadow edges and glare cannot dominate
  static float rsqrt(float x) {             // fast approximation of 1/sqrt(x)
    union { float f; uint32_t i; } u = {x}; u.i = 0x5f3759df - (u.i >> 1);
    float h = 0.5f * x; u.f *= 1.5f - h * u.f * u.f; return u.f * (1.5f - h * u.f * u.f);
  }
  static void p3(float &p, float mu, float var) {
    float z = 1.5f * (mu - p) * rsqrt((var > 0 ? var : 0) + 9);
    p = z * rsqrt(1 + z * z);
  }
  float corr(int k) const {
    k = (k % BINS + BINS) % BINS; float s = 0; const float *t = t_ + k;
    for (int i = 0; i < NS; i++) s += p_[i] * t[i];
    return s / tn_[k];
  }
  void full(int &kb, float &best, float &second) const {
    static float c[BINS]; best = second = -1; kb = 0;
    for (int k = 0; k < BINS; k++) if ((c[k] = corr(k)) > best) { best = c[k]; kb = k; }
    for (int k = 0; k < BINS; k++) { int d = abs(k - kb); if (d > BINS / 2) d = BINS - d; if (d > 12 && c[k] > second) second = c[k]; }
  }
  static int abs(int v) { return v < 0 ? -v : v; }

  // Stripes are straight when the tape is level with the camera (image center); below it they bulge down, above it up
  static float bowAt(const Image &im, float yc) { return 0.3f * (yc - 0.5f * im.h); }
  static Geom level(const Image &im, float cx, float R, float lD, float yc, float slope = 0) {
    float b = bowAt(im, yc); return {cx, R, lD, yc - b, slope, b};
  }
  // Refine all candidates briefly, then finish them from the best. Stop at the first one whose stripe edges also fit
  bool finish(const Image &im, Cand *top, int nt, int tries, Geom &g, float *score) {
    for (int j = 0; j < nt; j++) top[j].s = refine(im, top[j].g, top[j].k, 0, 30, 2e-3f);
    float best = 0; bool good = false;
    for (int n = 0; n < tries && n < nt && !good; n++) {
      int m = n; for (int j = n + 1; j < nt; j++) if (top[j].s > top[m].s) m = j;
      Cand t = top[m]; top[m] = top[n]; top[n] = t;
      float s = refine(im, t.g, t.k);
      if (s < 0.6f) continue;
      center(im, t.g, t.k);
      Result r; profile(im, t.g); float a; full(t.k, s, a);
      r.tape = (t.k + HW + 0.5f) * DEG; r.edgeRms = 9; solve(im, t.g, r);
      good = s > 0.75f && r.edges >= 8 && r.edgesGood >= 0.85f * r.edges && r.edgeRms < 0.35f;
      if (good || s > best) { best = s; g = t.g; }
    }
    if (score) *score = best;
    return good;
  }
  float cost(const Image &im, const float *v, int k0) {
    Geom g = {v[0], v[1], 0, v[2], v[3], v[4]};
    if (g.R < 40 || g.R > im.w) return 1;
    g.lD = lDof(im, g.R);
    if (fabsf(g.slope) > 0.25f || fabsf(g.bow) > 0.35f * g.R) return 1;
    // Penalize tilt and any bulge that does not match the height. Keeps it from locking onto printed digits or shadows
    float d = (g.bow - bowAt(im, g.y0 + g.bow)) / g.R, pen = 0.65f * d * d + 0.5f * g.slope * g.slope;
    if (!profile(im, g)) return 1;
    float b = -1; for (int k = k0 - 16; k <= k0 + 16; k += 4) { float s = corr(k); if (s > b) b = s; }
    return pen - b;
  }
  float refine(const Image &im, Geom &g, int k0, int first = 0, int iters = 220, float tol = 1e-4f) {   // Nelder-Mead. first=2: only height, tilt and bulge
    const int D = 5; const int n = D - first; float x[D + 1][D], f[D + 1];
    float s0[D] = {g.cx, g.R, g.y0, g.slope, g.bow}, st[D] = {0.03f * g.R, 0.03f * g.R, 6, 0.04f, 0.05f * g.R};
    for (int i = 0; i <= n; i++) { memcpy(x[i], s0, sizeof s0); if (i) x[i][first + i - 1] += st[first + i - 1]; f[i] = cost(im, x[i], k0); }
    for (int it = 0; it < iters; it++) {
      int lo = 0, hi = 0; for (int i = 1; i <= n; i++) { if (f[i] < f[lo]) lo = i; if (f[i] > f[hi]) hi = i; }
      if (it == 40 && f[lo] > -0.6f) break;           // hopeless
      if (it > 15 && f[hi] - f[lo] < tol) break;    // converged
      float nh = -9; for (int i = 0; i <= n; i++) if (i != hi && f[i] > nh) nh = f[i];
      float c[D] = {0}, y[D], z[D];
      for (int i = 0; i <= n; i++) if (i != hi) for (int j = 0; j < D; j++) c[j] += x[i][j] / n;
      for (int j = 0; j < D; j++) y[j] = 2 * c[j] - x[hi][j];
      float fy = cost(im, y, k0);
      if (fy < f[lo]) {
        for (int j = 0; j < D; j++) z[j] = 3 * c[j] - 2 * x[hi][j];
        float fz = cost(im, z, k0);
        if (fz < fy) { memcpy(x[hi], z, sizeof z); f[hi] = fz; } else { memcpy(x[hi], y, sizeof y); f[hi] = fy; }
      } else if (fy < nh) { memcpy(x[hi], y, sizeof y); f[hi] = fy; }
      else {
        if (fy < f[hi]) { memcpy(x[hi], y, sizeof y); f[hi] = fy; }
        for (int j = 0; j < D; j++) z[j] = 0.5f * (c[j] + x[hi][j]);
        float fz = cost(im, z, k0);
        if (fz < f[hi]) { memcpy(x[hi], z, sizeof z); f[hi] = fz; }
        else for (int i = 0; i <= n; i++) if (i != lo) { for (int j = 0; j < D; j++) x[i][j] = 0.5f * (x[i][j] + x[lo][j]); f[i] = cost(im, x[i], k0); }
      }
    }
    int lo = 0; for (int i = 1; i <= n; i++) if (f[i] < f[lo]) lo = i;
    g = {x[lo][0], x[lo][1], lDof(im, x[lo][1]), x[lo][2], x[lo][3], x[lo][4]};
    return -f[lo];
  }

  // Move the reading line to the middle of the stripes. Near an edge, a small shift would run off them
  void center(const Image &im, Geom &g, int k0) {
    auto score = [&](float dy) { float v[5] = {g.cx, g.R, g.y0 + dy, g.slope, g.bow}; return -cost(im, v, k0); };
    float lim = 0.92f * score(0), up = 0, down = 0, m = 0.25f * g.R;
    if (lim < 0.5f) return;
    while (up < m && score(-up - 2) >= lim) up += 2;
    while (down < m && score(down + 2) >= lim) down += 2;
    if (up + down < m) g.y0 += 0.5f * (down - up);
  }
  static void at(const Geom &g, float ratio, float deg, float &x, float &y) {
    float a = deg * PI_F / 180, D = 1 + expf(g.lD);
    x = g.cx + ratio * g.R * sqrtf(D * D - 1) * sinf(a) / (D - cosf(a));
    y = g.y0 + g.slope * (x - g.cx) + g.bow * ratio * cosf(a);
  }
  // Convert a printed angle to a real angle. A gap or overlap at the seam changes the cell size slightly
  float real(float a) const { return a * (1 - gap / 360); }
  // Measure the black/white edges near their expected positions. win = search width [deg]
  void edges(const Image &im, const Geom &g, Result &r, float win) {
    float e2 = 0; int n = 0; r.edges = 0; const float D = 1 + expf(g.lD), F = g.R * sqrtf(D * D - 1);
    const float st = win / 13;
    for (int k = 0; k < ne_; k++) {
      float a = fmodf(real(e_[k].ang) - r.tape + 900, 360) - 180; if (fabsf(a) > 43) continue;
      r.edges++;
      float c = cosf(a * PI_F / 180), w = 0, sum = 0, mx = 0, x0, y0; at(g, 1, a, x0, y0);
      float dx = F * (D * c - 1) / ((D - c) * (D - c)) * PI_F / 180 * st, dy = g.slope * dx;
      float H = 0.03f * g.R;
      if (x0 - 16 * fabsf(dx) < 1 || x0 + 16 * fabsf(dx) > im.w - 3 || y0 < 12 || y0 > im.h - 14) continue;
      float v[31], G[31] = {0};
      for (int i = 0; i < 31; i++) { float x = x0 + (i - 15) * dx, y = y0 + (i - 15) * dy;
        v[i] = (px(im, x, y - H) + px(im, x, y - H / 2) + px(im, x, y) + px(im, x, y + H / 2) + px(im, x, y + H)) / 5; }
      int b = 0;
      for (int i = 2; i < 29; i++) { G[i] = e_[k].pol > 0 ? v[i - 2] - v[i + 2] : v[i + 2] - v[i - 2]; if (G[i] > mx) { mx = G[i]; b = i; } }
      if (mx < 6) continue;
      for (int i = b; i >= 2 && G[i] > 0.25f * mx; i--) { w += G[i]; sum += G[i] * (i - 15); }
      for (int i = b + 1; i < 29 && G[i] > 0.25f * mx; i++) { w += G[i]; sum += G[i] * (i - 15); }
      float q = sum / w;
      if (n < MAXE) { r.ea[n] = a; r.en[n] = e_[k].ang; r.ep[n] = e_[k].pol; r.ex[n++] = x0 + q * dx; e2 += q * q * st * st; }
    }
    r.edgesGood = n; r.edgeRms = n ? sqrtf(e2 / n) : 9;
  }
  // Least-squares fit of angle, center and size (plus ink spread and seam gap) to all measured edges
  void solve(const Image &im, Geom &g, Result &r) {
    const Geom g0 = g;
    for (int it = 0; it < 3; it++) {
      edges(im, g, r, it ? 1.25f : 1.8f);
      if (r.edgesGood < 6) return;
      const float f = focal * im.w / 640; float t = 0, cx = g.cx, R = g.R, bias = 0, dg = 0; int left = 0, right = 0;
      for (int i = 0; i < r.edgesGood; i++) (side(r, i) ? left : right)++;
      bool seam = left > 2 && right > 2;
      for (int q = 0; q < 4; q++) {
        float A[5][6] = {{0}}, D = sqrtf(1 + f * f / (R * R)), D2 = sqrtf(1 + f * f / ((R + 1) * (R + 1)));
        for (int i = 0; i < r.edgesGood; i++) {
          float a = (r.ea[i] - t + (side(r, i) ? dg : 0)) * PI_F / 180, s = sinf(a), c = cosf(a), X = f * s / (D - c);
          float e = r.ex[i] - (cx + X + bias * r.ep[i]), w = 1 / (1 + e * e * (q ? 1.0f : 0.1f));
          float dx = f * (D * c - 1) / ((D - c) * (D - c)) * PI_F / 180;
          float J[5] = {-dx, 1, f * s / (D2 - c) - X, (float)r.ep[i], side(r, i) ? dx : 0};
          for (int u = 0; u < 5; u++) { for (int v = 0; v < 5; v++) A[u][v] += w * J[u] * J[v]; A[u][5] += w * J[u] * e; }
        }
        const float pr[5] = {1e-4f, 1e-4f, 1e-4f, 4, seam ? 0.5f : 1e4f}, now[5] = {0, g0.cx - cx, g0.R - R, -bias, -dg};
        for (int u = 0; u < 5; u++) { A[u][u] += pr[u]; A[u][5] += pr[u] * now[u]; }
        for (int u = 0; u < 5; u++) for (int v = 0; v < 5; v++) if (v != u) { float m = A[v][u] / A[u][u]; for (int z = u; z < 6; z++) A[v][z] -= m * A[u][z]; }
        t += A[0][5] / A[0][0]; cx += A[1][5] / A[1][1]; R += A[2][5] / A[2][2]; bias += A[3][5] / A[3][3]; dg += A[4][5] / A[4][4];
        if (fabsf(t) > 4 || fabsf(cx - g0.cx) > 0.3f * g0.R || fabsf(R / g0.R - 1) > 0.25f) return;
      }
      r.tape += t; g.cx = cx; g.R = R; g.lD = lDof(im, R); r.bias = bias; r.gapSeen = seam; r.gap = gap - dg;
      float D = sqrtf(1 + f * f / (R * R)), e2 = 0;
      for (int i = 0; i < r.edgesGood; i++) {
        float ad = r.ea[i] - t + (side(r, i) ? dg : 0), a = ad * PI_F / 180, s = sinf(a), c = cosf(a), dx = f * (D * c - 1) / ((D - c) * (D - c)) * PI_F / 180;
        float e = (r.ex[i] - cx - f * s / (D - c) - bias * r.ep[i]) / dx; e2 += e * e;
      }
      r.edgeRms = sqrtf(e2 / r.edgesGood);
    }
  }
  // Follow the mark to both ends, fit a straight line, and extend it to the height of the tape.
  // Using the full length keeps it steady, and a tilted camera does not shift it against the tape
  bool line(const Image &im, const Geom &g, Result &r) {
    static float X[160], Y[160]; int n = 0; const int HWX = (int)(0.055f * g.R) + 2, y0 = (int)(0.5f * (r.my0 + r.my1));
    float ref = 0, top = y0, bot = y0;
    for (int dir = -1; dir <= 1; dir += 2) {
      float cx = r.mx; int miss = 0;
      for (int k = dir < 0 ? 0 : 1; k < 75 && n < 160; k++) {
        int y = y0 + dir * k, xc = (int)(cx + 0.5f); if (y < 1 || y > im.h - 3 || xc - 2 * HWX < 1 || xc + 2 * HWX > im.w - 3) break;
        const uint8_t *q = im.p + y * im.w; float l = 0, h = 0; for (int i = 0; i < 3; i++) { l += q[xc - HWX - i] / 3.0f; h += q[xc + HWX + i] / 3.0f; }
        float mx = 0, d[64]; for (int i = -HWX; i <= HWX; i++) { float b = l + (h - l) * (i + HWX) / (2.0f * HWX), v = b - q[xc + i]; d[i + HWX] = v; if (v > mx) mx = v; }
        float rel = mx / ((l + h) / 2 + 20); if (k == 0 && dir < 0) ref = rel;
        if (rel < 0.6f * ref) { if (++miss > 2) break; continue; }
        float w = 0, s = 0; for (int i = 0; i <= 2 * HWX; i++) { float v = d[i] - 0.35f * mx; if (v > 0) { w += v; s += v * (i - HWX); } }
        float x = xc + s / w; if (fabsf(x - cx) > 2.5f) { if (++miss > 2) break; continue; }
        miss = 0; cx += 0.4f * (x - cx); X[n] = x; Y[n++] = y; if (y < top) top = y; if (y > bot) bot = y;
      }
    }
    if (n < 8) return false;
    float a = 0, b = 0, ym = 0.5f * (top + bot);
    for (int it = 0; it < 4; it++) {
      float W = 0, U = 0, V = 0, UU = 0, UV = 0;
      for (int i = 0; i < n; i++) {
        float u = Y[i] - ym, e = X[i] - a - b * u, w = it ? 1 / (1 + 6 * e * e) : 1; if (Y[i] < top + 2 || Y[i] > bot - 2) continue;   // the ends are rounded
        W += w; U += w * u; V += w * X[i]; UU += w * u * u; UV += w * u * X[i]; }
      float den = W * UU - U * U; if (W < 1 || den < 1) return false;
      b = (W * UV - U * V) / den; a = (V - b * U) / W;
    }
    r.lean = b; r.my0 = top; r.my1 = bot; r.mx = a;
    float x = a + b * (g.y0 + g.bow - ym) - g.cx, D = 1 + expf(g.lD), F = g.R * sqrtf(D * D - 1), q = 0;
    for (int i = 0; i < 6; i++) q = asinf(fmaxf(-0.9f, fminf(0.9f, x * (D - bodyRatio * cosf(q)) / (bodyRatio * F))));
    r.mark = q * 180 / PI_F; r.lineN = n; r.markScore = ref;
    return true;
  }
  // Are we looking at the part before the seam (large printed angles)?
  static bool side(const Result &r, int i) { return r.en[i] > 180 && r.crossing(); }
  // Look below the tape for a thin dark vertical line at least 0.12R long
  void marker(const Image &im, const Geom &g, Result &r) {
    const int NA = 301; static float row[NA], cur[NA], d[16][NA];
    int L = (int)(0.12f * g.R / 2); if (L > 15) L = 15; if (L < 5) L = 5;
    for (int ln = -3; ln <= 3; ln++) {
      float lean = ln * 0.03f; int have = 0;
      static float ax[NA], ay[NA];
      for (int i = 0; i < NA; i++) at(g, bodyRatio, (i - 150) * 0.2f, ax[i], ay[i]);
      for (float h = 0.45f * g.R; h < 1.35f * g.R; h += 2, have++) {
        bool in = true;
        for (int i = 0; i < NA; i++) { float x = ax[i] - roll * h + lean * (h - 0.8f * g.R), y = ay[i] + h;
          if (x < 1 || x > im.w - 3 || y < 1 || y > im.h - 3) { in = false; break; } row[i] = px(im, x, y); }
        if (!in) break;
        for (int i = 0; i < NA; i++) { float s = 0; int c = 0; for (int k = -2; k <= 2; k++) if (i + k >= 0 && i + k < NA) { s += row[i + k]; c++; } cur[i] = s / c; }
        float *o = d[have % L];
        for (int i = 0; i < NA; i++) { if (i < 11 || i > NA - 12) { o[i] = 0; continue; } float s = cur[i - 11] < cur[i + 11] ? cur[i - 11] : cur[i + 11]; o[i] = (s - cur[i]) / (s + 20); }
        if (have < L - 1) continue;
        for (int i = 11; i < NA - 11; i++) {
          float a = 9, b = 9;               // second lowest (tolerates one dirty row)
          for (int q = 0; q < L; q++) { float v = d[q][i]; if (v < a) { b = a; a = v; } else if (v < b) b = v; }
          if (b > r.markScore) {
            float w = 0, s = 0; r.markScore = b;
            for (int k = -7; k <= 7; k++) { int j = i + k; if (j < 0 || j >= NA) continue; float m = 0; for (int q = 0; q < L; q++) m += d[q][j]; m = m / L - 0.3f * b; if (m > 0) { w += m; s += m * j; } }
            r.mark = (s / w - 150) * 0.2f;
            r.mx = ax[i] - roll * h + lean * (h - 0.8f * g.R); r.my1 = ay[i] + h; r.my0 = r.my1 - 2 * L;
          }
        }
      }
    }
  }
};
// Convert the angle to a dial value
inline float setting(const Result &r, float offset, int sign = GRINDER_SIGN) {
  const float U = GRINDER_UNITS;
  float s = fmodf(sign * (r.tape + r.mark) / 360 * U + offset + 4 * U, U);
  return s < GRINDER_WRAP_BELOW ? s + U : s;
}
}  // namespace ringread
