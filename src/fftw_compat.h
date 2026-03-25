#pragma once
// fftw_compat.h — maps FFTW3 single-precision API to KissFFT.
//
// JS8.cpp uses fftwf_* (single-precision FFTW). This shim provides the same
// API surface, forwarding to KissFFT. Only the subset actually used by JS8.cpp
// is implemented; other FFTW entry points are not provided.
//
// FFTW plan types used in JS8.cpp:
//   fftwf_plan_dft_1d(N, in, out, FFTW_FORWARD,  flags)  — C2C forward
//   fftwf_plan_dft_1d(N, in, out, FFTW_BACKWARD, flags)  — C2C backward
//   fftwf_plan_dft_r2c_1d(N, in, out, flags)             — R2C forward
//   fftwf_execute(plan)
//   fftwf_destroy_plan(plan)
//
// Key compatibility notes:
//  - fftwf_complex and kiss_fft_cpx are both {float r; float i;} — same layout.
//  - KissFFT does not normalize; FFTW_BACKWARD does not normalize either.
//  - In-place transforms (in == out) are supported by KissFFT.
//  - FFTW plan flags (FFTW_ESTIMATE_PATIENT etc.) are ignored.

#include <kissfft/kiss_fft.h>
#include <kissfft/kiss_fftr.h>
#include <cassert>
#include <cstdlib>

// ── Types ─────────────────────────────────────────────────────────────────────

// fftwf_complex has the same layout as kiss_fft_cpx: {float r, i}
typedef kiss_fft_cpx fftwf_complex;

// Direction flags
static constexpr int FFTW_FORWARD  = -1;
static constexpr int FFTW_BACKWARD = +1;

// Planning flags — all silently ignored (KissFFT has no planning)
static constexpr unsigned FFTW_ESTIMATE         = 0;
static constexpr unsigned FFTW_ESTIMATE_PATIENT = 0;
static constexpr unsigned FFTW_PATIENT          = 0;
static constexpr unsigned FFTW_MEASURE          = 0;

// ── Plan struct ───────────────────────────────────────────────────────────────

struct _fftwf_plan_s {
    enum class Kind { C2C, R2C } kind;
    union {
        kiss_fft_cfg  c2c;   // used when kind == C2C
        kiss_fftr_cfg r2c;   // used when kind == R2C
    };
    void *in;   // buffer pointers captured at plan-creation time
    void *out;
};
typedef _fftwf_plan_s* fftwf_plan;

// ── Plan creation ─────────────────────────────────────────────────────────────

inline fftwf_plan fftwf_plan_dft_1d(int n,
                                     fftwf_complex *in, fftwf_complex *out,
                                     int sign, unsigned /*flags*/)
{
    // KissFFT: inverse_fft = 1 when sign == FFTW_BACKWARD (+1)
    const int inv = (sign == FFTW_BACKWARD) ? 1 : 0;
    auto *p = new _fftwf_plan_s;
    p->kind  = _fftwf_plan_s::Kind::C2C;
    p->c2c   = kiss_fft_alloc(n, inv, nullptr, nullptr);
    p->in    = in;
    p->out   = out;
    return p;
}

inline fftwf_plan fftwf_plan_dft_r2c_1d(int n,
                                          float *in, fftwf_complex *out,
                                          unsigned /*flags*/)
{
    auto *p = new _fftwf_plan_s;
    p->kind  = _fftwf_plan_s::Kind::R2C;
    p->r2c   = kiss_fftr_alloc(n, 0 /*forward*/, nullptr, nullptr);
    p->in    = in;
    p->out   = out;
    return p;
}

// ── Execution ─────────────────────────────────────────────────────────────────

inline void fftwf_execute(fftwf_plan p)
{
    if (!p) return;
    if (p->kind == _fftwf_plan_s::Kind::C2C) {
        kiss_fft(p->c2c,
                 static_cast<const kiss_fft_cpx *>(p->in),
                 static_cast<kiss_fft_cpx *>(p->out));
    } else {
        // R2C forward
        kiss_fftr(p->r2c,
                  static_cast<const kiss_fft_scalar *>(p->in),
                  static_cast<kiss_fft_cpx *>(p->out));
    }
}

// ── Destruction ───────────────────────────────────────────────────────────────

inline void fftwf_destroy_plan(fftwf_plan p)
{
    if (!p) return;
    if (p->kind == _fftwf_plan_s::Kind::C2C)
        kiss_fft_free(p->c2c);
    else
        kiss_fft_free(p->r2c);
    delete p;
}
