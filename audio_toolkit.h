
#if !defined(HT15_AUDIO_TOOLKIT)
#define HT15_AUDIO_TOOLKIT

#include "definitions.h"
#include <math.h>

static inline i32 audio_toolkit_generate_tone_i32(u16 tone_hz, u64 current_time_us);
static inline i32 audio_toolkit_highpass_filter_i32(f32 *tracker, i32 input_sample, u16 cutoff_frequency, u32 sample_rate);
static inline i32 audio_toolkit_lowpass_filter_i32(f32 *tracker, i32 input_sample, u16 cutoff_frequency, u32 sample_rate);
static inline i32 audio_toolkit_oversample_i32(i32 *samples, u16 sample_count);
static inline i32 audio_toolkit_gain_i32(i32 input_sample, f32 gain_db);
static inline i32 audio_toolkit_autogain_i32(f32 *tracker, i32 input_sample, f32 target_dbfs, f32 min_gain_db, f32 max_gain_db, f32 attack_tau_s, f32 release_tau_s, u32 sample_rate);
static inline i32 audio_toolkit_peak_limiter_i32(f32 *gain_tracker, i32 input_sample, f32 threshold_dbfs, f32 attack_tau_s, f32 release_tau_s, u32 sample_rate);
static inline i32 audio_toolkit_add_i32(i32 a, i32 b);
static inline f32 audio_toolkit_db_to_linear(f32 db);
static inline f32 audio_toolkit_linear_to_db(f32 linear);

#if defined(HT15_AUDIO_TOOLKIT_IMPLEMENTATION)

/* Full-scale reference for dBFS: |sample| == INT32_MAX → 0 dBFS. */
#define AUDIO_TOOLKIT_FS ((f64)INT32_MAX)

/*
 * Clamp to int32. Out-of-range (float)→(int32_t) is undefined behavior in C and
 * commonly wraps — that is the "overflow" distortion, not a soft clipper.
 */
static inline i32 audio_toolkit_sat_i32(f64 x){
    if(!isfinite(x)) return 0;
    if(x >= (f64)INT32_MAX) return INT32_MAX;
    if(x <= (f64)INT32_MIN) return INT32_MIN;
    return (i32)x;
}

static inline i32 audio_toolkit_add_i32(i32 a, i32 b){
    return audio_toolkit_sat_i32((f64)a + (f64)b);
}

static inline void audio_toolkit_clamp_finite_f32(f32 *v, f32 lo, f32 hi){
    if(!isfinite(*v)){
        *v = 0.0f;
        return;
    }
    if(*v < lo) *v = lo;
    if(*v > hi) *v = hi;
}

/* Impulse-invariant one-pole coefficient: y += α*(x−y), α = 1−e^(−2π fc/fs). */
static inline f32 audio_toolkit_onepole_alpha(f32 cutoff_hz, f32 sample_rate_hz){
    if(sample_rate_hz < 1.0f) sample_rate_hz = 1.0f;
    if(cutoff_hz < 0.0f) cutoff_hz = 0.0f;
    /* Cap fc to just below Nyquist so α stays in (0,1). */
    f32 nyquist = 0.49f * sample_rate_hz;
    if(cutoff_hz > nyquist) cutoff_hz = nyquist;
    f32 alpha = 1.0f - expf((-TAU * cutoff_hz) / sample_rate_hz);
    if(alpha < 0.0f) alpha = 0.0f;
    if(alpha > 0.999999f) alpha = 0.999999f;
    return alpha;
}

/**
 * @brief Generate one sample of a sine-wave tone at a given frequency.
 *
 * Phase is computed in double with fmod so long-running streams do not lose
 * precision the way `(f32)time_us` does after a few minutes.
 *
 * @return ±INT32_MAX/2 peak (±−6 dBFS).
 */
static inline i32 audio_toolkit_generate_tone_i32(u16 tone_hz, u64 current_time_us){
    if(tone_hz == 0) return 0;
    f64 t_s = (f64)current_time_us * 1.0e-6;
    f64 phase = fmod(t_s * (f64)tone_hz, 1.0);
    if(phase < 0.0) phase += 1.0;
    f64 sample = sin(phase * (f64)TAU) * 0.5 * (f64)INT32_MAX;
    return audio_toolkit_sat_i32(sample);
}

/**
 * @brief One-pole IIR highpass (DC / low-cut): y = x − LPF(x).
 *
 * −3 dB at cutoff_frequency. State `*tracker` is the internal LPF memory —
 * initialize to the first input sample (or 0 and accept a startup transient).
 */
static inline i32 audio_toolkit_highpass_filter_i32(f32 *tracker, i32 input_sample, u16 cutoff_frequency, u32 sample_rate){
    f32 alpha = audio_toolkit_onepole_alpha((f32)cutoff_frequency, (f32)sample_rate);
    f64 x = (f64)input_sample;
    audio_toolkit_clamp_finite_f32(tracker, (f32)INT32_MIN, (f32)INT32_MAX);
    f64 t = (f64)*tracker;
    t += (f64)alpha * (x - t);
    *tracker = (f32)t;
    audio_toolkit_clamp_finite_f32(tracker, (f32)INT32_MIN, (f32)INT32_MAX);
    return audio_toolkit_sat_i32(x - (f64)*tracker);
}

/**
 * @brief One-pole IIR lowpass. −3 dB at cutoff_frequency.
 *
 * State `*tracker` holds the filter memory; initialize to 0 (or first sample).
 */
static inline i32 audio_toolkit_lowpass_filter_i32(f32 *tracker, i32 input_sample, u16 cutoff_frequency, u32 sample_rate){
    f32 alpha = audio_toolkit_onepole_alpha((f32)cutoff_frequency, (f32)sample_rate);
    f64 x = (f64)input_sample;
    audio_toolkit_clamp_finite_f32(tracker, (f32)INT32_MIN, (f32)INT32_MAX);
    f64 t = (f64)*tracker;
    t += (f64)alpha * (x - t);
    *tracker = (f32)t;
    audio_toolkit_clamp_finite_f32(tracker, (f32)INT32_MIN, (f32)INT32_MAX);
    return audio_toolkit_sat_i32((f64)*tracker);
}

/**
 * @brief Average `sample_count` samples (simple boxcar decimation).
 *
 * Sums in i64 then divides once — per-sample `samples[i]/N` truncation was
 * wiping out small signals.
 */
static inline i32 audio_toolkit_oversample_i32(i32 *samples, u16 sample_count){
    if(samples == 0 || sample_count == 0) return 0;
    i64 sum = 0;
    for(u16 i = 0; i < sample_count; i++){
        sum += (i64)samples[i];
    }
    /* Round-to-nearest away from truncating toward zero on the average. */
    if(sum >= 0){
        return (i32)((sum + (i64)(sample_count / 2u)) / (i64)sample_count);
    }
    return (i32)((sum - (i64)(sample_count / 2u)) / (i64)sample_count);
}

/**
 * @brief Constant gain in dB. Saturates to int32 instead of wrapping.
 */
static inline i32 audio_toolkit_gain_i32(i32 input_sample, f32 gain_db){
    if(!isfinite(gain_db)) return 0;
    f64 g = pow(10.0, (f64)gain_db / 20.0);
    if(!isfinite(g)){
        return (input_sample < 0) ? INT32_MIN : (input_sample > 0) ? INT32_MAX : 0;
    }
    return audio_toolkit_sat_i32((f64)input_sample * g);
}

static inline f32 audio_toolkit_db_to_linear(f32 db){
    return powf(10.0f, db / 20.0f);
}

static inline f32 audio_toolkit_linear_to_db(f32 linear){
    if(linear < 1.0e-20f) return -400.0f;
    return 20.0f * log10f(linear);
}

/**
 * @brief Feed-forward AGC / limiter with separate attack & release ballistics.
 *
 * `*tracker` is a one-pole envelope of |x|/FS in linear units [0, 1+].
 * MUST be initialized to 0 before first use (starting at 1.0 forces deep
 * attenuation until release catches up).
 *
 * gain = target_linear / envelope, then clamped to
 *   [min_gain_db, max_gain_db] as absolute linear gain bounds.
 *   e.g. limiter:      target=-9, min=-6, max=0
 *   e.g. makeup AGC:   target=-12, min=-12, max=+24
 *
 * attack_tau_s  — envelope rise time (gain reduction speed on peaks)
 * release_tau_s — envelope fall time (gain recovery speed)
 */
static inline i32 audio_toolkit_autogain_i32(f32 *tracker, i32 input_sample, f32 target_dbfs, f32 min_gain_db, f32 max_gain_db, f32 attack_tau_s, f32 release_tau_s, u32 sample_rate){
    f32 fs = (f32)sample_rate;
    if(fs < 1.0f) fs = 1.0f;

    /* Instant envelope step if tau is zero/negative. */
    f32 alpha_attack;
    f32 alpha_release;
    if(attack_tau_s <= 0.0f){
        alpha_attack = 1.0f;
    } else {
        alpha_attack = 1.0f - expf(-1.0f / (attack_tau_s * fs));
        if(alpha_attack > 1.0f) alpha_attack = 1.0f;
        if(alpha_attack < 0.0f) alpha_attack = 0.0f;
    }
    if(release_tau_s <= 0.0f){
        alpha_release = 1.0f;
    } else {
        alpha_release = 1.0f - expf(-1.0f / (release_tau_s * fs));
        if(alpha_release > 1.0f) alpha_release = 1.0f;
        if(alpha_release < 0.0f) alpha_release = 0.0f;
    }

    f64 x = (f64)input_sample;
    f64 mag = fabs(x) / AUDIO_TOOLKIT_FS;
    if(mag > 1.0) mag = 1.0;

    audio_toolkit_clamp_finite_f32(tracker, 0.0f, 1.0f);
    if(mag > (f64)*tracker){
        *tracker += alpha_attack * ((f32)mag - *tracker);
    } else {
        *tracker += alpha_release * ((f32)mag - *tracker);
    }
    audio_toolkit_clamp_finite_f32(tracker, 0.0f, 1.0f);

    f64 target_lin = (f64)audio_toolkit_db_to_linear(target_dbfs);
    f64 min_lin = (f64)audio_toolkit_db_to_linear(min_gain_db);
    f64 max_lin = (f64)audio_toolkit_db_to_linear(max_gain_db);
    if(min_lin > max_lin){
        f64 tmp = min_lin;
        min_lin = max_lin;
        max_lin = tmp;
    }

    f64 gain;
    if(*tracker > 1.0e-6f){
        gain = target_lin / (f64)*tracker;
    } else {
        gain = max_lin;
    }
    if(!isfinite(gain)) gain = max_lin;
    if(gain < min_lin) gain = min_lin;
    if(gain > max_lin) gain = max_lin;

    return audio_toolkit_sat_i32(x * gain);
}

/**
 * @brief Feed-forward peak limiter (gain ≤ 1). Unity below threshold.
 *
 * `*gain_tracker` is the smoothed linear gain in (0, 1]. Initialize to 1.0f.
 * Instantaneous desired gain is threshold/|x| when over threshold, else 1.
 * Attack applies when gain must fall (hit a peak); release when gain recovers.
 *
 * Zero-lookahead: a final hard clip to ±threshold catches attack overshoot.
 * Typical voice: threshold −6…−3 dBFS, attack 0.5–2 ms, release 50–150 ms.
 */
static inline i32 audio_toolkit_peak_limiter_i32(f32 *gain_tracker, i32 input_sample, f32 threshold_dbfs, f32 attack_tau_s, f32 release_tau_s, u32 sample_rate){
    f32 fs = (f32)sample_rate;
    if(fs < 1.0f) fs = 1.0f;

    f32 alpha_attack;
    f32 alpha_release;
    if(attack_tau_s <= 0.0f){
        alpha_attack = 1.0f;
    } else {
        alpha_attack = 1.0f - expf(-1.0f / (attack_tau_s * fs));
        if(alpha_attack > 1.0f) alpha_attack = 1.0f;
        if(alpha_attack < 0.0f) alpha_attack = 0.0f;
    }
    if(release_tau_s <= 0.0f){
        alpha_release = 1.0f;
    } else {
        alpha_release = 1.0f - expf(-1.0f / (release_tau_s * fs));
        if(alpha_release > 1.0f) alpha_release = 1.0f;
        if(alpha_release < 0.0f) alpha_release = 0.0f;
    }

    f32 thr = audio_toolkit_db_to_linear(threshold_dbfs);
    if(thr < 1.0e-6f) thr = 1.0e-6f;
    if(thr > 1.0f) thr = 1.0f;

    f64 x = (f64)input_sample;
    f64 mag = fabs(x) / AUDIO_TOOLKIT_FS;
    if(mag > 1.0) mag = 1.0;

    f64 desired = 1.0;
    if(mag > (f64)thr){
        desired = (f64)thr / mag;
    }

    /* First call / bad init: start from unity. */
    if(!(*gain_tracker > 0.0f) || *gain_tracker > 1.0f || !isfinite(*gain_tracker)){
        *gain_tracker = 1.0f;
    }

    if(desired < (f64)*gain_tracker){
        *gain_tracker += alpha_attack * ((f32)desired - *gain_tracker);
    } else {
        *gain_tracker += alpha_release * ((f32)desired - *gain_tracker);
    }
    audio_toolkit_clamp_finite_f32(gain_tracker, 1.0e-6f, 1.0f);

    f64 y = x * (f64)*gain_tracker;

    /* Ceiling for residual overshoot (no lookahead) — still via sat, not i32 wrap. */
    f64 lim = (f64)thr * AUDIO_TOOLKIT_FS;
    if(y > lim) y = lim;
    if(y < -lim) y = -lim;

    return audio_toolkit_sat_i32(y);
}

#endif /* HT15_AUDIO_TOOLKIT_IMPLEMENTATION */

#endif /* HT15_AUDIO_TOOLKIT */
