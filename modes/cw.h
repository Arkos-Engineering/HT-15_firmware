/* Define HT15_MODE_CW_IMPLEMENTATION before including this in one source file. */
#if !defined(HT15_MODE_CW_H)
#define HT15_MODE_CW_H

#include "modes/mode.h"

#if defined(__cplusplus)
extern "C" {
#endif

/* Transmit: unmodulated carrier while PTT is held, with a local sidetone.
 * Receive: the module only delivers FM samples, and a steady carrier is silent in those.
 * So a carrier above the threshold is played as a regenerated tone.
 * Monitor plays the raw FM samples instead, to listen for signals below the threshold. */

#define CW_DEFAULT_TONE_HZ 700
#define CW_RAMP_SAMPLES (AUDIO_SAMPLE_RATE / 200) /* 5 ms fade so the tone does not click */

typedef struct {
    u16 sidetone_hz; /* 0 = no sidetone while sending. Default 700. Receive then uses 700. */
    i16 open_dbm;    /* default -85 */
    i16 close_dbm;   /* default -87 */
} cw_settings;

extern const ht_mode ht_mode_cw;

#if defined(__cplusplus)
}
#endif

#endif /* HT15_MODE_CW_H */

#if defined(HT15_MODE_CW_IMPLEMENTATION)

#include <math.h>

#if defined(__cplusplus)
extern "C" {
#endif

typedef struct {
    u16 sidetone_hz;
    i16 open_dbm;
    i16 close_dbm;
    bool8 open; /* a carrier is above the threshold, without counting monitor */
    f32 phase; /* cycles, 0 to 1 */
    f32 level; /* fade position, 0 to 1 */
} cw_state;

static bool8 cw_init(void *v, const void *settings, rf_path_config *out_rf){
    cw_state *st = v;
    const cw_settings *cfg = settings;
    if(!st || !out_rf) return 0;
    st->sidetone_hz = cfg ? cfg->sidetone_hz : (u16)CW_DEFAULT_TONE_HZ;
    st->open_dbm = cfg ? cfg->open_dbm : (i16)-85;
    st->close_dbm = cfg ? cfg->close_dbm : (i16)-87;
    st->open = 0;
    st->phase = 0.0f;
    st->level = 0.0f;
    out_rf->path = RF_PATH_CARRIER;
    out_rf->sample_rate_hz = AUDIO_SAMPLE_RATE;
    out_rf->deviation_hz = 5000;
    out_rf->bandwidth_hz = 20000;
    return 1;
}

static void cw_set_ptt(void *v, bool8 keyed){
    cw_state *st = v;
    (void)keyed;
    if(!st) return;
    st->open = 0; /* the last reading predates the switch. Wait for a fresh one. */
}

/**
 * @brief CW squelch. Follows the carrier with no closing delay.
 *
 * A delay like the one in FM would run the dots and dashes together. Monitor
 * also counts as open, but it does not start the tone.
 *
 * @param v   CW state from cw_init.
 * @param io  Signal level and monitor button.
 * @return    1 if open.
 */
static bool8 cw_squelch(void *v, const ht_mode_io *io){
    cw_state *st = v;
    st->open = io->rssi_dbm >= (f32)(st->open ? st->close_dbm : st->open_dbm);
    return st->open || io->monitor;
}

/**
 * @brief Run CW for one block of samples.
 *
 * Transmit: sends silence, so the carrier stays unmodulated, and plays the
 * sidetone. Receive: plays a tone while the signal is above the threshold.
 * Monitor: plays the raw FM samples instead. The tone fades in and out so it
 * does not click.
 *
 * @param v   CW state from cw_init.
 * @param io  Samples and buttons in; audio out.
 */
static void cw_process(void *v, ht_mode_io *io){
    cw_state *st = v;
    if(!st || !io) return;

    bool8 tone_on = io->transmitting ? st->sidetone_hz != 0 : (st->open && !io->monitor);
    f32 tone_hz = st->sidetone_hz ? (f32)st->sidetone_hz : (f32)CW_DEFAULT_TONE_HZ;

    for(u32 i = 0; i < io->count; i++){
        f32 x = 0.0f;
        if(io->rf_out) io->rf_out[i] = 0;

        st->level += (tone_on ? 1.0f : -1.0f) / (f32)CW_RAMP_SAMPLES;
        if(st->level > 1.0f) st->level = 1.0f;
        if(st->level < 0.0f) st->level = 0.0f;
        if(!io->speaker) continue;

        if(st->level > 0.0f){
            st->phase += tone_hz / (f32)AUDIO_SAMPLE_RATE;
            if(st->phase >= 1.0f) st->phase -= 1.0f;
            x = sinf(st->phase * (f32)TAU) * st->level * 0.5f;
            io->emit_audio = 1;
        } else if(io->monitor && !io->transmitting && io->rf_in){
            /* Same scale as FM voice. */
            x = (f32)(io->rf_in[i] / RF_FM_COUNT_STEP) / 48.0f;
            if(x > 1.0f) x = 1.0f;
            if(x < -1.0f) x = -1.0f;
            io->emit_audio = 1;
        }
        io->speaker[i] = (i32)(x * (f32)(INT32_MAX / 2));
    }
}

const ht_mode ht_mode_cw = {
    .abi_version = HT_MODE_ABI_VERSION,
    .name = "CW",
    .state_size = sizeof(cw_state),
    .init = cw_init,
    .process = cw_process,
    .squelch = cw_squelch,
    .set_ptt = cw_set_ptt,
};

#if defined(__cplusplus)
}
#endif

#endif /* HT15_MODE_CW_IMPLEMENTATION */
