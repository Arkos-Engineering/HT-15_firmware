#if !defined(HT15_MODE_CW_H)
#define HT15_MODE_CW_H

#include "modes/mode.h"
#include <math.h>

#if defined(__cplusplus)
extern "C" {
#endif

typedef struct {
    u16 sidetone_hz; /* 0 = silent. Default 700. */
} cw_settings;

typedef struct {
    u16 sidetone_hz;
    f32 phase;
} cw_state;

static bool8 cw_init(void *v, const void *settings, rf_path_config *out_rf){
    cw_state *st = v;
    const cw_settings *cfg = settings;
    if(!st || !out_rf) return 0;
    st->sidetone_hz = cfg ? cfg->sidetone_hz : 700;
    st->phase = 0.0f;
    out_rf->path = RF_PATH_CARRIER;
    out_rf->sample_rate_hz = AUDIO_SAMPLE_RATE;
    out_rf->deviation_hz = 5000;
    out_rf->rx_bandwidth_hz = 0;
    return 1;
}

static void cw_set_ptt(void *v, bool8 keyed){
    cw_state *st = v;
    if(!st) return;
    if(!keyed) st->phase = 0.0f;
}

static void cw_process(void *v, ht_mode_io *io){
    cw_state *st = v;
    if(!st || !io) return;
    io->squelch_open = 0;
    for(u32 i = 0; i < io->count; i++){
        if(io->rf_out) io->rf_out[i] = 0;
        if(io->ptt && st->sidetone_hz && io->speaker){
            st->phase += (f32)st->sidetone_hz / (f32)AUDIO_SAMPLE_RATE;
            if(st->phase >= 1.0f) st->phase -= 1.0f;
            f32 x = sinf(st->phase * (f32)TAU);
            io->speaker[i] = (i32)(x * (f32)(INT32_MAX / 4));
            io->emit_audio = 1;
        }
    }
}

static const ht_mode ht_mode_cw = {
    .abi_version = HT_MODE_ABI_VERSION,
    .name = "CW",
    .state_size = sizeof(cw_state),
    .init = cw_init,
    .process = cw_process,
    .set_ptt = cw_set_ptt,
};

#if defined(__cplusplus)
}
#endif

#endif /* HT15_MODE_CW_H */
