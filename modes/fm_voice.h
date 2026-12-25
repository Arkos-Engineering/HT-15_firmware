/* Define HT15_MODE_FM_VOICE_IMPLEMENTATION before including this in one source file. */
#if !defined(HT15_MODE_FM_VOICE_H)
#define HT15_MODE_FM_VOICE_H

#include "modes/mode.h"

#if defined(__cplusplus)
extern "C" {
#endif

typedef struct {
    i16 open_dbm;  /* default -85 */
    i16 close_dbm; /* default -87 */
} fm_voice_settings;

#define FM_VOICE_BANDWIDTH_HZ 17000 /* until rf_set_bandwidth picks another. 5 kHz deviation, like other radios on 25 kHz channels. */
#define FM_VOICE_AUDIO_HZ 3500      /* highest audio frequency */

extern const ht_mode ht_mode_fm_voice;

#if defined(__cplusplus)
}
#endif

#endif /* HT15_MODE_FM_VOICE_H */

#if defined(HT15_MODE_FM_VOICE_IMPLEMENTATION)
#if !defined(HT15_MODE_FM_VOICE_IMPLEMENTATION_ONCE)
#define HT15_MODE_FM_VOICE_IMPLEMENTATION_ONCE

#include <math.h>

#if defined(__cplusplus)
extern "C" {
#endif

typedef struct {
    i16 open_dbm;
    i16 close_dbm;
    bool8 open;
    u8 close_count;
} fm_voice_state;

static bool8 fm_voice_init(void *v, const void *settings, rf_path_config *out_rf){
    fm_voice_state *st = v;
    const fm_voice_settings *cfg = settings;
    if(!st || !out_rf) return 0;
    st->open_dbm = cfg ? cfg->open_dbm : (i16)-85;
    st->close_dbm = cfg ? cfg->close_dbm : (i16)-87;
    st->open = 0;
    st->close_count = 0;
    out_rf->path = RF_PATH_FM_BASEBAND;
    out_rf->sample_rate_hz = AUDIO_SAMPLE_RATE;
    out_rf->bandwidth_hz = FM_VOICE_BANDWIDTH_HZ;
    out_rf->fm_audio_hz = FM_VOICE_AUDIO_HZ;
    return 1;
}

static void fm_voice_set_ptt(void *v, bool8 keyed){
    (void)v;
    (void)keyed;
}

/* Same gains as the old realtime loop.
 * TX: full-scale PCM -> CFM code ±63 (one code short of the ±64 quantizer).
 * RX: CFM code ±48 -> full-scale audio before the half-scale play. */
static void fm_voice_process(void *v, ht_mode_io *io){
    fm_voice_state *st = v;
    if(!st || !io) return;

    if(io->rssi_fresh){
        i16 dbm = (i16)io->rssi_dbm;
        if(io->monitor){
            st->open = 1;
            st->close_count = 0;
        } else if(st->open){
            if(dbm < st->close_dbm){
                if(++st->close_count >= 3){
                    st->open = 0;
                    st->close_count = 0;
                }
            } else {
                st->close_count = 0;
            }
        } else if(dbm >= st->open_dbm){
            st->open = 1;
            st->close_count = 0;
        }
    }
    io->squelch_open = st->open;

    for(u32 i = 0; i < io->count; i++){
        if(io->ptt){
            i32 pcm = io->mic ? io->mic[i] : 0;
            i32 cfm = (i32)lround(((f64)pcm * 63.0) / (f64)INT32_MAX);
            if(cfm > 63) cfm = 63;
            if(cfm < -64) cfm = -64;
            if(io->rf_out) io->rf_out[i] = (i16)(cfm * RF_FM_COUNT_STEP);
        } else if(st->open && io->speaker && io->rf_in){
            i32 cfm = (i32)io->rf_in[i] / RF_FM_COUNT_STEP;
            f32 x = (f32)cfm / 48.0f;
            if(x > 1.0f) x = 1.0f;
            if(x < -1.0f) x = -1.0f;
            io->speaker[i] = (i32)(x * (f32)(INT32_MAX / 2));
            io->emit_audio = 1;
        }
    }
}

const ht_mode ht_mode_fm_voice = {
    .abi_version = HT_MODE_ABI_VERSION,
    .name = "FM",
    .state_size = sizeof(fm_voice_state),
    .init = fm_voice_init,
    .process = fm_voice_process,
    .set_ptt = fm_voice_set_ptt,
};

#if defined(__cplusplus)
}
#endif

#endif /* HT15_MODE_FM_VOICE_IMPLEMENTATION_ONCE */
#endif /* HT15_MODE_FM_VOICE_IMPLEMENTATION */
