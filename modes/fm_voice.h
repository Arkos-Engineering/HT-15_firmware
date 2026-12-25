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

#include <math.h>

#if defined(__cplusplus)
extern "C" {
#endif

typedef struct {
    i16 open_dbm;
    i16 close_dbm;
    u8 close_count;
} fm_voice_state;

static bool8 fm_voice_init(void *v, const void *settings, rf_path_config *out_rf){
    fm_voice_state *st = v;
    const fm_voice_settings *cfg = settings;
    if(!st || !out_rf) return 0;
    st->open_dbm = cfg ? cfg->open_dbm : (i16)-85;
    st->close_dbm = cfg ? cfg->close_dbm : (i16)-87;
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

/**
 * @brief FM squelch. Opens on signal level and closes after a short delay.
 *
 * Closes after three readings in a row below the close level, about 24 ms, so
 * a fading voice signal does not chop. Monitor holds it open.
 *
 * @param v   FM state from fm_voice_init.
 * @param io  Signal level, monitor button and the last answer.
 * @return    1 if open.
 */
static bool8 fm_voice_squelch(void *v, const ht_mode_io *io){
    fm_voice_state *st = v;
    i16 dbm = (i16)io->rssi_dbm;
    if(!io->monitor && io->squelch_open && dbm < st->close_dbm){
        if(++st->close_count < 3) return 1;
        st->close_count = 0;
        return 0;
    }
    st->close_count = 0;
    return io->monitor || io->squelch_open || dbm >= st->open_dbm;
}

/* Same gains as the old realtime loop.
 * TX: full-scale PCM -> 63/64 of full deviation. The module filters it, then rounds to CFM codes.
 * RX: CFM code ±48 -> full-scale audio before the half-scale play. */
static void fm_voice_process(void *v, ht_mode_io *io){
    (void)v;
    if(!io) return;

    for(u32 i = 0; i < io->count; i++){
        if(io->transmitting){
            i32 pcm = io->mic ? io->mic[i] : 0;
            if(io->rf_out) io->rf_out[i] = (i16)lround(((f64)pcm * 63.0 * RF_FM_COUNT_STEP) / (f64)INT32_MAX);
        } else if(io->squelch_open && io->speaker && io->rf_in){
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
    .squelch = fm_voice_squelch,
    .set_ptt = fm_voice_set_ptt,
};

#if defined(__cplusplus)
}
#endif

#endif /* HT15_MODE_FM_VOICE_IMPLEMENTATION */
