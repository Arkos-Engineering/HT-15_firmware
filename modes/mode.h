/* A mode is one on-air behavior (FM voice, CW, a third-party digital mode).
 * It asks the module for a path during init, then processes sample blocks.
 * The host supplies state_size bytes. Modes do not allocate. */

#if !defined(HT15_MODE_H)
#define HT15_MODE_H

#include "rf/rf.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define HT_MODE_ABI_VERSION 2u

typedef struct {
    const i16 *rf_in;
    i16 *rf_out;
    const i32 *mic;
    i32 *speaker;
    u32 count;
    f32 rssi_dbm;
    bool8 ptt;
    bool8 monitor;       /* force the squelch open */
    bool8 emit_audio;    /* mode sets this when speaker[] should be played */
    bool8 squelch_open;  /* the last answer from the mode's squelch */
    u64 time_us;
} ht_mode_io;

typedef struct ht_mode {
    u32 abi_version;
    c_str name;
    u32 state_size;
    bool8 (*init)(void *state, const void *settings, rf_path_config *out_rf);
    void (*process)(void *state, ht_mode_io *io);
    /* Decides if the squelch is open. Called while receiving, about 125 times a second,
     * after each new io->rssi_dbm. io->squelch_open still holds the last answer.
     * Leave it out for a mode without a squelch, which is then always open. */
    bool8 (*squelch)(void *state, const ht_mode_io *io);
    void (*set_ptt)(void *state, bool8 keyed);
} ht_mode;

/**
 * @brief Ask a mode if its squelch is open.
 *
 * @param mode   Mode to ask.
 * @param state  That mode's state.
 * @param io     Signal level, monitor button and the last answer.
 * @return       1 if open, or if the mode has no squelch.
 */
static inline bool8 ht_mode_squelch(const ht_mode *mode, void *state, const ht_mode_io *io){
    return mode->squelch ? mode->squelch(state, io) : 1;
}

#if defined(__cplusplus)
}
#endif

#endif /* HT15_MODE_H */
