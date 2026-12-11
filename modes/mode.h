/* A mode is one on-air behavior (FM voice, CW, a third-party digital mode).
 * It asks the module for a path during init, then processes sample blocks.
 * The host supplies state_size bytes. Modes do not allocate. */

#if !defined(HT15_MODE_H)
#define HT15_MODE_H

#include "rf/rf.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define HT_MODE_ABI_VERSION 1u

typedef struct {
    const i16 *rf_in;
    i16 *rf_out;
    const i32 *mic;
    i32 *speaker;
    u32 count;
    f32 rssi_dbm;
    bool8 rssi_fresh;
    bool8 ptt;
    bool8 monitor;       /* force the squelch open */
    bool8 emit_audio;    /* mode sets this when speaker[] should be played */
    bool8 squelch_open;  /* mode reports this for the status log */
    u64 time_us;
} ht_mode_io;

typedef struct ht_mode {
    u32 abi_version;
    c_str name;
    u32 state_size;
    bool8 (*init)(void *state, const void *settings, rf_path_config *out_rf);
    void (*process)(void *state, ht_mode_io *io);
    void (*set_ptt)(void *state, bool8 keyed);
} ht_mode;

#if defined(__cplusplus)
}
#endif

#endif /* HT15_MODE_H */
