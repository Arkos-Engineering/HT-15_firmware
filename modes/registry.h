/* The modes built into the firmware.
 * Define HT15_MODE_REGISTRY_IMPLEMENTATION before including this in one source file.
 * That also builds the modes listed here. */
#if !defined(HT15_MODE_REGISTRY_H)
#define HT15_MODE_REGISTRY_H

#include "modes/mode.h"

#if defined(__cplusplus)
extern "C" {
#endif

extern const ht_mode *const ht_modes[];
extern const u32 ht_mode_count;

#if defined(__cplusplus)
}
#endif

#endif /* HT15_MODE_REGISTRY_H */

#if defined(HT15_MODE_REGISTRY_IMPLEMENTATION)
#if !defined(HT15_MODE_REGISTRY_IMPLEMENTATION_ONCE)
#define HT15_MODE_REGISTRY_IMPLEMENTATION_ONCE

#define HT15_MODE_FM_VOICE_IMPLEMENTATION
#include "modes/fm_voice.h"

/* modes/cw.h is not built in, and is untested on a radio. To enable it, define HT15_MODE_CW_IMPLEMENTATION
 * and include it here, add &ht_mode_cw to the list, and give the radio core a way to call ht_rf_use_mode(). */
const ht_mode *const ht_modes[] = {
    &ht_mode_fm_voice,
};
const u32 ht_mode_count = array_size(ht_modes);

#endif /* HT15_MODE_REGISTRY_IMPLEMENTATION_ONCE */
#endif /* HT15_MODE_REGISTRY_IMPLEMENTATION */
