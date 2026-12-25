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

#define HT15_MODE_CW_IMPLEMENTATION
#include "modes/cw.h"

const ht_mode *const ht_modes[] = {
    &ht_mode_fm_voice,
    &ht_mode_cw,
};
const u32 ht_mode_count = array_size(ht_modes);

#endif /* HT15_MODE_REGISTRY_IMPLEMENTATION_ONCE */
#endif /* HT15_MODE_REGISTRY_IMPLEMENTATION */
