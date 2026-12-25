#if !defined(HT15_MODE_REGISTRY_H)
#define HT15_MODE_REGISTRY_H

#include "modes/fm_voice.h"

/* modes/cw.h is not built in, and is untested on a radio. To enable it, include it here, add &ht_mode_cw
 * to the list, and give the radio core a way to call ht_rf_use_mode(). */
static const ht_mode *const ht_modes[] = {
    &ht_mode_fm_voice,
};

#define HT_MODE_COUNT (sizeof(ht_modes) / sizeof(ht_modes[0]))

#endif /* HT15_MODE_REGISTRY_H */
