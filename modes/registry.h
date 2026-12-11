#if !defined(HT15_MODE_REGISTRY_H)
#define HT15_MODE_REGISTRY_H

#include "modes/fm_voice.h"
#include "modes/cw.h"

static const ht_mode *const ht_modes[] = {
    &ht_mode_fm_voice,
    &ht_mode_cw,
};

#define HT_MODE_COUNT (sizeof(ht_modes) / sizeof(ht_modes[0]))

#endif /* HT15_MODE_REGISTRY_H */
