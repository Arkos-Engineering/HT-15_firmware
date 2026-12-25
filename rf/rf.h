/* Generic RF module interface.
 * A module advertises physical paths. A mode asks for one path.
 * Samples on FM_BASEBAND and CARRIER are signed deviation: ±32767 is ±deviation_hz.
 * RF_FM_COUNT_STEP is the quantizer (32768/64) so a mode can hit exact steps.
 * Define HT15_RF_IMPLEMENTATION before including this in one source file. */

#if !defined(HT15_RF_H)
#define HT15_RF_H

#include "definitions.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define RF_FM_COUNT_STEP 512

typedef enum {
    RF_OK = 0,
    RF_ERR_MISSING,
    RF_ERR_PARAM,
    RF_ERR_UNSUPPORTED,
    RF_ERR_UNIMPLEMENTED,
    RF_ERR_INIT,
} rf_err;

typedef enum {
    RF_STATE_IDLE = 0,
    RF_STATE_RX,
    RF_STATE_TX,
} rf_state;

typedef enum {
    RF_PATH_NONE        = 0,
    RF_PATH_FM_BASEBAND = 1u << 0, /* instantaneous-frequency samples */
    RF_PATH_IQ          = 1u << 1, /* complex baseband */
    RF_PATH_PACKET      = 1u << 2, /* chip modem and FIFO */
    RF_PATH_CARRIER     = 1u << 3, /* keyed unmodulated carrier */
} rf_path;

typedef struct {
    u32 lo_hz;
    u32 hi_hz;
} rf_band;

typedef struct {
    c_str name;
    u32 paths;
    const rf_band *tx_bands;
    u8 tx_band_count;
    const rf_band *rx_bands;
    u8 rx_band_count;
    u32 max_sample_rate_hz;
    f32 tx_dbm_min;
    f32 tx_dbm_max;
} rf_caps;

typedef struct {
    rf_path path;
    u32 sample_rate_hz;
    u32 deviation_hz;    /* peak Hz that full-scale i16 represents. 0 = module default */
    u32 rx_bandwidth_hz; /* 0 = module derives it from the path */
} rf_path_config;

typedef struct {
    f32 dbm;
    bool8 valid;
    bool8 carrier_sense;
} rf_rssi;

typedef struct rf_module_ops {
    rf_err (*init)(void *self, const void *hw);
    const rf_caps *(*get_caps)(void *self);
    rf_err (*configure)(void *self, const rf_path_config *cfg);
    rf_err (*set_frequency)(void *self, u32 hz);
    rf_err (*set_tx_power)(void *self, f32 dbm);
    rf_err (*set_state)(void *self, rf_state state);
    rf_err (*read_rssi)(void *self, rf_rssi *out);
    u32 (*read_samples)(void *self, i16 *out, u32 max_count);
    u32 (*write_samples)(void *self, const i16 *in, u32 count);
    u32 (*rx_bandwidth_hz)(void *self);
} rf_module_ops;

typedef struct {
    const rf_module_ops *ops;
    void *self;
} rf_module;

/* These return an error or 0 when the module does not supply the operation. */
rf_err rf_module_init(rf_module *m, const void *hw);
const rf_caps *rf_get_caps(rf_module *m);
rf_err rf_configure(rf_module *m, const rf_path_config *cfg);
rf_err rf_set_frequency(rf_module *m, u32 hz);
rf_err rf_set_tx_power(rf_module *m, f32 dbm);
rf_err rf_set_state(rf_module *m, rf_state state);
rf_err rf_read_rssi(rf_module *m, rf_rssi *out);
u32 rf_read_samples(rf_module *m, i16 *out, u32 max_count);
u32 rf_write_samples(rf_module *m, const i16 *in, u32 count);
u32 rf_rx_bandwidth_hz(rf_module *m);

#if defined(__cplusplus)
}
#endif

#endif /* HT15_RF_H */

#if defined(HT15_RF_IMPLEMENTATION)
#if !defined(HT15_RF_IMPLEMENTATION_ONCE)
#define HT15_RF_IMPLEMENTATION_ONCE

#if defined(__cplusplus)
extern "C" {
#endif

rf_err rf_module_init(rf_module *m, const void *hw){
    if(!m || !m->ops || !m->ops->init) return RF_ERR_UNSUPPORTED;
    return m->ops->init(m->self, hw);
}

const rf_caps *rf_get_caps(rf_module *m){
    if(!m || !m->ops || !m->ops->get_caps) return 0;
    return m->ops->get_caps(m->self);
}

rf_err rf_configure(rf_module *m, const rf_path_config *cfg){
    if(!m || !m->ops || !m->ops->configure) return RF_ERR_UNSUPPORTED;
    return m->ops->configure(m->self, cfg);
}

rf_err rf_set_frequency(rf_module *m, u32 hz){
    if(!m || !m->ops || !m->ops->set_frequency) return RF_ERR_UNSUPPORTED;
    return m->ops->set_frequency(m->self, hz);
}

rf_err rf_set_tx_power(rf_module *m, f32 dbm){
    if(!m || !m->ops || !m->ops->set_tx_power) return RF_ERR_UNSUPPORTED;
    return m->ops->set_tx_power(m->self, dbm);
}

rf_err rf_set_state(rf_module *m, rf_state state){
    if(!m || !m->ops || !m->ops->set_state) return RF_ERR_UNSUPPORTED;
    return m->ops->set_state(m->self, state);
}

rf_err rf_read_rssi(rf_module *m, rf_rssi *out){
    if(!m || !m->ops || !m->ops->read_rssi) return RF_ERR_UNSUPPORTED;
    return m->ops->read_rssi(m->self, out);
}

u32 rf_read_samples(rf_module *m, i16 *out, u32 max_count){
    if(!m || !m->ops || !m->ops->read_samples) return 0;
    return m->ops->read_samples(m->self, out, max_count);
}

u32 rf_write_samples(rf_module *m, const i16 *in, u32 count){
    if(!m || !m->ops || !m->ops->write_samples) return 0;
    return m->ops->write_samples(m->self, in, count);
}

u32 rf_rx_bandwidth_hz(rf_module *m){
    if(!m || !m->ops || !m->ops->rx_bandwidth_hz) return 0;
    return m->ops->rx_bandwidth_hz(m->self);
}

#if defined(__cplusplus)
}
#endif

#endif /* HT15_RF_IMPLEMENTATION_ONCE */
#endif /* HT15_RF_IMPLEMENTATION */
