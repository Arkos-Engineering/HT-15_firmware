/* Generic RF module interface. Each module in rf/modules implements rf_module_ops.
 * Only rf.h and the modules use this directly. Everything else calls rf.h.
 * A module advertises physical paths. A mode asks for one path.
 * Samples on FM_BASEBAND and CARRIER are signed deviation: ±32767 is ±deviation_hz.
 * RF_FM_COUNT_STEP is the quantizer (32768/64) so a mode can hit exact steps. */

#if !defined(HT15_RF_MODULE_H)
#define HT15_RF_MODULE_H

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
    u32 bandwidth_hz;    /* used until rf_set_bandwidth picks another. 0 = module default */
    u32 fm_audio_hz;     /* FM: highest audio frequency. The deviation is then bandwidth / 2 - this, and deviation_hz is not used.
                          * 0 = bandwidth leaves the deviation alone and only sets what the chip has a control for */
} rf_path_config;

typedef struct {
    f32 dbm;
    bool8 valid;
    bool8 carrier_sense;
} rf_rssi;

/* The connector a module plugs into. Every module gets the same one. */
typedef struct {
    void *spi_port;
    u8 spi_pin_mosi;
    u8 spi_pin_miso;
    u8 spi_pin_sck;
    u8 spi_pin_cs;
    u32 spi_baudrate;
    bool8 spi_shared;

    void *i2c_port;
    u8 i2c_pin_sda;
    u8 i2c_pin_scl;
    u32 i2c_baudrate;
    bool8 i2c_shared;

    u8 pin_gpio0; /* the module decides what these do */
    u8 pin_gpio1;
    u8 pin_gpio2;
    u8 pin_gpio3;
} rf_module_hw;

/* What a module implements. Leave out an operation it does not have. */
typedef struct rf_module_ops {
    rf_err (*init)(void *self, const rf_module_hw *hw);
    const rf_caps *(*get_caps)(void *self);
    rf_err (*configure)(void *self, const rf_path_config *cfg);
    rf_err (*set_frequency)(void *self, u32 hz);
    rf_err (*set_tx_power)(void *self, f32 dbm);
    rf_err (*set_state)(void *self, rf_state state);
    rf_err (*read_rssi)(void *self, rf_rssi *out);
    u32 (*read_samples)(void *self, i16 *out, u32 max_count);
    u32 (*write_samples)(void *self, const i16 *in, u32 count);
    bool8 (*sample_clock)(void *self); /* 1 = read_samples waits for the radio's own sample clock */
    u32 (*rx_bandwidth_hz)(void *self);
    rf_err (*set_bandwidth)(void *self, u32 hz);
    u32 (*bandwidth_hz)(void *self);
} rf_module_ops;

typedef struct {
    const rf_module_ops *ops;
    void *self;
} rf_module;

#if defined(__cplusplus)
}
#endif

#endif /* HT15_RF_MODULE_H */
