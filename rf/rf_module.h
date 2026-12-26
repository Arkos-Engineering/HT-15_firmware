/* What an RF module has to provide. Each module in rf/modules implements rf_module_ops.
 * Only rf.h and the modules use this directly. Everything else calls rf.h.
 * Define HT15_RF_MODULE_IMPLEMENTATION before including this in one source file.
 *
 * What is where:
 *   Shared types          errors, states, paths and the sample format
 *   What a module can do  bands, power tables, limits
 *   What it is given      the pins and buses, and what a mode asks for
 *   The interface         the functions a module implements
 *   Power helpers         turn the power asked for into a chip setting */

#if !defined(HT15_RF_MODULE_H)
#define HT15_RF_MODULE_H

#include "definitions.h"

#if defined(__cplusplus)
extern "C" {
#endif

/* ======== Shared types ======== */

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

/* How a mode and a module exchange the signal. A module lists the ones it has, and a mode asks for one. */
typedef enum {
    RF_PATH_NONE        = 0,
    RF_PATH_FM_BASEBAND = 1u << 0, /* instantaneous-frequency samples */
    RF_PATH_IQ          = 1u << 1, /* complex baseband */
    RF_PATH_PACKET      = 1u << 2, /* chip modem and FIFO */
    RF_PATH_CARRIER     = 1u << 3, /* keyed unmodulated carrier */
} rf_path;

/* Samples on FM_BASEBAND and CARRIER are signed deviation: ±32767 is the peak deviation.
 * This is the step between two levels on the CC1200 (32768 / 64), so a mode can hit exact steps. */
#define RF_FM_COUNT_STEP 512

typedef struct {
    f32 dbm;
    bool8 valid;
    bool8 carrier_sense;
} rf_rssi;

/* ======== What a module can do ======== */

/* A frequency range. Both ends are included. */
typedef struct {
    u32 lo_hz;
    u32 hi_hz;
} rf_band;

/* One power meter reading: at hz, with the radio chip set to drive_dbm, the meter showed output_w. */
typedef struct {
    u32 hz;
    f32 drive_dbm;
    f32 output_w;
} rf_power_reading;

/* Output power correction for one band. It turns the power asked for into the chip setting that gives it.
 * Readings can be in any order. Take them at one level and several frequencies, at one frequency and several levels, or both.
 * The gain (output minus drive) is interpolated between readings. Past the last one, the nearest gain is used. */
typedef struct {
    rf_band band;
    f32 min_dbm;       /* lowest and highest output allowed */
    f32 max_dbm;
    f32 drive_max_dbm; /* highest setting of the radio chip */
    const rf_power_reading *readings;
    u8 reading_count;
} rf_power_table;

typedef struct {
    c_str name;
    u32 paths;               /* rf_path values, combined with | */
    const rf_band *tx_bands; /* the module checks these itself */
    u8 tx_band_count;
    const rf_band *rx_bands;
    u8 rx_band_count;
    u32 max_sample_rate_hz;
    const rf_power_table *tx_power;
    u8 tx_power_count;
} rf_caps;

/* ======== What a module is given ======== */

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

/* What a mode asks for. */
typedef struct {
    rf_path path;
    u32 sample_rate_hz;
    u32 deviation_hz;    /* peak Hz that full-scale i16 represents. 0 = module default */
    u32 bandwidth_hz;    /* used until rf_set_bandwidth picks another. 0 = module default */
    u32 fm_audio_hz;     /* FM: highest audio frequency. The deviation is then bandwidth / 2 - this, and deviation_hz is not used.
                          * 0 = bandwidth leaves the deviation alone and only sets what the chip has a control for */
} rf_path_config;

/* ======== The interface ======== */

/* self is the module's own state. Leave out an operation the module does not have, except init.
 * Core 0 makes these calls during startup, and core 1 after that. Only get_caps can be called from either at any time. */
typedef struct rf_module_ops {
    /* Startup and setup */
    rf_err (*init)(void *self, const rf_module_hw *hw);             /* set up pins, reset the chip. Leaves it idle with the amp off. */
    const rf_caps *(*get_caps)(void *self);                         /* must not touch the chip */
    rf_err (*configure)(void *self, const rf_path_config *cfg);     /* set up a path for a mode. Leaves the chip idle. */

    /* Tuning, power and state */
    rf_err (*set_frequency)(void *self, u32 hz);                    /* keeps receiving or transmitting */
    rf_err (*set_tx_power)(void *self, f32 dbm);                    /* at the antenna. The module limits it. */
    rf_err (*set_state)(void *self, rf_state state);                /* refuses to transmit outside the transmit bands */

    /* Bandwidth */
    rf_err (*set_bandwidth)(void *self, u32 hz);                    /* 0 = the mode's own */
    u32 (*bandwidth_hz)(void *self);                                /* the one asked for */
    u32 (*rx_bandwidth_hz)(void *self);                             /* the receive filter the chip really uses */

    /* Signal level and samples */
    rf_err (*read_rssi)(void *self, rf_rssi *out);
    u32 (*read_samples)(void *self, i16 *out, u32 max_count);       /* returns how many it wrote */
    u32 (*write_samples)(void *self, const i16 *in, u32 count);     /* returns how many it took. Never waits. */
    bool8 (*sample_clock)(void *self);                              /* 1 = read_samples waits for the radio's own sample clock */
} rf_module_ops;

/* A module: its functions and its state. */
typedef struct {
    const rf_module_ops *ops;
    void *self;
} rf_module;

/* ======== Power helpers ======== */

/**
 * @brief Find the power table for a frequency.
 *
 * @param caps  The module's limits, or null.
 * @param hz    Center frequency in Hz.
 * @return      The table whose band has hz in it, or null if none does.
 */
const rf_power_table *rf_power_find(const rf_caps *caps, u32 hz);

/**
 * @brief Work out the highest output power at a frequency.
 *
 * This is the table's max_dbm, or less if the chip runs out of drive first.
 *
 * @param table  Power table for hz.
 * @param hz     Center frequency in Hz.
 * @return       Output in dBm.
 */
f32 rf_power_max_dbm(const rf_power_table *table, u32 hz);

/**
 * @brief Turn the output power wanted into the chip setting that gives it.
 *
 * Output is limited to the table's range, and to what the chip can drive.
 *
 * @param table       Power table for hz.
 * @param hz          Center frequency in Hz.
 * @param output_dbm  Output wanted in dBm.
 * @return            Chip setting in dBm.
 */
f32 rf_power_drive_dbm(const rf_power_table *table, u32 hz, f32 output_dbm);

/**
 * @brief Turn a chip setting into the output power it gives.
 *
 * @param table      Power table for hz.
 * @param hz         Center frequency in Hz.
 * @param drive_dbm  Chip setting in dBm.
 * @return           Expected output in dBm.
 */
f32 rf_power_output_dbm(const rf_power_table *table, u32 hz, f32 drive_dbm);

#if defined(__cplusplus)
}
#endif

#endif /* HT15_RF_MODULE_H */

/* ======== Implementation ======== */

#if defined(HT15_RF_MODULE_IMPLEMENTATION)
#include <math.h>

#if defined(__cplusplus)
extern "C" {
#endif

/**
 * @brief Interpolate between two points. Gives y0 if both are at the same x.
 */
static f32 rf_power_lerp(f32 x, f32 x0, f32 y0, f32 x1, f32 y1){
    return x1 == x0 ? y0 : y0 + (y1 - y0) * (x - x0) / (x1 - x0);
}

/**
 * @brief Work out the gain from the readings taken at one exact frequency.
 *
 * @param table     Power table.
 * @param hz        Frequency of at least one reading.
 * @param dbm       Level to look up.
 * @param by_drive  1 if dbm is the chip setting, 0 if it is the output.
 * @return          Gain in dB.
 */
static f32 rf_power_gain_at(const rf_power_table *table, u32 hz, f32 dbm, bool8 by_drive){
    bool8 has_lo = 0, has_hi = 0;
    f32 lo = 0.0f, hi = 0.0f, lo_gain = 0.0f, hi_gain = 0.0f;
    ifor(i, table->reading_count){
        const rf_power_reading *r = &table->readings[i];
        if(r->hz != hz) continue;
        f32 output_dbm = 10.0f * log10f(r->output_w * 1000.0f);
        f32 level = by_drive ? r->drive_dbm : output_dbm;
        f32 gain = output_dbm - r->drive_dbm;
        if(level <= dbm && (!has_lo || level > lo)){ has_lo = 1; lo = level; lo_gain = gain; }
        if(level >= dbm && (!has_hi || level < hi)){ has_hi = 1; hi = level; hi_gain = gain; }
    }
    if(!has_lo) return hi_gain;
    if(!has_hi) return lo_gain;
    return rf_power_lerp(dbm, lo, lo_gain, hi, hi_gain);
}

/**
 * @brief Work out the gain at any frequency and level.
 *
 * Uses the nearest frequencies with readings, one below hz and one above.
 *
 * @param table     Power table.
 * @param hz        Center frequency in Hz.
 * @param dbm       Level to look up.
 * @param by_drive  1 if dbm is the chip setting, 0 if it is the output.
 * @return          Gain in dB.
 */
static f32 rf_power_gain(const rf_power_table *table, u32 hz, f32 dbm, bool8 by_drive){
    u32 lo_hz = 0, hi_hz = 0;
    ifor(i, table->reading_count){
        u32 at = table->readings[i].hz;
        if(at <= hz && at > lo_hz) lo_hz = at;
        if(at >= hz && (!hi_hz || at < hi_hz)) hi_hz = at;
    }
    if(!lo_hz) lo_hz = hi_hz;
    if(!hi_hz) hi_hz = lo_hz;
    return rf_power_lerp((f32)hz, (f32)lo_hz, rf_power_gain_at(table, lo_hz, dbm, by_drive),
        (f32)hi_hz, rf_power_gain_at(table, hi_hz, dbm, by_drive));
}

const rf_power_table *rf_power_find(const rf_caps *caps, u32 hz){
    if(!caps) return 0;
    ifor(i, caps->tx_power_count){
        const rf_power_table *table = &caps->tx_power[i];
        if(table->reading_count && hz >= table->band.lo_hz && hz <= table->band.hi_hz) return table;
    }
    return 0;
}

f32 rf_power_output_dbm(const rf_power_table *table, u32 hz, f32 drive_dbm){
    return drive_dbm + rf_power_gain(table, hz, drive_dbm, 1);
}

f32 rf_power_max_dbm(const rf_power_table *table, u32 hz){
    f32 chip_max = rf_power_output_dbm(table, hz, table->drive_max_dbm);
    return chip_max < table->max_dbm ? chip_max : table->max_dbm;
}

f32 rf_power_drive_dbm(const rf_power_table *table, u32 hz, f32 output_dbm){
    f32 max_dbm = rf_power_max_dbm(table, hz);
    f32 drive_dbm;
    if(output_dbm < table->min_dbm) output_dbm = table->min_dbm;
    if(output_dbm > max_dbm) output_dbm = max_dbm;
    drive_dbm = output_dbm - rf_power_gain(table, hz, output_dbm, 0);
    return drive_dbm < table->drive_max_dbm ? drive_dbm : table->drive_max_dbm;
}

#if defined(__cplusplus)
}
#endif

#endif /* HT15_RF_MODULE_IMPLEMENTATION */
