/* The radio. The rest of the firmware uses these calls and never names a module.
 * Define HT15_RF_IMPLEMENTATION before including this in one source file.
 *
 * Most code only needs rf_io and the first three calls: rf_init once, then rf_update and rf_process in the realtime loop.
 * To change frequency, mode, bandwidth, power or PTT, write to rf_io.
 *
 * To add a module, implement rf_module.h in rf/modules, then include it and bind it in the implementation below. */

#if !defined(HT15_RF_H)
#define HT15_RF_H

#include "modes/mode.h"

#if defined(__cplusplus)
extern "C" {
#endif

/* ======== Settings ======== */

#define RF_SPI_HZ (10 * MHZ)     /* bus to the module */
#define RF_I2C_HZ (100 * KHZ)    /* shared with the audio codec */
#define RF_SIGNAL_CHECK_US 8000u /* between signal level and squelch checks: 125 times a second */
#define RF_BLOCK_MAX 1u          /* most samples per rf_process call. The 2M/70CM module reads and writes one at a time. */
#define RF_MODE_MEM 64           /* bytes for the state of the running mode */

/* ======== State ======== */

/* The state of the whole radio. The main loop sets what it wants here and reads back what the
 * radio is doing. See ht_mode_io for which core writes what. */
extern ht_mode_io rf_io;

/* ======== Running the radio ======== */

/* The radio core (core 1) owns the chip and its SPI bus, so once it is running only it makes the calls in this file.
 * Core 0 makes them during startup, and changes rf_io after that. rf_get_caps and rf_max_tx_dbm are safe on either core. */

/**
 * @brief Pick the RF module, set up its pins and reset the chip.
 *
 * Call it once at startup, before anything else here. The radio stays idle
 * until rf_io has a mode and rf_update runs.
 *
 * @return  RF_OK, or the module's own init error.
 */
rf_err rf_init(void);

/**
 * @brief Pass whatever changed in rf_io to the chip.
 *
 * Starts and stops transmitting, and changes the mode, bandwidth and
 * frequency. Those three wait for the end of a transmission. Does nothing
 * when nothing changed. Call it before each rf_process.
 */
void rf_update(void);

/**
 * @brief Move a block of samples between the radio and the audio, through the mode.
 *
 * Transmit: the mode turns microphone samples into radio samples.
 * Receive: waits for the radio if it has its own sample clock, then the mode
 * turns radio samples into speaker samples. Also checks the signal level and the
 * mode's squelch about 125 times a second.
 *
 * The work a mode does on the samples, such as a voice codec, runs in here,
 * in the mode's process function.
 *
 * @param mic      Microphone samples. Only used while transmitting.
 * @param speaker  Out: samples to play, or silence.
 * @param count    Samples in each, up to RF_BLOCK_MAX.
 * @return         1 if speaker should be played.
 */
bool8 rf_process(const i32 *mic, i32 *speaker, u32 count);

/* ======== What rf_update and rf_process are made of ======== */

/* These return RF_ERR_UNSUPPORTED or 0 when the module lacks the operation. */

/* ---- What the module can do ---- */

/**
 * @brief Get what the module can do: paths, bands, sample rate and power.
 *
 * @return  The module's limits, or null if there is no module.
 */
const rf_caps *rf_get_caps(void);

/**
 * @brief Report the highest transmit power at a frequency.
 *
 * Comes from the power readings in the module. Does not touch the chip, so
 * either core can call it at any time after rf_init. Does not check that
 * transmitting is allowed there.
 *
 * @param hz  Center frequency in Hz.
 * @return    Power in dBm, or -128 if the module has no readings for that band.
 */
f32 rf_max_tx_dbm(u32 hz);

/* ---- Setup and tuning ---- */

/**
 * @brief Set the module up for a mode. The mode fills cfg in its init.
 *
 * Leaves the chip idle. Follow with rf_set_state to receive or transmit.
 * A width from rf_set_bandwidth still wins over cfg->bandwidth_hz.
 *
 * @param cfg  Path, sample rate, deviation and bandwidth the mode wants.
 * @return     RF_OK, RF_ERR_PARAM, or RF_ERR_UNSUPPORTED if the module does
 *             not have that path.
 */
rf_err rf_configure(const rf_path_config *cfg);

/**
 * @brief Tune the radio. Keeps receiving or transmitting on the new frequency.
 *
 * @param hz  Center frequency in Hz.
 * @return    RF_OK, or RF_ERR_PARAM if the chip can't tune there, or if it is
 *            transmitting and the frequency is outside the transmit bands.
 */
rf_err rf_set_frequency(u32 hz);

/**
 * @brief Set the transmit power. Applies right away if transmitting.
 *
 * The module limits it to what the band allows and the chip can reach, and
 * prints the result on the serial port. rf_max_tx_dbm gives the upper limit.
 *
 * @param dbm  Power at the module output in dBm.
 * @return     RF_OK, or RF_ERR_UNSUPPORTED.
 */
rf_err rf_set_tx_power(f32 dbm);

/**
 * @brief Switch between idle, receive and transmit.
 *
 * Programs the whole path again, including the bandwidth, so it is also how
 * stored settings reach the chip. Call rf_configure first.
 *
 * @param state  RF_STATE_IDLE, RF_STATE_RX or RF_STATE_TX.
 * @return       RF_OK, or RF_ERR_PARAM if nothing is configured or the
 *               frequency is outside the transmit bands.
 */
rf_err rf_set_state(rf_state state);

/* ---- Bandwidth ---- */

/**
 * @brief Set the transmit and receive bandwidth.
 *
 * The main loop writes rf_io.bandwidth_hz instead, and rf_update calls this.
 *
 * Takes any value and gets as close as the module can. The receive filter
 * goes to the next step up, never down. FM voice sets the transmit width with
 * the deviation. In CW only the receive filter changes.
 *
 * While receiving, the chip is programmed before this returns. While
 * transmitting, the value is held and programmed when PTT is released. It
 * stays set when the mode changes.
 *
 * @param hz  Bandwidth in Hz, or 0 for the mode's own.
 * @return    RF_OK, or an error from restarting receive.
 */
rf_err rf_set_bandwidth(u32 hz);

/**
 * @brief Report the bandwidth asked for. Does not change anything.
 *
 * This is the last rf_set_bandwidth value, or the mode's own if none is set,
 * limited to what the module can do.
 *
 * @return  Bandwidth in Hz, or 0 if there is no module.
 */
u32 rf_bandwidth_hz(void);

/**
 * @brief Report the receive filter width on the chip. Does not change anything.
 *
 * The chip only has certain widths, so this can be wider than the bandwidth
 * asked for. Use rf_set_bandwidth to set it.
 *
 * @return  Filter width in Hz, or 0 if there is no module.
 */
u32 rf_rx_bandwidth_hz(void);

/* ---- Signal level and samples ---- */

/**
 * @brief Read the received signal strength and carrier sense.
 *
 * @param out  Out: dbm is only updated when valid is 1.
 * @return     RF_OK, RF_ERR_PARAM, or RF_ERR_UNSUPPORTED while the module is
 *             transmitting audio.
 */
rf_err rf_read_rssi(rf_rssi *out);

/**
 * @brief Read received samples.
 *
 * Waits for the next sample when rf_sample_clock is 1. Otherwise returns the
 * latest one right away and the caller sets the pace.
 *
 * @param out        Out: samples, where full scale is the peak deviation.
 * @param max_count  Room in out. The 2M/70CM module gives one per call.
 * @return           Number of samples written to out.
 */
u32 rf_read_samples(i16 *out, u32 max_count);

/**
 * @brief Send transmit samples, at the sample rate given to rf_configure.
 *
 * Never waits for the radio. The module does its own filtering.
 *
 * @param in     Samples, where full scale is the peak deviation.
 * @param count  Samples in in. The 2M/70CM module takes one per call.
 * @return       Number of samples taken.
 */
u32 rf_write_samples(const i16 *in, u32 count);

/**
 * @brief True if rf_read_samples waits for the radio's own sample clock.
 *
 * The caller should then not time its loop as well. Turns 0 if that clock
 * stops or runs at the wrong rate.
 *
 * @return  1 if the radio sets the pace, 0 if the caller has to.
 */
bool8 rf_sample_clock(void);

#if defined(__cplusplus)
}
#endif

#endif /* HT15_RF_H */

/* ======== Implementation ======== */

#if defined(HT15_RF_IMPLEMENTATION)

#define HT15_RF_MODULE_IMPLEMENTATION
#include "rf/rf_module.h"
#undef HT15_RF_MODULE_IMPLEMENTATION /* the module below includes it again */

#define RFMODULE_2M70CM_IMPLEMENTATION
#include "rf/modules/rfmodule_2m70cm.h"

#if defined(__cplusplus)
extern "C" {
#endif

ht_mode_io rf_io = { .rssi_dbm = -128.0f };

/* The module in use */
static rfmodule_2m70cm_t rf_2m70cm;
static rf_module rf_active;

/* What the chip was last told. rf_update compares it with rf_io. */
static struct {
    const ht_mode *mode;
    u32 frequency_hz;
    u32 bandwidth_hz;
    bool8 ptt;
} rf_applied;

/* Memory for the running mode and its samples */
static _Alignas(8) u8 rf_mode_mem[RF_MODE_MEM];
static i16 rf_block_in[RF_BLOCK_MAX];
static i16 rf_block_out[RF_BLOCK_MAX];

/* ---- Startup ---- */

rf_err rf_init(void){
    const rf_module_hw hw = {
        .spi_port = spi0,
        .spi_pin_mosi = pin_rf_sdi,
        .spi_pin_miso = pin_rf_sdo,
        .spi_pin_sck = pin_rf_sclk,
        .spi_pin_cs = pin_rf_sel,
        .spi_baudrate = RF_SPI_HZ,
        .spi_shared = false,
        .i2c_port = i2c1,
        .i2c_pin_sda = pin_i2c1_sda,
        .i2c_pin_scl = pin_i2c1_scl,
        .i2c_baudrate = RF_I2C_HZ,
        .i2c_shared = true,
        .pin_gpio0 = pin_rf_gpio0,
        .pin_gpio1 = pin_rf_gpio1,
        .pin_gpio2 = pin_rf_gpio2,
        .pin_gpio3 = pin_rf_gpio3,
    };
    rf_io.rf_in = rf_block_in;
    rf_io.rf_out = rf_block_out;
    rfmodule_2m70cm_bind(&rf_active, &rf_2m70cm);
    return rf_active.ops->init(rf_active.self, &hw);
}

/* ---- Applying changes from rf_io ---- */

/**
 * @brief Set the module up for a mode and start receiving.
 *
 * @param mode  Mode to start.
 * @return      1 if it started. If not, the last mode has to be started again.
 */
static bool8 rf_start_mode(const ht_mode *mode){
    rf_path_config cfg = {0};
    if(!mode || mode->abi_version != HT_MODE_ABI_VERSION) return 0;
    if(mode->state_size > RF_MODE_MEM){
        printf("RF mode %s state %lu exceeds %u\n", mode->name, (unsigned long)mode->state_size, RF_MODE_MEM);
        return 0;
    }
    memset(rf_mode_mem, 0, mode->state_size);
    if(!mode->init(rf_mode_mem, 0, &cfg)) return 0;
    rf_err err = rf_configure(&cfg);
    if(err != RF_OK){
        printf("RF mode %s unsupported (%d)\n", mode->name, (int)err);
        return 0;
    }
    rf_applied.frequency_hz = rf_io.frequency_hz;
    rf_set_frequency(rf_applied.frequency_hz);
    rf_set_state(RF_STATE_RX);
    rf_io.squelch_open = 0;
    rf_io.active_mode = mode;
    printf("RF mode %s\n", mode->name);
    return 1;
}

/**
 * @brief Start or stop transmitting.
 *
 * Stays in receive if the frequency is outside the transmit bands.
 *
 * @param on  1 to transmit, 0 to receive.
 */
static void rf_transmit(bool8 on){
    const ht_mode *mode = rf_io.active_mode;
    if(rf_io.transmitting == on) return;
    if(on) rf_set_tx_power(rf_io.tx_dbm);
    if(rf_set_state(on ? RF_STATE_TX : RF_STATE_RX) != RF_OK && on){
        printf("RF can't transmit on %lu kHz\n", (unsigned long)(rf_applied.frequency_hz / KHZ));
        return;
    }
    rf_io.transmitting = on;
    if(mode && mode->set_ptt) mode->set_ptt(rf_mode_mem, on);
}

void rf_update(void){
    bool8 ptt = rf_io.ptt;
    __dmb(); /* the main loop writes ptt last, so the frequency and mode read below are at least as new */
    if(!ptt) rf_transmit(0);

    if(!rf_io.transmitting){
        const ht_mode *mode = rf_io.mode;
        u32 bandwidth_hz = rf_io.bandwidth_hz;
        if(bandwidth_hz != rf_applied.bandwidth_hz){
            rf_applied.bandwidth_hz = bandwidth_hz;
            rf_set_bandwidth(bandwidth_hz);
        }
        if(mode != rf_applied.mode){
            rf_applied.mode = mode;
            if(!rf_start_mode(mode)) rf_start_mode(rf_io.active_mode);
        }
        u32 frequency_hz = rf_io.frequency_hz;
        if(frequency_hz != rf_applied.frequency_hz){
            rf_applied.frequency_hz = frequency_hz;
            rf_set_frequency(frequency_hz);
        }
    }

    /* Only on the press, so a refused PTT is not tried again on every sample. */
    if(ptt && !rf_applied.ptt) rf_transmit(1);
    rf_applied.ptt = ptt;
}

/* ---- Moving samples ---- */

/**
 * @brief Read the signal level and ask the mode about the squelch.
 */
static void rf_check_signal(void){
    const ht_mode *mode = rf_io.active_mode;
    rf_rssi rssi = {0};
    if(rf_read_rssi(&rssi) == RF_OK){
        rf_io.carrier_sense = rssi.carrier_sense;
        if(rssi.valid) rf_io.rssi_dbm = (f32)(i16)rssi.dbm; /* whole dBm, like the thresholds */
    }
    rf_io.rx_filter_hz = rf_rx_bandwidth_hz();
    if(mode) rf_io.squelch_open = ht_mode_squelch(mode, rf_mode_mem, &rf_io);
}

bool8 rf_process(const i32 *mic, i32 *speaker, u32 count){
    static u64 last_check_us;
    const ht_mode *mode = rf_io.active_mode;
    if(count > RF_BLOCK_MAX) count = RF_BLOCK_MAX;
    rf_io.mic = mic;
    rf_io.speaker = speaker;
    rf_io.count = count;
    rf_io.emit_audio = 0;
    rf_io.time_us = time_us_64();
    memset(speaker, 0, count * sizeof *speaker);
    if(rf_io.transmitting){
        memset(rf_block_out, 0, sizeof rf_block_out);
        if(mode) mode->process(rf_mode_mem, &rf_io);
        rf_write_samples(rf_block_out, count);
    } else {
        if(rf_io.time_us - last_check_us >= RF_SIGNAL_CHECK_US){
            last_check_us = rf_io.time_us;
            rf_check_signal();
        }
        rf_read_samples(rf_block_in, count);
        if(mode) mode->process(rf_mode_mem, &rf_io);
    }
    rf_io.radio_clock = rf_sample_clock();
    return rf_io.emit_audio;
}

/* ---- Passed on to the module ---- */

const rf_caps *rf_get_caps(void){
    if(!rf_active.ops || !rf_active.ops->get_caps) return 0;
    return rf_active.ops->get_caps(rf_active.self);
}

f32 rf_max_tx_dbm(u32 hz){
    const rf_power_table *table = rf_power_find(rf_get_caps(), hz);
    return table ? rf_power_max_dbm(table, hz) : -128.0f;
}

rf_err rf_configure(const rf_path_config *cfg){
    if(!rf_active.ops || !rf_active.ops->configure) return RF_ERR_UNSUPPORTED;
    return rf_active.ops->configure(rf_active.self, cfg);
}

rf_err rf_set_frequency(u32 hz){
    if(!rf_active.ops || !rf_active.ops->set_frequency) return RF_ERR_UNSUPPORTED;
    return rf_active.ops->set_frequency(rf_active.self, hz);
}

rf_err rf_set_tx_power(f32 dbm){
    if(!rf_active.ops || !rf_active.ops->set_tx_power) return RF_ERR_UNSUPPORTED;
    return rf_active.ops->set_tx_power(rf_active.self, dbm);
}

rf_err rf_set_state(rf_state state){
    if(!rf_active.ops || !rf_active.ops->set_state) return RF_ERR_UNSUPPORTED;
    return rf_active.ops->set_state(rf_active.self, state);
}

rf_err rf_set_bandwidth(u32 hz){
    if(!rf_active.ops || !rf_active.ops->set_bandwidth) return RF_ERR_UNSUPPORTED;
    return rf_active.ops->set_bandwidth(rf_active.self, hz);
}

u32 rf_bandwidth_hz(void){
    if(!rf_active.ops || !rf_active.ops->bandwidth_hz) return 0;
    return rf_active.ops->bandwidth_hz(rf_active.self);
}

u32 rf_rx_bandwidth_hz(void){
    if(!rf_active.ops || !rf_active.ops->rx_bandwidth_hz) return 0;
    return rf_active.ops->rx_bandwidth_hz(rf_active.self);
}

rf_err rf_read_rssi(rf_rssi *out){
    if(!rf_active.ops || !rf_active.ops->read_rssi) return RF_ERR_UNSUPPORTED;
    return rf_active.ops->read_rssi(rf_active.self, out);
}

u32 rf_read_samples(i16 *out, u32 max_count){
    if(!rf_active.ops || !rf_active.ops->read_samples) return 0;
    return rf_active.ops->read_samples(rf_active.self, out, max_count);
}

u32 rf_write_samples(const i16 *in, u32 count){
    if(!rf_active.ops || !rf_active.ops->write_samples) return 0;
    return rf_active.ops->write_samples(rf_active.self, in, count);
}

bool8 rf_sample_clock(void){
    if(!rf_active.ops || !rf_active.ops->sample_clock) return 0;
    return rf_active.ops->sample_clock(rf_active.self);
}

#if defined(__cplusplus)
}
#endif

#endif /* HT15_RF_IMPLEMENTATION */
