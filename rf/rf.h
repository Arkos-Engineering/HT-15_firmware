/* The radio. The rest of the firmware uses these calls and never names a module.
 * To add a module, implement rf_module.h in rf/modules, then include it and bind it in the implementation below.
 * Define HT15_RF_IMPLEMENTATION before including this in one source file. */

#if !defined(HT15_RF_H)
#define HT15_RF_H

#include "rf/rf_module.h"

#if defined(__cplusplus)
extern "C" {
#endif

/**
 * @brief Pick the RF module, set up its pins and reset the chip.
 *
 * Call it once at startup, before anything else here. The radio stays idle
 * until rf_configure and rf_set_state.
 *
 * @return  RF_OK, or the module's own init error.
 */
rf_err rf_init(void);

/* Call these from the radio core (core 1) once it is running. It owns the
 * chip and its SPI bus. Core 0 only calls them during startup.
 * They return RF_ERR_UNSUPPORTED or 0 when the module lacks the operation. */

/**
 * @brief Get what the module can do: paths, bands, sample rate and power.
 *
 * @return  The module's limits, or null if there is no module.
 */
const rf_caps *rf_get_caps(void);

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
 * @param dbm  Power at the module output in dBm. The module clamps it to the
 *             range in rf_get_caps.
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

/**
 * @brief Set the transmit and receive bandwidth.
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

#if defined(__cplusplus)
}
#endif

#endif /* HT15_RF_H */

#if defined(HT15_RF_IMPLEMENTATION)
#if !defined(HT15_RF_IMPLEMENTATION_ONCE)
#define HT15_RF_IMPLEMENTATION_ONCE

#define RFMODULE_2M70CM_IMPLEMENTATION
#include "rf/modules/rfmodule_2m70cm.h"

#if defined(__cplusplus)
extern "C" {
#endif

static rfmodule_2m70cm_t rf_2m70cm;
static rf_module rf_active;

rf_err rf_init(void){
    const rf_module_hw hw = {
        .spi_port = spi0,
        .spi_pin_mosi = pin_rf_sdi,
        .spi_pin_miso = pin_rf_sdo,
        .spi_pin_sck = pin_rf_sclk,
        .spi_pin_cs = pin_rf_sel,
        .spi_baudrate = 10 * MHZ,
        .spi_shared = false,
        .i2c_port = i2c1,
        .i2c_pin_sda = pin_i2c1_sda,
        .i2c_pin_scl = pin_i2c1_scl,
        .i2c_baudrate = 100 * KHZ,
        .i2c_shared = true,
        .pin_gpio0 = pin_rf_gpio0,
        .pin_gpio1 = pin_rf_gpio1,
        .pin_gpio2 = pin_rf_gpio2,
        .pin_gpio3 = pin_rf_gpio3,
    };
    rfmodule_2m70cm_bind(&rf_active, &rf_2m70cm);
    return rf_active.ops->init(rf_active.self, &hw);
}

const rf_caps *rf_get_caps(void){
    if(!rf_active.ops || !rf_active.ops->get_caps) return 0;
    return rf_active.ops->get_caps(rf_active.self);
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

u32 rf_rx_bandwidth_hz(void){
    if(!rf_active.ops || !rf_active.ops->rx_bandwidth_hz) return 0;
    return rf_active.ops->rx_bandwidth_hz(rf_active.self);
}

rf_err rf_set_bandwidth(u32 hz){
    if(!rf_active.ops || !rf_active.ops->set_bandwidth) return RF_ERR_UNSUPPORTED;
    return rf_active.ops->set_bandwidth(rf_active.self, hz);
}

u32 rf_bandwidth_hz(void){
    if(!rf_active.ops || !rf_active.ops->bandwidth_hz) return 0;
    return rf_active.ops->bandwidth_hz(rf_active.self);
}

#if defined(__cplusplus)
}
#endif

#endif /* HT15_RF_IMPLEMENTATION_ONCE */
#endif /* HT15_RF_IMPLEMENTATION */
