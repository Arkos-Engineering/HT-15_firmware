/* The radio. The rest of the firmware uses these calls and never names a module.
 * To add a module, implement rf_module.h in rf/modules, then include it and bind it in the implementation below.
 * Define HT15_RF_IMPLEMENTATION before including this in one source file. */

#if !defined(HT15_RF_H)
#define HT15_RF_H

#include "rf/rf_module.h"

#if defined(__cplusplus)
extern "C" {
#endif

/* Starts the module. Call it before anything else here. */
rf_err rf_init(void);

/* These return an error or 0 when the module does not supply the operation. */
const rf_caps *rf_get_caps(void);
rf_err rf_configure(const rf_path_config *cfg);
rf_err rf_set_frequency(u32 hz);
rf_err rf_set_tx_power(f32 dbm);
rf_err rf_set_state(rf_state state);
rf_err rf_read_rssi(rf_rssi *out);
u32 rf_read_samples(i16 *out, u32 max_count);
u32 rf_write_samples(const i16 *in, u32 count);

/* Sets how wide a signal the radio transmits and receives, in Hz. Takes any value and gets as close as the module can.
 * The receive filter is never narrower than the signal. rf_bandwidth_hz returns the width after the module's limits.
 * Applies right away while receiving, or at the end of a transmission. It stays set when the mode changes.
 * 0 goes back to the mode's own width. A carrier such as CW only uses the receive half. */
rf_err rf_set_bandwidth(u32 hz);
u32 rf_bandwidth_hz(void);
/* The receive filter only has certain steps. This is the one in use. */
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
