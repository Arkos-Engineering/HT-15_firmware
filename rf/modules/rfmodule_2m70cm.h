/* 2m/70cm module: CC1200 plus the board PA, reset line, and FM/CW register profile.
 * Implements rf_module.h. Only rf.h includes this. */

#if !defined(RFMODULE_2M70CM_H)
#define RFMODULE_2M70CM_H

#include "rf/rf_module.h"

#if defined(RFMODULE_2M70CM_IMPLEMENTATION)
#define CC1200_IMPLEMENTATION
#endif
#include "drivers/cc1200.h"

#if defined(__cplusplus)
extern "C" {
#endif

typedef struct {
    rf_module_hw config; /* gpio0 = CC1200 reset, gpio1 = PA enable, active low */
    cc1200_t radio;
    rf_path_config path_cfg;
    rf_path active_path;
    rf_state radio_state;
    f32 tx_dbm;
    u32 bandwidth_hz; /* 0 = follow the deviation the mode asked for */
    bool8 announced;
} rfmodule_2m70cm_t;

void rfmodule_2m70cm_bind(rf_module *module, rfmodule_2m70cm_t *dev);

#if defined(__cplusplus)
}
#endif

#if defined(RFMODULE_2M70CM_IMPLEMENTATION)
#include <stdio.h>
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/spi.h"
#include "hardware/i2c.h"
#include "hardware/gpio.h"

/* Transmit limits, checked against the center frequency. */
static const rf_band rfmodule_2m70cm_tx_bands[] = {
    /* US ham bands */
    { 144u * MHZ, 148u * MHZ },
    { 420u * MHZ, 450u * MHZ },
    /* US business channels, 47 CFR 90.35. MURS is inside the first and fourth. */
    { 150815000u, 151985000u },
    { 152262500u, 152480000u },
    { 152862500u, 153732500u },
    { 154456250u, 154640000u },
    { 157470000u, 157740000u },
    { 158122500u, 158460000u },
    { 159480000u, 160000000u }, /* the rule goes to 161.610, but the CC1200 has a gap from 160 to 164 MHz */
    { 173203750u, 173396250u },
    { 451006250u, 453018750u },
    { 456006250u, 458018750u },
    { 460650000u, 462537500u }, /* GMRS and FRS sit between this one and the next */
    { 462737500u, 465000000u },
    { 465650000u, 467537500u }, /* and here again */
    { 467737500u, 470000000u },
};

/* Receive has no limit of its own. This lists what cc1200_set_frequency accepts. */
static const rf_band rfmodule_2m70cm_rx_bands[] = {
    { 136700u * KHZ, 162u * MHZ },
    { 162u * MHZ,    192u * MHZ },
    { 205u * MHZ,    240u * MHZ },
    { 273300u * KHZ, 320u * MHZ },
    { 410u * MHZ,    480u * MHZ },
    { 820u * MHZ,    960u * MHZ },
};

static bool8 rfmodule_can_tx(u32 hz){
    ifor(i, array_size(rfmodule_2m70cm_tx_bands)){
        if(hz >= rfmodule_2m70cm_tx_bands[i].lo_hz && hz <= rfmodule_2m70cm_tx_bands[i].hi_hz) return 1;
    }
    return 0;
}

static void rfmodule_spi_transfer(void *ctx, const u8 *tx, u8 *rx, u32 n){
    rfmodule_2m70cm_t *dev = ctx;
    spi_inst_t *spi = (spi_inst_t *)dev->config.spi_port;
    if(tx && rx) spi_write_read_blocking(spi, tx, rx, n);
    else if(tx) spi_write_blocking(spi, tx, n);
    else if(rx) spi_read_blocking(spi, 0, rx, n);
}

static void rfmodule_spi_cs(void *ctx, bool8 level){
    rfmodule_2m70cm_t *dev = ctx;
    gpio_put(dev->config.spi_pin_cs, level);
}

static void rfmodule_bus_delay(void *ctx, u32 us){
    (void)ctx;
    sleep_us(us);
}

/* PA enable is active low. OFF and RX_ONLY both kill the amp. */
static void rfmodule_set_amp(rfmodule_2m70cm_t *dev, bool8 enabled){
    gpio_put(dev->config.pin_gpio1, enabled ? 0 : 1);
}

/* Radiated power through the module amp. Clamp is the limit that keeps the PA alive. */
static void rfmodule_program_power(rfmodule_2m70cm_t *dev){
    f32 amp_gain_db = 41.0f;
    f32 corrected_dbm = dev->tx_dbm;
    if(corrected_dbm > 30.0f) corrected_dbm = 30.0f;
    else if(corrected_dbm < 25.0f) corrected_dbm = 25.0f;
    cc1200_set_output_level(&dev->radio, corrected_dbm - amp_gain_db);
}

/* FM width is 2 x (peak deviation + highest audio frequency). The CC1200 has no transmit filter, so the deviation sets
 * the transmitted width, and cc1200_set_bw fits the receive filter to the same width.
 * The audio is taken as 3.5 kHz wide, the same as in cc1200_set_bw. */
#define RFMODULE_AUDIO_HZ 3500u
/* The smallest and largest deviation the CC1200 can be set to with its 40 MHz crystal. */
#define RFMODULE_DEVIATION_MIN_HZ 20u
#define RFMODULE_DEVIATION_MAX_HZ 623779u

static u32 rfmodule_deviation_hz(const rfmodule_2m70cm_t *dev){
    if(dev->bandwidth_hz){
        u32 half = dev->bandwidth_hz / 2u;
        if(half < RFMODULE_AUDIO_HZ + RFMODULE_DEVIATION_MIN_HZ) return RFMODULE_DEVIATION_MIN_HZ;
        if(half > RFMODULE_AUDIO_HZ + RFMODULE_DEVIATION_MAX_HZ) return RFMODULE_DEVIATION_MAX_HZ;
        return half - RFMODULE_AUDIO_HZ;
    }
    return dev->path_cfg.deviation_hz ? dev->path_cfg.deviation_hz : 5u * KHZ;
}

/* Transparent CFM voice path. Same register block the radio was using for NBFM. */
static void rfmodule_apply_baseband(rfmodule_2m70cm_t *dev){
    cc1200_t *radio = &dev->radio;
    cc1200_write_cmd(radio, CC1200_CMD_SIDLE);

    u8 modcfg = cc1200_read_register(radio, CC1200_REG_MODCFG_DEV_E);
    cc1200_write_register(radio, CC1200_REG_MODCFG_DEV_E, (u8)(modcfg & 0x07));

    u8 mdmcfg2 = cc1200_read_register(radio, CC1200_REG_MDMCFG2);
    mdmcfg2 = (u8)((mdmcfg2 & 0xF0) | 0x01); /* CFM_DATA_EN; upsampler set below */
    cc1200_write_register(radio, CC1200_REG_MDMCFG2, mdmcfg2);
    cc1200_write_register(radio, CC1200_REG_MDMCFG0, 0x41);
    cc1200_write_register(radio, CC1200_REG_MDMCFG1, 0x00);
    cc1200_write_register(radio, CC1200_REG_PKT_CFG2, 0x03);
    cc1200_write_register(radio, CC1200_REG_PKT_CFG1, 0x00);
    cc1200_write_register(radio, CC1200_REG_PKT_CFG0, 0x40);
    cc1200_write_register(radio, CC1200_REG_SYNC_CFG1, 0x00);
    cc1200_write_register(radio, CC1200_REG_SYNC_CFG0, 0x00);
    cc1200_write_register(radio, CC1200_REG_PREAMBLE_CFG1, 0x00);
    cc1200_write_register(radio, CC1200_REG_PREAMBLE_CFG0, 0x0A);
    cc1200_write_register(radio, CC1200_REG_IF_MIX_CFG, 0x1C);
    cc1200_write_register(radio, CC1200_REG_DCFILT_CFG, 0x5D);
    cc1200_write_register(radio, CC1200_REG_IQIC, 0xCB);
    cc1200_write_register(radio, CC1200_REG_AGC_REF, 0x20);
    cc1200_write_register(radio, CC1200_REG_AGC_GAIN_ADJUST, 0x00);
    cc1200_write_register(radio, CC1200_REG_AGC_CS_THR, 0x0A);
    cc1200_write_register(radio, CC1200_REG_AGC_CFG3, 0x83);
    cc1200_write_register(radio, CC1200_REG_AGC_CFG2, 0x0C);
    cc1200_write_register(radio, CC1200_REG_AGC_CFG1, 0x51);
    cc1200_write_register(radio, CC1200_REG_AGC_CFG0, 0x87);
    cc1200_write_register(radio, CC1200_REG_FIFO_CFG, 0x00);
    cc1200_write_register(radio, CC1200_REG_FREQOFF_CFG, 0x00);
    cc1200_write_register(radio, CC1200_REG_TOC_CFG, 0x00);
    cc1200_write_register(radio, CC1200_REG_RFEND_CFG1, 0x3F);
    cc1200_write_register(radio, CC1200_REG_RFEND_CFG0, 0x00);
    cc1200_write_register(radio, CC1200_REG_IOCFG2, 29);
    gpio_init(dev->config.pin_gpio2);
    gpio_set_dir(dev->config.pin_gpio2, GPIO_IN);
    gpio_pull_down(dev->config.pin_gpio2);
    {
        u8 ext = cc1200_read_register(radio, CC1200_REG_EXT_CTRL);
        ext = (u8)(ext & (u8)~(1u << 0));
        cc1200_write_register(radio, CC1200_REG_EXT_CTRL, ext);
    }
    cc1200_write_register(radio, CC1200_REG_CFM_TX_DATA_IN, 0);

    radio->fm_channel_bw = 1;
    {
        float rate = dev->path_cfg.sample_rate_hz
            ? (float)dev->path_cfg.sample_rate_hz
            : (float)AUDIO_SAMPLE_RATE;
        cc1200_set_symbol_rate_sps(radio, rate);
    }
    cc1200_set_upsampler(radio, 64);
    /* set_bw halves this when fm_channel_bw is set, so pass twice the peak deviation. */
    cc1200_set_bw(radio, rfmodule_deviation_hz(dev) * 2u);
}

/* set_bw / set_frequency disturb the CFM bits. Put them back. Does not touch the upsampler. */
static void rfmodule_reassert_baseband(rfmodule_2m70cm_t *dev){
    cc1200_t *radio = &dev->radio;
    u8 m2 = cc1200_read_register(radio, CC1200_REG_MDMCFG2);
    cc1200_write_register(radio, CC1200_REG_MDMCFG2, (u8)(m2 | 0x01));
    cc1200_write_register(radio, CC1200_REG_MDMCFG0, 0x41);
    /* Keep the gain that set_bw picked. It differs from 100 kHz up, and the RSSI offset goes with it. */
    u8 m1 = cc1200_read_register(radio, CC1200_REG_MDMCFG1);
    cc1200_write_register(radio, CC1200_REG_MDMCFG1, (u8)(m1 & CC1200_MDMCFG1_DVGA_GAIN_MASK));
    cc1200_write_register(radio, CC1200_REG_PKT_CFG2, 0x03);
    cc1200_write_register(radio, CC1200_REG_IF_MIX_CFG, 0x1C);
    cc1200_write_register(radio, CC1200_REG_DCFILT_CFG, 0x5D);
    cc1200_write_register(radio, CC1200_REG_IQIC, 0xCB);
    cc1200_write_register(radio, CC1200_REG_FREQOFF_CFG, 0x00);
    cc1200_write_register(radio, CC1200_REG_TOC_CFG, 0x00);
    cc1200_write_register(radio, CC1200_REG_AGC_CS_THR, 0x0A);
}

static bool8 rfmodule_baseband_path(rf_path path){
    return path == RF_PATH_FM_BASEBAND || path == RF_PATH_CARRIER;
}

static void rfmodule_announce(rfmodule_2m70cm_t *dev){
    if(dev->announced) return;
    dev->announced = 1;
    printf("RF RX ready @ %lu kHz (rxBW=%lu Hz, IFMIX=%02X M0=%02X)\n",
        (unsigned long)(dev->radio.current_frequency / KHZ),
        (unsigned long)dev->radio.current_rx_chan_bw_hz,
        cc1200_read_register(&dev->radio, CC1200_REG_IF_MIX_CFG),
        cc1200_read_register(&dev->radio, CC1200_REG_MDMCFG0));
}

static rf_err rfmodule_init(void *self, const rf_module_hw *hw){
    rfmodule_2m70cm_t *dev = self;
    if(!dev) return RF_ERR_PARAM;
    if(hw) dev->config = *hw;
    dev->tx_dbm = 25.0f;
    dev->bandwidth_hz = 0;
    dev->active_path = RF_PATH_NONE;
    dev->radio_state = RF_STATE_IDLE;
    dev->announced = 0;
    dev->radio.bus.ctx = dev;
    dev->radio.bus.transfer = rfmodule_spi_transfer;
    dev->radio.bus.set_cs = rfmodule_spi_cs;
    dev->radio.bus.delay_us = rfmodule_bus_delay;

    gpio_init(dev->config.pin_gpio0);
    gpio_set_dir(dev->config.pin_gpio0, GPIO_OUT);
    gpio_init(dev->config.pin_gpio1);
    gpio_set_dir(dev->config.pin_gpio1, GPIO_OUT);

    if(!dev->config.spi_shared){
        spi_init((spi_inst_t *)dev->config.spi_port, dev->config.spi_baudrate);
        gpio_set_function(dev->config.spi_pin_mosi, GPIO_FUNC_SPI);
        gpio_set_function(dev->config.spi_pin_miso, GPIO_FUNC_SPI);
        gpio_set_function(dev->config.spi_pin_sck, GPIO_FUNC_SPI);
        gpio_init(dev->config.spi_pin_cs);
        gpio_set_dir(dev->config.spi_pin_cs, GPIO_OUT);
        gpio_put(dev->config.spi_pin_cs, 1);
    }
    if(!dev->config.i2c_shared){
        i2c_init((i2c_inst_t *)dev->config.i2c_port, dev->config.i2c_baudrate);
        gpio_set_function(dev->config.i2c_pin_sda, GPIO_FUNC_I2C);
        gpio_set_function(dev->config.i2c_pin_scl, GPIO_FUNC_I2C);
        gpio_pull_up(dev->config.i2c_pin_sda);
        gpio_pull_up(dev->config.i2c_pin_scl);
    }

    rfmodule_set_amp(dev, 0);
    gpio_put(dev->config.pin_gpio0, 0);
    sleep_ms(10);
    gpio_put(dev->config.pin_gpio0, 1);
    sleep_ms(10);
    cc1200_init_defaults(&dev->radio);
    return RF_OK;
}

static const rf_caps *rfmodule_get_caps(void *self){
    (void)self;
    static const rf_caps caps = {
        .name = "2M70CM",
        .paths = RF_PATH_FM_BASEBAND | RF_PATH_CARRIER,
        .tx_bands = rfmodule_2m70cm_tx_bands,
        .tx_band_count = (u8)array_size(rfmodule_2m70cm_tx_bands),
        .rx_bands = rfmodule_2m70cm_rx_bands,
        .rx_band_count = (u8)array_size(rfmodule_2m70cm_rx_bands),
        .max_sample_rate_hz = 625000, /* CFM upsampler x1 against the 40 MHz clock */
        .tx_dbm_min = 25.0f,
        .tx_dbm_max = 30.0f,
        .bandwidth_min_hz = 2u * (RFMODULE_DEVIATION_MIN_HZ + RFMODULE_AUDIO_HZ),
        .bandwidth_max_hz = 2u * (RFMODULE_DEVIATION_MAX_HZ + RFMODULE_AUDIO_HZ),
    };
    return &caps;
}

static rf_err rfmodule_configure(void *self, const rf_path_config *cfg){
    rfmodule_2m70cm_t *dev = self;
    const rf_caps *caps;
    if(!dev || !cfg) return RF_ERR_PARAM;
    caps = rfmodule_get_caps(dev);
    if((caps->paths & cfg->path) == 0 || !rfmodule_baseband_path(cfg->path)) return RF_ERR_UNSUPPORTED;
    dev->path_cfg = *cfg;
    dev->active_path = cfg->path;
    rfmodule_apply_baseband(dev);
    return RF_OK;
}

static rf_err rfmodule_set_frequency(void *self, u32 hz){
    rfmodule_2m70cm_t *dev = self;
    if(!dev) return RF_ERR_PARAM;
    if(dev->radio_state == RF_STATE_TX && !rfmodule_can_tx(hz)) return RF_ERR_PARAM;
    if(!cc1200_set_frequency(&dev->radio, hz)) return RF_ERR_PARAM;
    if(rfmodule_baseband_path(dev->active_path) && dev->radio_state == RF_STATE_RX){
        rfmodule_reassert_baseband(dev);
        cc1200_enter_rx(&dev->radio);
    } else if(rfmodule_baseband_path(dev->active_path) && dev->radio_state == RF_STATE_TX){
        cc1200_enter_tx(&dev->radio);
    }
    return RF_OK;
}

static rf_err rfmodule_set_tx_power(void *self, f32 dbm){
    rfmodule_2m70cm_t *dev = self;
    if(!dev) return RF_ERR_PARAM;
    dev->tx_dbm = dbm;
    if(dev->radio_state == RF_STATE_TX) rfmodule_program_power(dev);
    return RF_OK;
}

static rf_err rfmodule_set_state(void *self, rf_state state){
    rfmodule_2m70cm_t *dev = self;
    if(!dev) return RF_ERR_PARAM;
    if(state == RF_STATE_IDLE){
        cc1200_write_cmd(&dev->radio, CC1200_CMD_SIDLE);
        rfmodule_set_amp(dev, 0);
        dev->radio_state = RF_STATE_IDLE;
        return RF_OK;
    }
    if(!rfmodule_baseband_path(dev->active_path)) return RF_ERR_PARAM;

    if(state == RF_STATE_TX){
        if(!rfmodule_can_tx(dev->radio.current_frequency)) return RF_ERR_PARAM;
        cc1200_write_cmd(&dev->radio, CC1200_CMD_SIDLE);
        rfmodule_set_amp(dev, 1);
        rfmodule_program_power(dev);
        rfmodule_apply_baseband(dev);
        if(dev->radio.current_frequency){
            cc1200_set_frequency(&dev->radio, dev->radio.current_frequency);
        }
        cc1200_write_register(&dev->radio, CC1200_REG_CFM_TX_DATA_IN, 0);
        cc1200_enter_tx(&dev->radio);
        dev->radio_state = RF_STATE_TX;
        return RF_OK;
    }

    rfmodule_apply_baseband(dev);
    if(dev->radio.current_frequency){
        cc1200_set_frequency(&dev->radio, dev->radio.current_frequency);
    }
    rfmodule_reassert_baseband(dev);
    rfmodule_set_amp(dev, 0);
    cc1200_enter_rx(&dev->radio);
    dev->radio_state = RF_STATE_RX;
    rfmodule_announce(dev);
    return RF_OK;
}

static rf_err rfmodule_read_rssi(void *self, rf_rssi *out){
    rfmodule_2m70cm_t *dev = self;
    f32 dbm = 0.0f;
    u8 rssi0 = 0;
    i8 ok;
    if(!dev || !out) return RF_ERR_PARAM;
    ok = cc1200_read_rssi_dbm(&dev->radio, &dbm, &rssi0);
    out->carrier_sense = (bool8)((rssi0 >> 2) & 0x01u);
    out->valid = (ok == 0);
    if(ok == 0) out->dbm = dbm;
    return RF_OK;
}

static u32 rfmodule_read_samples(void *self, i16 *out, u32 max_count){
    rfmodule_2m70cm_t *dev = self;
    i8 cfm;
    i32 sample;
    if(!dev || !out || max_count == 0) return 0;
    if(!rfmodule_baseband_path(dev->active_path)) return 0;
    cfm = (i8)cc1200_read_register(&dev->radio, CC1200_REG_CFM_RX_DATA_OUT);
    sample = (i32)cfm * (i32)RF_FM_COUNT_STEP;
    if(sample > 32767) sample = 32767;
    if(sample < -32768) sample = -32768;
    out[0] = (i16)sample;
    return 1;
}

static u32 rfmodule_write_samples(void *self, const i16 *in, u32 count){
    rfmodule_2m70cm_t *dev = self;
    i32 cfm;
    if(!dev || !in || count == 0) return 0;
    if(!rfmodule_baseband_path(dev->active_path)) return 0;
    if(dev->active_path == RF_PATH_CARRIER){
        cfm = 0;
    } else {
        cfm = (i32)in[0] / (i32)RF_FM_COUNT_STEP;
        if(cfm > 63) cfm = 63;
        if(cfm < -64) cfm = -64;
    }
    cc1200_write_register(&dev->radio, CC1200_REG_CFM_TX_DATA_IN, (u8)(i8)cfm);
    return 1;
}

static u32 rfmodule_rx_bandwidth_hz(void *self){
    rfmodule_2m70cm_t *dev = self;
    if(!dev) return 0;
    return dev->radio.current_rx_chan_bw_hz;
}

static rf_err rfmodule_set_bandwidth(void *self, u32 hz){
    rfmodule_2m70cm_t *dev = self;
    if(!dev) return RF_ERR_PARAM;
    dev->bandwidth_hz = hz;
    /* Going back into receive programs the new width. A transmission does that itself when it ends. */
    if(dev->radio_state == RF_STATE_RX) return rfmodule_set_state(dev, RF_STATE_RX);
    return RF_OK;
}

static u32 rfmodule_bandwidth_hz(void *self){
    rfmodule_2m70cm_t *dev = self;
    if(!dev) return 0;
    return 2u * (rfmodule_deviation_hz(dev) + RFMODULE_AUDIO_HZ);
}

static const rf_module_ops rfmodule_2m70cm_ops = {
    .init = rfmodule_init,
    .get_caps = rfmodule_get_caps,
    .configure = rfmodule_configure,
    .set_frequency = rfmodule_set_frequency,
    .set_tx_power = rfmodule_set_tx_power,
    .set_state = rfmodule_set_state,
    .read_rssi = rfmodule_read_rssi,
    .read_samples = rfmodule_read_samples,
    .write_samples = rfmodule_write_samples,
    .rx_bandwidth_hz = rfmodule_rx_bandwidth_hz,
    .set_bandwidth = rfmodule_set_bandwidth,
    .bandwidth_hz = rfmodule_bandwidth_hz,
};

void rfmodule_2m70cm_bind(rf_module *module, rfmodule_2m70cm_t *dev){
    module->ops = &rfmodule_2m70cm_ops;
    module->self = dev;
}

#endif /* RFMODULE_2M70CM_IMPLEMENTATION */
#endif /* RFMODULE_2M70CM_H */
