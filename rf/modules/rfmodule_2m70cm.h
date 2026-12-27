/* 2M/70CM module: a CC1200 radio chip, a power amp and an antenna switch.
 * Implements rf_module.h. Only rf.h includes this.
 *
 * What is where:
 *   Settings         everything worth tuning: bands, power, bandwidth, receive gain, audio, timing
 *   Types            the module's state
 *   Implementation   chip access, power, path setup, transmit audio, receive clock,
 *                    then the functions rf_module.h asks for, and the table that lists them */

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

/* ======== Settings ======== */

/* ---- Bands, in Hz ---- */

/* Where transmitting is allowed. Checked against the center frequency. */
static const rf_band rfmodule_2m70cm_tx_bands[] = {
    { 144u * MHZ, 174u * MHZ }, /* 2M ham, MURS and VHF business */
    { 420u * MHZ, 470u * MHZ }, /* 70CM ham and UHF business */
};

/* The CC1200 has no band between these two, so transmitting there is refused. 160 and 164 MHz themselves are fine. */
static const rf_band rfmodule_2m70cm_tx_gap = { 160u * MHZ, 164u * MHZ };

/* Where the chip can receive. There is no other limit. This lists what cc1200_set_frequency accepts. */
static const rf_band rfmodule_2m70cm_rx_bands[] = {
    { 136700u * KHZ, 162u * MHZ },
    { 162u * MHZ,    192u * MHZ },
    { 205u * MHZ,    240u * MHZ },
    { 273300u * KHZ, 320u * MHZ },
    { 410u * MHZ,    480u * MHZ },
    { 820u * MHZ,    960u * MHZ },
};

/* ---- Transmit power ---- */

#define RFMODULE_2M70CM_TX_DBM_DEFAULT 25.0f /* dBm at the antenna, until rfmodule_2m70cm_set_tx_power is called */
#define RFMODULE_2M70CM_DRIVE_MAX_DBM 14.0f  /* dBm, highest setting cc1200_set_output_level takes */
#define RFMODULE_2M70CM_DRIVE_MIN_DBM -16.0f /* dBm, lowest */

/* Power meter readings into a dummy load. To add one, transmit and copy "drive" from the serial log and the watts from the meter. */
static const rf_power_reading rfmodule_2m70cm_2m_readings[] = {
    /* frequency   drive    meter */
    { 144u * MHZ, 10.0f, 0.11f },
    { 148u * MHZ, 10.0f, 0.15f },
};
static const rf_power_reading rfmodule_2m70cm_70cm_readings[] = {
    { 439u * MHZ, -1.0f, 0.42f },
    { 439u * MHZ,  5.0f, 1.26f },
};

/* One table per transmit band. Above 148 MHz there are no readings yet, so 148 to 174 MHz uses the 148 MHz gain.
 * All of 420 to 470 MHz uses the 439 MHz gain.
 * 31 dBm is the most that has been measured on 70CM. On 2M the chip runs out of drive well before 30. */
static const rf_power_table rfmodule_2m70cm_tx_power[] = {
    { .band = { 144u * MHZ, 174u * MHZ }, .min_dbm = 25.0f, .max_dbm = 30.0f, .drive_max_dbm = RFMODULE_2M70CM_DRIVE_MAX_DBM,
      .readings = rfmodule_2m70cm_2m_readings, .reading_count = (u8)array_size(rfmodule_2m70cm_2m_readings) },
    { .band = { 420u * MHZ, 470u * MHZ }, .min_dbm = 25.0f, .max_dbm = 31.0f, .drive_max_dbm = RFMODULE_2M70CM_DRIVE_MAX_DBM,
      .readings = rfmodule_2m70cm_70cm_readings, .reading_count = (u8)array_size(rfmodule_2m70cm_70cm_readings) },
};

/* ---- Bandwidth, used when the mode does not ask for one ---- */

#define RFMODULE_2M70CM_BANDWIDTH_DEFAULT_HZ 25000u
#define RFMODULE_2M70CM_DEVIATION_DEFAULT_HZ 5000u /* peak FM deviation */
#define RFMODULE_2M70CM_BANDWIDTH_MAX_HZ 1666667u  /* widest receive filter. The narrowest is 9470 Hz. */
#define RFMODULE_2M70CM_DEVIATION_MIN_HZ 20u       /* one step. 0 would send no modulation. */

/* ---- Chip registers for raw samples ---- */

typedef struct {
    u16 address;
    u8 value;
} rfmodule_2m70cm_register;

/* Fixed chip settings that make the CC1200 pass raw frequency samples instead of packets.
 * Every mode that works on samples uses them, whatever the frequency, bandwidth or power. Those are set in code.
 * Written in this order when a mode starts, when PTT changes and when the bandwidth changes in receive.
 * Bit meanings are in the CC1200 user guide (SWRU346). */
static const rfmodule_2m70cm_register rfmodule_2m70cm_raw_sample_registers[] = {
    /* Samples instead of packets */
    { CC1200_REG_MDMCFG0,         0x41 }, /* transparent mode on */
    { CC1200_REG_MDMCFG1,         0x00 }, /* FIFOs off */
    { CC1200_REG_PKT_CFG2,        0x03 }, /* transparent serial format */
    { CC1200_REG_PKT_CFG1,        0x00 }, /* no error correction, whitening or CRC */
    { CC1200_REG_PKT_CFG0,        0x40 }, /* endless packet */
    { CC1200_REG_SYNC_CFG1,       0x00 }, /* no sync word */
    { CC1200_REG_SYNC_CFG0,       0x00 },
    { CC1200_REG_PREAMBLE_CFG1,   0x00 }, /* no preamble */
    { CC1200_REG_PREAMBLE_CFG0,   0x0A }, /* preamble detection off */
    /* Receiver front end */
    { CC1200_REG_IF_MIX_CFG,      0x1C }, /* intermediate frequency: 40 MHz / (filter decimation x 8) */
    { CC1200_REG_DCFILT_CFG,      0x5D }, /* DC offset set by hand, not tracked */
    { CC1200_REG_IQIC,            0xCB }, /* image rejection on */
    /* Receive gain (AGC). The gain limits are steps in the chip's table: 0 is the most gain, 17 the least. */
    { CC1200_REG_AGC_REF,         0x36 }, /* target level after the channel filter, dB. TI's rule gives at least 0x31 for 17 kHz. */
    { CC1200_REG_AGC_GAIN_ADJUST, 0x00 }, /* RSSI offset. 0, because the driver adds its own. */
    { CC1200_REG_AGC_CS_THR,      0x0A }, /* carrier sense threshold, dB */
    { CC1200_REG_AGC_CFG3,        0x91 }, /* never freeze the gain. Low 5 bits: least gain, step 17, about -21 dB. */
    { CC1200_REG_AGC_CFG2,        0x00 }, /* best linearity. Low 5 bits: most gain, step 0, about 39 dB. */
    { CC1200_REG_AGC_CFG1,        0x51 }, /* average over 32 samples */
    { CC1200_REG_AGC_CFG0,        0x87 }, /* 7 dB hysteresis, up to 60 dB per change */
    /* Not used on this path */
    { CC1200_REG_FIFO_CFG,        0x00 },
    { CC1200_REG_FREQOFF_CFG,     0x00 }, /* no frequency offset correction */
    { CC1200_REG_TOC_CFG,         0x00 }, /* no symbol timing correction */
    { CC1200_REG_RFEND_CFG1,      0x3F }, /* stay in receive, no timeout */
    { CC1200_REG_RFEND_CFG0,      0x00 }, /* go idle after transmit */
};

/* Written again after tuning in receive, with the values above. */
static const u16 rfmodule_2m70cm_retune_registers[] = {
    CC1200_REG_PKT_CFG2, CC1200_REG_IF_MIX_CFG, CC1200_REG_DCFILT_CFG, CC1200_REG_IQIC,
    CC1200_REG_FREQOFF_CFG, CC1200_REG_TOC_CFG, CC1200_REG_AGC_CS_THR,
};

/* ---- Transmit audio ---- */

#define RFMODULE_2M70CM_TX_OVERSAMPLE 4u     /* CFM codes sent per audio sample */
#define RFMODULE_2M70CM_TX_CUTOFF 0.4625f    /* of the audio sample rate: 3.7 kHz at 8 kHz. Flat to 3 kHz, -2 dB at 3.5 kHz, -58 dB from 4.5 kHz. */
#define RFMODULE_2M70CM_TX_TAPS 24u          /* filter length, in audio samples */
#define RFMODULE_2M70CM_TX_PHASES 64u        /* filter positions between two audio samples */
#define RFMODULE_2M70CM_TX_KAISER_BETA 5.0f  /* filter window. Higher rejects more but is less sharp. */
#define RFMODULE_2M70CM_TX_RING 64u          /* most CFM codes waiting for the chip. A power of two. */
#define RFMODULE_2M70CM_TX_RING_TARGET 12u   /* codes to keep waiting. More adds delay, fewer risks gaps. */
#define RFMODULE_2M70CM_TX_RATE_TRIM 0.0002f /* rate change per code away from the target */

/* ---- Timing ---- */

#define RFMODULE_2M70CM_RESET_MS 10u           /* chip reset pulse, and the wait after it */
#define RFMODULE_2M70CM_CLOCK_ERROR_PERCENT 5u /* the chip's sample clock is not used if it is off by more than this */
#define RFMODULE_2M70CM_TX_CLOCK_WAIT_MS 5u    /* give up on the transmit clock after this long without a tick */
#define RFMODULE_2M70CM_TX_WINDOW 64u          /* ticks per check of the transmit clock. A power of two. */
#define RFMODULE_2M70CM_RX_WINDOW 256u         /* ticks per check of the receive clock. A power of two. */
#define RFMODULE_2M70CM_RX_MISSED_MAX 16u      /* give up on the receive clock after this many missed ticks in a row */
#define RFMODULE_2M70CM_RX_BAD_WINDOWS_MAX 3u  /* or after this many bad checks in a row */

/* ======== What the module can do ======== */

static const rf_caps rfmodule_2m70cm_caps = {
    .name = "2M70CM",
    .paths = RF_PATH_FM_BASEBAND | RF_PATH_CARRIER,
    .tx_bands = rfmodule_2m70cm_tx_bands,
    .tx_band_count = (u8)array_size(rfmodule_2m70cm_tx_bands),
    .rx_bands = rfmodule_2m70cm_rx_bands,
    .rx_band_count = (u8)array_size(rfmodule_2m70cm_rx_bands),
    .max_sample_rate_hz = 625000, /* CFM upsampler x1 against the 40 MHz clock */
    .tx_power = rfmodule_2m70cm_tx_power,
    .tx_power_count = (u8)array_size(rfmodule_2m70cm_tx_power),
};

/* ======== Types ======== */

/* Transmit audio on its way to the chip. The interrupt owns r, ticks, gaps and window_us. */
typedef struct {
    f32 history[RFMODULE_2M70CM_TX_TAPS];
    f32 position; /* where the next code falls between two audio samples, 0 to 1 */
    volatile i8 ring[RFMODULE_2M70CM_TX_RING];
    volatile u32 w;
    volatile u32 r;
    volatile u32 ticks;
    volatile u32 gaps; /* the chip asked for a code and none was ready */
    volatile bool8 clocked;
    u32 window_us;
    u32 waiting;
} rfmodule_2m70cm_tx_audio;

typedef struct {
    rf_module_hw config; /* gpio0 = CC1200 reset, gpio1 = PA enable, active low */
    cc1200_t radio;
    rf_path_config path_cfg;
    rf_path active_path;
    rf_state radio_state;
    f32 tx_dbm;
    u32 bandwidth_hz; /* 0 = use the one the mode asked for */
    f32 tx_drive_dbm; /* these two are only for the line printed after each transmission */
    bool8 tx_limited;
    rfmodule_2m70cm_tx_audio tx;
    bool8 rx_clocked;
    u8 rx_missed;
    u8 rx_bad_windows;
    u32 rx_ticks;
    u32 rx_tick_us;
    u32 rx_window_us;
} rfmodule_2m70cm_t;

/**
 * @brief Connect the module's functions and state to rf.h. Call it before init.
 *
 * @param module  Out: the function table and state to use.
 * @param dev     Module state. It has to stay in memory.
 */
void rfmodule_2m70cm_bind(rf_module *module, rfmodule_2m70cm_t *dev);

#if defined(__cplusplus)
}
#endif

/* ======== Implementation ======== */

#if defined(RFMODULE_2M70CM_IMPLEMENTATION)
#include <stdio.h>
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/spi.h"
#include "hardware/i2c.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"

#define RFMODULE_2M70CM_CFM_DATA_EN 0x01u        /* MDMCFG2: samples go through the CFM registers */
#define RFMODULE_2M70CM_BURST_ADDR_INCR_EN 0x01u /* EXT_CTRL */
#define RFMODULE_2M70CM_GPIO2_RX_TICK 29u        /* IOCFG2: ticks when there is a new receive sample */
#define RFMODULE_2M70CM_GPIO2_TX_TICK 30u        /* IOCFG2: ticks when the chip takes a transmit sample */

/* ---- Chip access and amp ---- */

static void rfmodule_2m70cm_spi_transfer(void *ctx, const u8 *tx, u8 *rx, u32 n){
    rfmodule_2m70cm_t *dev = ctx;
    spi_inst_t *spi = (spi_inst_t *)dev->config.spi_port;
    if(tx && rx) spi_write_read_blocking(spi, tx, rx, n);
    else if(tx) spi_write_blocking(spi, tx, n);
    else if(rx) spi_read_blocking(spi, 0, rx, n);
}

static void rfmodule_2m70cm_spi_cs(void *ctx, bool8 level){
    rfmodule_2m70cm_t *dev = ctx;
    gpio_put(dev->config.spi_pin_cs, level);
}

static void rfmodule_2m70cm_bus_delay(void *ctx, u32 us){
    (void)ctx;
    sleep_us(us);
}

/* PA enable is active low. OFF and RX_ONLY both kill the amp. */
static void rfmodule_2m70cm_set_amp(rfmodule_2m70cm_t *dev, bool8 enabled){
    gpio_put(dev->config.pin_gpio1, enabled ? 0 : 1);
}

/* ---- Bands and power ---- */

/**
 * @brief True if hz is inside one of the transmit bands and the chip has a band for it.
 *
 * Only checks the center frequency, not the edges of the signal.
 *
 * @param hz  Center frequency in Hz.
 * @return    1 if transmitting is allowed there, 0 otherwise.
 */
static bool8 rfmodule_2m70cm_can_tx(u32 hz){
    if(hz > rfmodule_2m70cm_tx_gap.lo_hz && hz < rfmodule_2m70cm_tx_gap.hi_hz) return 0;
    ifor(i, array_size(rfmodule_2m70cm_tx_bands)){
        if(hz >= rfmodule_2m70cm_tx_bands[i].lo_hz && hz <= rfmodule_2m70cm_tx_bands[i].hi_hz) return 1;
    }
    return 0;
}

/**
 * @brief Set the chip's output for the power asked for at this frequency.
 *
 * Uses the power table for the band, which also holds the limits that keep
 * the amp alive. The chip moves in 0.5 dB steps. Prints only if there is no
 * table for the frequency.
 *
 * @param dev  Module state, already tuned to the transmit frequency.
 */
static void rfmodule_2m70cm_program_power(rfmodule_2m70cm_t *dev){
    u32 hz = dev->radio.current_frequency;
    const rf_power_table *table = rf_power_find(&rfmodule_2m70cm_caps, hz);
    if(!table){
        dev->tx_drive_dbm = cc1200_set_output_level(&dev->radio, RFMODULE_2M70CM_DRIVE_MIN_DBM);
        dev->tx_limited = 1;
        printf("RF TX power: no table for %lu kHz, using the lowest\n", (unsigned long)(hz / KHZ));
        return;
    }
    dev->tx_drive_dbm = cc1200_set_output_level(&dev->radio, rf_power_drive_dbm(table, hz, dev->tx_dbm));
    dev->tx_limited = dev->tx_dbm < table->min_dbm || dev->tx_dbm > rf_power_max_dbm(table, hz);
}

/* ---- Bandwidth and sample rate ---- */

/**
 * @brief Audio sample rate the mode asked for, or AUDIO_SAMPLE_RATE if 0.
 */
static u32 rfmodule_2m70cm_sample_rate_hz(const rfmodule_2m70cm_t *dev){
    return dev->path_cfg.sample_rate_hz ? dev->path_cfg.sample_rate_hz : AUDIO_SAMPLE_RATE;
}

/**
 * @brief Report the bandwidth to use. Does not write to the chip.
 *
 * Takes the rfmodule_2m70cm_set_bandwidth value, else the mode's, else the default,
 * and limits it to the widest receive filter.
 *
 * @param self  Module state.
 * @return      Bandwidth in Hz, or 0 if self is null.
 */
static u32 rfmodule_2m70cm_bandwidth_hz(void *self){
    rfmodule_2m70cm_t *dev = self;
    u32 hz;
    if(!dev) return 0;
    hz = dev->bandwidth_hz ? dev->bandwidth_hz : dev->path_cfg.bandwidth_hz;
    if(!hz) hz = RFMODULE_2M70CM_BANDWIDTH_DEFAULT_HZ;
    return hz > RFMODULE_2M70CM_BANDWIDTH_MAX_HZ ? RFMODULE_2M70CM_BANDWIDTH_MAX_HZ : hz;
}

/**
 * @brief Work out the peak FM deviation to program.
 *
 * If the mode gave fm_audio_hz, the deviation follows the bandwidth, because
 * an FM signal is 2 x (peak deviation + highest audio frequency) wide.
 * Otherwise it is the mode's deviation_hz, or 5 kHz if that is 0.
 *
 * @param dev  Module state.
 * @return     Peak deviation in Hz, never less than one chip step.
 */
static u32 rfmodule_2m70cm_deviation_hz(rfmodule_2m70cm_t *dev){
    if(dev->path_cfg.fm_audio_hz){
        u32 half = rfmodule_2m70cm_bandwidth_hz(dev) / 2u;
        u32 min_half = dev->path_cfg.fm_audio_hz + RFMODULE_2M70CM_DEVIATION_MIN_HZ;
        return half < min_half ? RFMODULE_2M70CM_DEVIATION_MIN_HZ : half - dev->path_cfg.fm_audio_hz;
    }
    return dev->path_cfg.deviation_hz ? dev->path_cfg.deviation_hz : RFMODULE_2M70CM_DEVIATION_DEFAULT_HZ;
}

/* ---- Path setup ---- */

static bool8 rfmodule_2m70cm_baseband_path(rf_path path){
    return path == RF_PATH_FM_BASEBAND || path == RF_PATH_CARRIER;
}

/**
 * @brief Write one of the rfmodule_2m70cm_raw_sample_registers again.
 *
 * @param dev      Module state.
 * @param address  Register in that table. Does nothing if it isn't there.
 */
static void rfmodule_2m70cm_rewrite_register(rfmodule_2m70cm_t *dev, u16 address){
    ifor(i, array_size(rfmodule_2m70cm_raw_sample_registers)){
        if(rfmodule_2m70cm_raw_sample_registers[i].address != address) continue;
        cc1200_write_register(&dev->radio, address, rfmodule_2m70cm_raw_sample_registers[i].value);
        return;
    }
}

/**
 * @brief Switch the chip to frequency samples, with rfmodule_2m70cm_raw_sample_registers.
 *
 * @param dev  Module state. The chip must be idle.
 */
static void rfmodule_2m70cm_write_raw_sample_registers(rfmodule_2m70cm_t *dev){
    cc1200_t *radio = &dev->radio;
    u8 value = cc1200_read_register(radio, CC1200_REG_MODCFG_DEV_E);
    cc1200_write_register(radio, CC1200_REG_MODCFG_DEV_E, (u8)(value & 0x07)); /* normal mode, 2-FSK. Keep the deviation. */

    value = cc1200_read_register(radio, CC1200_REG_MDMCFG2);
    cc1200_write_register(radio, CC1200_REG_MDMCFG2, (u8)((value & 0xF0) | RFMODULE_2M70CM_CFM_DATA_EN)); /* the upsampler is set later */

    ifor(i, array_size(rfmodule_2m70cm_raw_sample_registers)){
        cc1200_write_register(radio, rfmodule_2m70cm_raw_sample_registers[i].address, rfmodule_2m70cm_raw_sample_registers[i].value);
    }
}

/**
 * @brief Send the chip's sample clock to GPIO2, as an input on this side.
 *
 * @param dev       Module state.
 * @param tx_audio  1 for the transmit clock, 0 for the receive clock.
 */
static void rfmodule_2m70cm_route_sample_clock(rfmodule_2m70cm_t *dev, bool8 tx_audio){
    u8 pin = dev->config.pin_gpio2;
    cc1200_write_register(&dev->radio, CC1200_REG_IOCFG2, tx_audio ? RFMODULE_2M70CM_GPIO2_TX_TICK : RFMODULE_2M70CM_GPIO2_RX_TICK);
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_IN);
    gpio_pull_down(pin);
}

/**
 * @brief Set the sample rate, FM deviation and receive filter.
 *
 * @param dev       Module state.
 * @param tx_audio  1 when about to transmit audio.
 */
static void rfmodule_2m70cm_set_rates(rfmodule_2m70cm_t *dev, bool8 tx_audio){
    cc1200_t *radio = &dev->radio;
    f32 rate = (f32)rfmodule_2m70cm_sample_rate_hz(dev);
    /* The chip gives one receive sample per symbol, but takes 16 transmit samples per symbol. */
    if(tx_audio) rate = rate * (f32)RFMODULE_2M70CM_TX_OVERSAMPLE / 16.0f;
    cc1200_set_symbol_rate_sps(radio, rate);
    cc1200_set_upsampler(radio, 64);
    /* set_bw halves this when fm_channel_bw is set, so pass twice the peak deviation. */
    radio->fm_channel_bw = 1;
    cc1200_set_bw(radio, rfmodule_2m70cm_deviation_hz(dev) * 2u);
    /* set_bw also picks a receive filter from the deviation. This is the one that counts. */
    cc1200_set_rx_chan_bw(radio, rfmodule_2m70cm_bandwidth_hz(dev));
}

/**
 * @brief Program the whole FM or CW path. Leaves the chip idle.
 *
 * @param dev  Module state.
 * @param tx   1 to get ready to transmit, 0 to receive.
 */
static void rfmodule_2m70cm_apply_baseband(rfmodule_2m70cm_t *dev, bool8 tx){
    bool8 tx_audio = tx && dev->active_path == RF_PATH_FM_BASEBAND;
    cc1200_t *radio = &dev->radio;
    cc1200_write_cmd(radio, CC1200_CMD_SIDLE);
    rfmodule_2m70cm_write_raw_sample_registers(dev);
    rfmodule_2m70cm_route_sample_clock(dev, tx_audio);

    u8 ext = cc1200_read_register(radio, CC1200_REG_EXT_CTRL);
    cc1200_write_register(radio, CC1200_REG_EXT_CTRL, (u8)(ext & (u8)~RFMODULE_2M70CM_BURST_ADDR_INCR_EN));
    cc1200_write_register(radio, CC1200_REG_CFM_TX_DATA_IN, 0);
    rfmodule_2m70cm_set_rates(dev, tx_audio);
}

/**
 * @brief Put back the path registers that setting the bandwidth or frequency changes.
 *
 * Does not touch the upsampler.
 *
 * @param dev  Module state.
 */
static void rfmodule_2m70cm_reassert_baseband(rfmodule_2m70cm_t *dev){
    cc1200_t *radio = &dev->radio;
    u8 value = cc1200_read_register(radio, CC1200_REG_MDMCFG2);
    cc1200_write_register(radio, CC1200_REG_MDMCFG2, (u8)(value | RFMODULE_2M70CM_CFM_DATA_EN));
    rfmodule_2m70cm_rewrite_register(dev, CC1200_REG_MDMCFG0);
    /* Keep the gain that set_bw picked. It differs from 100 kHz up, and the RSSI offset goes with it. */
    value = cc1200_read_register(radio, CC1200_REG_MDMCFG1);
    cc1200_write_register(radio, CC1200_REG_MDMCFG1, (u8)(value & CC1200_MDMCFG1_DVGA_GAIN_MASK));
    ifor(i, array_size(rfmodule_2m70cm_retune_registers)) rfmodule_2m70cm_rewrite_register(dev, rfmodule_2m70cm_retune_registers[i]);
}

/* ---- Transmit audio ----
 * Filters the audio and raises it to 4 samples per audio sample. An interrupt hands one to the chip on each tick of its clock.
 * The mic and the chip run from different crystals, so the rate is trimmed slightly to keep the ring at its target level. */

static f32 rfmodule_2m70cm_tx_taps[RFMODULE_2M70CM_TX_PHASES][RFMODULE_2M70CM_TX_TAPS];
static rfmodule_2m70cm_t *rfmodule_2m70cm_tx_dev; /* the module sending audio now, or null */

/**
 * @brief Modified Bessel function I0, for the Kaiser window.
 */
static f32 rfmodule_2m70cm_bessel_i0(f32 x){
    f32 sum = 1.0f, term = 1.0f;
    for(u32 k = 1; k < 20; k++){
        term *= (x / (2.0f * (f32)k)) * (x / (2.0f * (f32)k));
        sum += term;
    }
    return sum;
}

/**
 * @brief Fill the transmit low-pass table. Runs once, from rfmodule_2m70cm_init.
 *
 * Kaiser-windowed sinc, with one row per position between two audio samples.
 * Each row is scaled to a gain of 1.
 */
static void rfmodule_2m70cm_tx_filter_init(void){
    ifor(p, RFMODULE_2M70CM_TX_PHASES){
        f32 sum = 0.0f;
        ifor(n, RFMODULE_2M70CM_TX_TAPS){
            f32 t = (f32)n + ((f32)p + 0.5f) / (f32)RFMODULE_2M70CM_TX_PHASES - (f32)RFMODULE_2M70CM_TX_TAPS / 2.0f;
            f32 x = 2.0f * RFMODULE_2M70CM_TX_CUTOFF * t * (f32)M_PI;
            f32 u = 2.0f * t / (f32)RFMODULE_2M70CM_TX_TAPS;
            f32 tap = (sinf(x) / x) * rfmodule_2m70cm_bessel_i0(RFMODULE_2M70CM_TX_KAISER_BETA * sqrtf(1.0f - u * u));
            rfmodule_2m70cm_tx_taps[p][n] = tap;
            sum += tap;
        }
        ifor(n, RFMODULE_2M70CM_TX_TAPS) rfmodule_2m70cm_tx_taps[p][n] /= sum;
    }
}

/**
 * @brief Filter the audio history into one CFM code.
 *
 * @param tx        Transmit audio state. history[0] is the newest sample.
 * @param position  Where the code falls between two audio samples, 0 to 1.
 * @return          Code for CFM_TX_DATA_IN, -64 to 64.
 */
static i8 rfmodule_2m70cm_tx_code(const rfmodule_2m70cm_tx_audio *tx, f32 position){
    u32 phase = (u32)(position * (f32)RFMODULE_2M70CM_TX_PHASES);
    const f32 *taps = rfmodule_2m70cm_tx_taps[phase < RFMODULE_2M70CM_TX_PHASES ? phase : RFMODULE_2M70CM_TX_PHASES - 1u];
    f32 sum = 0.0f;
    ifor(n, RFMODULE_2M70CM_TX_TAPS) sum += taps[n] * tx->history[n];
    i32 cfm = (i32)lroundf(sum / (f32)RF_FM_COUNT_STEP);
    if(cfm > 64) cfm = 64;
    if(cfm < -64) cfm = -64;
    return (i8)cfm;
}

/**
 * @brief Turn the GPIO2 transmit clock interrupt on or off for this core.
 */
static void rfmodule_2m70cm_tx_irq_enable(rfmodule_2m70cm_t *dev, bool8 on){
    gpio_set_irq_enabled(dev->config.pin_gpio2, GPIO_IRQ_EDGE_RISE, on);
}

/**
 * @brief Interrupt: hand the next CFM code to the chip.
 *
 * Runs on the radio core, once per tick of the chip's transmit clock. Counts
 * a gap if no code is ready. Turns itself off if the clock is too far
 * off, and rfmodule_2m70cm_tx_push then writes to the chip directly.
 */
static void __not_in_flash_func(rfmodule_2m70cm_tx_irq)(void){
    rfmodule_2m70cm_t *dev = rfmodule_2m70cm_tx_dev;
    if(!dev || !(gpio_get_irq_event_mask(dev->config.pin_gpio2) & GPIO_IRQ_EDGE_RISE)) return;
    gpio_acknowledge_irq(dev->config.pin_gpio2, GPIO_IRQ_EDGE_RISE);
    rfmodule_2m70cm_tx_audio *tx = &dev->tx;
    if(!tx->clocked) return;
    if(tx->r != tx->w){
        i8 code = tx->ring[tx->r % RFMODULE_2M70CM_TX_RING];
        tx->r++;
        cc1200_write_register(&dev->radio, CC1200_REG_CFM_TX_DATA_IN, (u8)code);
    } else {
        tx->gaps++;
    }
    if((tx->ticks & (RFMODULE_2M70CM_TX_WINDOW - 1u)) == 0){
        /* Too far off: not the clock we asked for. One that is much too fast would also leave the core no time
         * for anything else. */
        u32 now = time_us_32();
        u32 took_us = now - tx->window_us;
        u32 want_us = RFMODULE_2M70CM_TX_WINDOW * 1000000u / (rfmodule_2m70cm_sample_rate_hz(dev) * RFMODULE_2M70CM_TX_OVERSAMPLE);
        u32 error_us = want_us / (100u / RFMODULE_2M70CM_CLOCK_ERROR_PERCENT);
        if(tx->ticks && (took_us < want_us - error_us || took_us > want_us + error_us)){
            tx->clocked = 0;
            rfmodule_2m70cm_tx_irq_enable(dev, 0);
        }
        tx->window_us = now;
    }
    tx->ticks++;
}

/**
 * @brief Start transmit audio. The chip must already be transmitting.
 *
 * Clears the filter and queues a little silence, then turns the interrupt on.
 * Must run on the radio core, because the interrupt goes to the core that
 * calls this. Until rfmodule_2m70cm_tx_stop, only the interrupt may use the SPI bus.
 *
 * @param dev  Module state.
 */
static void rfmodule_2m70cm_tx_start(rfmodule_2m70cm_t *dev){
    static bool8 handler_added;
    rfmodule_2m70cm_tx_audio *tx = &dev->tx;
    ifor(n, RFMODULE_2M70CM_TX_TAPS) tx->history[n] = 0.0f;
    ifor(n, RFMODULE_2M70CM_TX_RING) tx->ring[n] = 0;
    tx->position = 0.0f;
    tx->r = 0;
    tx->w = RFMODULE_2M70CM_TX_RING_TARGET;
    tx->ticks = 0;
    tx->gaps = 0;
    tx->waiting = 0;
    tx->window_us = time_us_32();
    tx->clocked = 1;
    rfmodule_2m70cm_tx_dev = dev;
    if(!handler_added){
        gpio_add_raw_irq_handler(dev->config.pin_gpio2, rfmodule_2m70cm_tx_irq);
        irq_set_enabled(IO_IRQ_BANK0, 1);
        handler_added = 1;
    }
    gpio_acknowledge_irq(dev->config.pin_gpio2, GPIO_IRQ_EDGE_RISE);
    rfmodule_2m70cm_tx_irq_enable(dev, 1);
}

/**
 * @brief End transmit audio and free the SPI bus for other calls.
 *
 * Does nothing if transmit audio is not running.
 *
 * @param dev  Module state.
 */
static void rfmodule_2m70cm_tx_stop(rfmodule_2m70cm_t *dev){
    if(rfmodule_2m70cm_tx_dev != dev) return;
    rfmodule_2m70cm_tx_irq_enable(dev, 0);
    rfmodule_2m70cm_tx_dev = 0;
    dev->tx.clocked = 0;
}

/**
 * @brief Filter one audio sample and queue about four CFM codes from it.
 *
 * Never waits for the chip. If its clock stops or never starts,
 * turns the interrupt off and writes one code per audio sample instead.
 *
 * @param dev     Module state, after rfmodule_2m70cm_tx_start.
 * @param sample  Audio sample, where full scale is the peak deviation.
 */
static void rfmodule_2m70cm_tx_push(rfmodule_2m70cm_t *dev, i16 sample){
    rfmodule_2m70cm_tx_audio *tx = &dev->tx;
    for(u32 n = RFMODULE_2M70CM_TX_TAPS - 1u; n > 0; n--) tx->history[n] = tx->history[n - 1u];
    tx->history[0] = (f32)sample;

    if(tx->clocked && tx->ticks){
        u32 level = tx->w - tx->r;
        bool8 full = level + RFMODULE_2M70CM_TX_OVERSAMPLE + 1u > RFMODULE_2M70CM_TX_RING;
        tx->waiting = full ? tx->waiting + 1u : 0;
        if(!full){
            f32 trim = 1.0f + RFMODULE_2M70CM_TX_RATE_TRIM * ((f32)level - (f32)RFMODULE_2M70CM_TX_RING_TARGET);
            while(tx->position < 1.0f){
                tx->ring[tx->w % RFMODULE_2M70CM_TX_RING] = rfmodule_2m70cm_tx_code(tx, tx->position);
                tx->w++;
                tx->position += trim / (f32)RFMODULE_2M70CM_TX_OVERSAMPLE;
            }
            tx->position -= 1.0f;
        }
    } else if(tx->clocked){
        tx->waiting++; /* the clock has not started yet */
    }
    /* Stopped or never started. */
    if(tx->clocked && tx->waiting >= rfmodule_2m70cm_sample_rate_hz(dev) / (1000u / RFMODULE_2M70CM_TX_CLOCK_WAIT_MS)){
        rfmodule_2m70cm_tx_irq_enable(dev, 0);
        tx->clocked = 0;
    }
    /* No usable clock: one code per audio sample, straight to the chip. */
    if(!tx->clocked) cc1200_write_register(&dev->radio, CC1200_REG_CFM_TX_DATA_IN, (u8)rfmodule_2m70cm_tx_code(tx, 0.0f));
}

/* ---- Receive clock ---- */

/**
 * @brief True if the receive clock has ticked since the last call.
 *
 * @param dev  Module state.
 * @return     1 once per tick, 0 otherwise.
 */
static bool8 rfmodule_2m70cm_rx_edge(rfmodule_2m70cm_t *dev){
    u32 pin = dev->config.pin_gpio2;
    /* The raw latch. It holds an edge that came while the loop was busy. */
    if(!((io_bank0_hw->intr[pin / 8u] >> (4u * (pin % 8u))) & GPIO_IRQ_EDGE_RISE)) return 0;
    gpio_acknowledge_irq(pin, GPIO_IRQ_EDGE_RISE);
    return 1;
}

/**
 * @brief Start following the chip's receive clock. Call after entering receive.
 *
 * @param dev  Module state.
 */
static void rfmodule_2m70cm_rx_start(rfmodule_2m70cm_t *dev){
    dev->rx_clocked = 1;
    dev->rx_missed = 0;
    dev->rx_bad_windows = 0;
    dev->rx_ticks = 0;
    dev->rx_tick_us = dev->rx_window_us = time_us_32();
    gpio_acknowledge_irq(dev->config.pin_gpio2, GPIO_IRQ_EDGE_RISE);
}

/**
 * @brief Wait for the next receive sample, 1.5 sample times at most.
 *
 * Clears rx_clocked if the clock stops or stays too far off, so the
 * caller's timer takes over until receive starts again.
 *
 * @param dev  Module state.
 */
static void rfmodule_2m70cm_rx_wait(rfmodule_2m70cm_t *dev){
    u32 rate = rfmodule_2m70cm_sample_rate_hz(dev);
    u32 limit_us = 1500000u / rate;
    u32 now;
    while(!rfmodule_2m70cm_rx_edge(dev)){
        now = time_us_32();
        if(now - dev->rx_tick_us >= limit_us){
            dev->rx_tick_us = now;
            if(++dev->rx_missed >= RFMODULE_2M70CM_RX_MISSED_MAX) dev->rx_clocked = 0;
            return;
        }
    }
    now = time_us_32();
    dev->rx_missed = 0;
    dev->rx_tick_us = now;
    if((++dev->rx_ticks & (RFMODULE_2M70CM_RX_WINDOW - 1u)) == 0){
        u32 want_us = RFMODULE_2M70CM_RX_WINDOW * 1000000u / rate;
        u32 took_us = now - dev->rx_window_us;
        dev->rx_window_us = now;
        u32 error_us = want_us / (100u / RFMODULE_2M70CM_CLOCK_ERROR_PERCENT);
        if(took_us > want_us - error_us && took_us < want_us + error_us) dev->rx_bad_windows = 0;
        else if(++dev->rx_bad_windows >= RFMODULE_2M70CM_RX_BAD_WINDOWS_MAX) dev->rx_clocked = 0;
    }
}

/* ---- Startup and setup (rf_module.h) ---- */

/**
 * @brief Set up the control pins, and the buses that nothing else has set up.
 *
 * @param dev  Module state, with config filled in.
 */
static void rfmodule_2m70cm_init_pins(rfmodule_2m70cm_t *dev){
    const rf_module_hw *hw = &dev->config;
    gpio_init(hw->pin_gpio0);
    gpio_set_dir(hw->pin_gpio0, GPIO_OUT);
    gpio_init(hw->pin_gpio1);
    gpio_set_dir(hw->pin_gpio1, GPIO_OUT);

    if(!hw->spi_shared){
        spi_init((spi_inst_t *)hw->spi_port, hw->spi_baudrate);
        gpio_set_function(hw->spi_pin_mosi, GPIO_FUNC_SPI);
        gpio_set_function(hw->spi_pin_miso, GPIO_FUNC_SPI);
        gpio_set_function(hw->spi_pin_sck, GPIO_FUNC_SPI);
        gpio_init(hw->spi_pin_cs);
        gpio_set_dir(hw->spi_pin_cs, GPIO_OUT);
        gpio_put(hw->spi_pin_cs, 1);
    }
    if(!hw->i2c_shared){
        i2c_init((i2c_inst_t *)hw->i2c_port, hw->i2c_baudrate);
        gpio_set_function(hw->i2c_pin_sda, GPIO_FUNC_I2C);
        gpio_set_function(hw->i2c_pin_scl, GPIO_FUNC_I2C);
        gpio_pull_up(hw->i2c_pin_sda);
        gpio_pull_up(hw->i2c_pin_scl);
    }
}

/**
 * @brief Set up the pins, turn the amp off and reset the chip.
 *
 * @param self  Module state.
 * @param hw    Pins and buses to use, or null to keep the last ones.
 * @return      RF_OK, or RF_ERR_PARAM. Does not check that the chip answers.
 */
static rf_err rfmodule_2m70cm_init(void *self, const rf_module_hw *hw){
    rfmodule_2m70cm_t *dev = self;
    if(!dev) return RF_ERR_PARAM;
    if(hw) dev->config = *hw;
    dev->tx_dbm = RFMODULE_2M70CM_TX_DBM_DEFAULT;
    dev->bandwidth_hz = 0;
    dev->active_path = RF_PATH_NONE;
    dev->radio_state = RF_STATE_IDLE;
    dev->rx_clocked = 0;
    dev->radio.bus.ctx = dev;
    dev->radio.bus.transfer = rfmodule_2m70cm_spi_transfer;
    dev->radio.bus.set_cs = rfmodule_2m70cm_spi_cs;
    dev->radio.bus.delay_us = rfmodule_2m70cm_bus_delay;
    rfmodule_2m70cm_tx_filter_init();

    rfmodule_2m70cm_init_pins(dev);
    rfmodule_2m70cm_set_amp(dev, 0);
    gpio_put(dev->config.pin_gpio0, 0);
    sleep_ms(RFMODULE_2M70CM_RESET_MS);
    gpio_put(dev->config.pin_gpio0, 1);
    sleep_ms(RFMODULE_2M70CM_RESET_MS);
    cc1200_init_defaults(&dev->radio);
    return RF_OK;
}

static const rf_caps *rfmodule_2m70cm_get_caps(void *self){
    (void)self;
    return &rfmodule_2m70cm_caps;
}

static rf_err rfmodule_2m70cm_configure(void *self, const rf_path_config *cfg){
    rfmodule_2m70cm_t *dev = self;
    if(!dev || !cfg) return RF_ERR_PARAM;
    if((rfmodule_2m70cm_caps.paths & cfg->path) == 0 || !rfmodule_2m70cm_baseband_path(cfg->path)) return RF_ERR_UNSUPPORTED;
    dev->path_cfg = *cfg;
    rfmodule_2m70cm_tx_stop(dev);
    dev->active_path = cfg->path;
    rfmodule_2m70cm_apply_baseband(dev, 0);
    return RF_OK;
}

/* ---- Tuning, power and state (rf_module.h) ---- */

/**
 * @brief Tune the chip, then go back to receiving or transmitting.
 *
 * Stops the transmit interrupt first, because it uses the same SPI bus.
 * While transmitting, also sets the power again for the new frequency.
 *
 * @param self  Module state.
 * @param hz    Center frequency in Hz.
 * @return      RF_OK, or RF_ERR_PARAM if the chip can't tune there, or if it
 *              is transmitting and hz is outside the transmit bands.
 */
static rf_err rfmodule_2m70cm_set_frequency(void *self, u32 hz){
    rfmodule_2m70cm_t *dev = self;
    if(!dev) return RF_ERR_PARAM;
    if(dev->radio_state == RF_STATE_TX && !rfmodule_2m70cm_can_tx(hz)) return RF_ERR_PARAM;
    bool8 tx_audio = rfmodule_2m70cm_tx_dev == dev;
    rfmodule_2m70cm_tx_stop(dev);
    bool8 tuned = cc1200_set_frequency(&dev->radio, hz);
    if(tuned && rfmodule_2m70cm_baseband_path(dev->active_path) && dev->radio_state == RF_STATE_RX){
        rfmodule_2m70cm_reassert_baseband(dev);
        cc1200_enter_rx(&dev->radio);
        rfmodule_2m70cm_rx_start(dev);
    } else if(tuned && rfmodule_2m70cm_baseband_path(dev->active_path) && dev->radio_state == RF_STATE_TX){
        rfmodule_2m70cm_program_power(dev);
        cc1200_enter_tx(&dev->radio);
    }
    if(tx_audio) rfmodule_2m70cm_tx_start(dev);
    return tuned ? RF_OK : RF_ERR_PARAM;
}

static rf_err rfmodule_2m70cm_set_tx_power(void *self, f32 dbm){
    rfmodule_2m70cm_t *dev = self;
    if(!dev) return RF_ERR_PARAM;
    dev->tx_dbm = dbm;
    if(dev->radio_state == RF_STATE_TX){
        bool8 tx_audio = rfmodule_2m70cm_tx_dev == dev;
        if(tx_audio) rfmodule_2m70cm_tx_irq_enable(dev, 0);
        rfmodule_2m70cm_program_power(dev);
        if(tx_audio && dev->tx.clocked) rfmodule_2m70cm_tx_irq_enable(dev, 1);
    }
    return RF_OK;
}

/**
 * @brief Stop receiving or transmitting, with the amp off.
 */
static void rfmodule_2m70cm_enter_idle(rfmodule_2m70cm_t *dev){
    cc1200_write_cmd(&dev->radio, CC1200_CMD_SIDLE);
    rfmodule_2m70cm_set_amp(dev, 0);
    dev->radio_state = RF_STATE_IDLE;
}

/**
 * @brief Program the path and frequency again, then receive with the amp off.
 */
static void rfmodule_2m70cm_enter_rx(rfmodule_2m70cm_t *dev){
    cc1200_t *radio = &dev->radio;
    rfmodule_2m70cm_apply_baseband(dev, 0);
    if(radio->current_frequency) cc1200_set_frequency(radio, radio->current_frequency);
    rfmodule_2m70cm_reassert_baseband(dev);
    rfmodule_2m70cm_set_amp(dev, 0);
    cc1200_enter_rx(radio);
    dev->radio_state = RF_STATE_RX;
    rfmodule_2m70cm_rx_start(dev);
}

/**
 * @brief Turn the amp on, program the power, path and frequency, then transmit.
 *
 * @param dev  Module state, tuned to a frequency in the transmit bands.
 */
static void rfmodule_2m70cm_enter_tx(rfmodule_2m70cm_t *dev){
    cc1200_t *radio = &dev->radio;
    cc1200_write_cmd(radio, CC1200_CMD_SIDLE);
    rfmodule_2m70cm_set_amp(dev, 1);
    rfmodule_2m70cm_program_power(dev);
    rfmodule_2m70cm_apply_baseband(dev, 1);
    if(radio->current_frequency) cc1200_set_frequency(radio, radio->current_frequency);
    cc1200_write_register(radio, CC1200_REG_CFM_TX_DATA_IN, 0);
    cc1200_enter_tx(radio);
    dev->radio_state = RF_STATE_TX;
    if(dev->active_path == RF_PATH_FM_BASEBAND) rfmodule_2m70cm_tx_start(dev);
}

/**
 * @brief Switch between idle, receive and transmit.
 *
 * Prints one line at the end of each transmission: the chip's drive, whether a
 * limit changed the power, the clock used, the gaps in the audio and three
 * chip registers, read while it should still be transmitting:
 * state  MARCSTATE. 13 = transmitting.
 * lock   1 = the frequency is locked.
 * pa     PA_CFG1, the power setting. 5F = -2 dBm. 7F = the chip has reset.
 *
 * @param self   Module state.
 * @param state  State to go to.
 * @return       RF_OK, or RF_ERR_PARAM if no path is configured, or if the
 *               frequency is outside the transmit bands. It then keeps receiving.
 */
static rf_err rfmodule_2m70cm_set_state(void *self, rf_state state){
    rfmodule_2m70cm_t *dev = self;
    if(!dev) return RF_ERR_PARAM;
    bool8 clocked = dev->tx.clocked;
    rfmodule_2m70cm_tx_stop(dev);
    if(dev->radio_state == RF_STATE_TX){
        /* The transmit interrupt is off by now, so these reads can't disturb the audio. */
        u8 marc = cc1200_read_register(&dev->radio, CC1200_REG_MARCSTATE) & 0x1F;
        u8 lock = cc1200_read_register(&dev->radio, CC1200_REG_FSCAL_CTRL) & 0x01;
        u8 pa = cc1200_read_register(&dev->radio, CC1200_REG_PA_CFG1);
        printf("RF TX drive=%.1f dBm%s clock=%s gaps=%lu state=%02X lock=%u pa=%02X\n", (double)dev->tx_drive_dbm,
            dev->tx_limited ? " (LIMITED)" : "", clocked ? "radio" : "timer",
            dev->active_path == RF_PATH_FM_BASEBAND ? (unsigned long)dev->tx.gaps : 0ul, marc, lock, pa);
    }
    if(state == RF_STATE_IDLE){
        rfmodule_2m70cm_enter_idle(dev);
        return RF_OK;
    }
    if(!rfmodule_2m70cm_baseband_path(dev->active_path)) return RF_ERR_PARAM;
    if(state == RF_STATE_TX){
        if(!rfmodule_2m70cm_can_tx(dev->radio.current_frequency)) return RF_ERR_PARAM;
        rfmodule_2m70cm_enter_tx(dev);
    } else {
        rfmodule_2m70cm_enter_rx(dev);
    }
    return RF_OK;
}

/**
 * @brief Set the bandwidth, for receive and transmit.
 *
 * While receiving, this reaches the chip through rfmodule_2m70cm_set_state, which
 * calls rfmodule_2m70cm_apply_baseband to write the filter and deviation registers.
 * Receive restarts briefly. In any other state the value is only stored.
 * While transmitting, it is written when PTT is released.
 *
 * @param self  Module state.
 * @param hz    Bandwidth in Hz, or 0 for the mode's own.
 * @return      RF_OK, or RF_ERR_PARAM.
 */
static rf_err rfmodule_2m70cm_set_bandwidth(void *self, u32 hz){
    rfmodule_2m70cm_t *dev = self;
    if(!dev) return RF_ERR_PARAM;
    dev->bandwidth_hz = hz;
    if(dev->radio_state == RF_STATE_RX) return rfmodule_2m70cm_set_state(dev, RF_STATE_RX);
    return RF_OK;
}

static u32 rfmodule_2m70cm_rx_bandwidth_hz(void *self){
    rfmodule_2m70cm_t *dev = self;
    if(!dev) return 0;
    return dev->radio.current_rx_chan_bw_hz;
}

/* ---- Signal level and samples (rf_module.h) ---- */

static rf_err rfmodule_2m70cm_read_rssi(void *self, rf_rssi *out){
    rfmodule_2m70cm_t *dev = self;
    f32 dbm = 0.0f;
    u8 rssi0 = 0;
    i8 ok;
    if(!dev || !out) return RF_ERR_PARAM;
    if(rfmodule_2m70cm_tx_dev == dev) return RF_ERR_UNSUPPORTED; /* the transmit interrupt has the SPI bus */
    ok = cc1200_read_rssi_dbm(&dev->radio, &dbm, &rssi0);
    out->carrier_sense = (bool8)((rssi0 >> 2) & 0x01u);
    out->valid = (ok == 0);
    if(ok == 0) out->dbm = dbm;
    return RF_OK;
}

/**
 * @brief True if rfmodule_2m70cm_read_samples is following the chip's receive clock.
 *
 * @param self  Module state.
 * @return      1 in receive with a good clock, 0 otherwise.
 */
static bool8 rfmodule_2m70cm_sample_clock(void *self){
    rfmodule_2m70cm_t *dev = self;
    return dev && dev->radio_state == RF_STATE_RX && dev->rx_clocked;
}

static u32 rfmodule_2m70cm_read_samples(void *self, i16 *out, u32 max_count){
    rfmodule_2m70cm_t *dev = self;
    i8 cfm;
    i32 sample;
    if(!dev || !out || max_count == 0) return 0;
    if(!rfmodule_2m70cm_baseband_path(dev->active_path) || rfmodule_2m70cm_tx_dev == dev) return 0;
    if(rfmodule_2m70cm_sample_clock(dev)) rfmodule_2m70cm_rx_wait(dev);
    cfm = (i8)cc1200_read_register(&dev->radio, CC1200_REG_CFM_RX_DATA_OUT);
    sample = (i32)cfm * (i32)RF_FM_COUNT_STEP;
    if(sample > 32767) sample = 32767;
    if(sample < -32768) sample = -32768;
    out[0] = (i16)sample;
    return 1;
}

static u32 rfmodule_2m70cm_write_samples(void *self, const i16 *in, u32 count){
    rfmodule_2m70cm_t *dev = self;
    if(!dev || !in || count == 0) return 0;
    if(!rfmodule_2m70cm_baseband_path(dev->active_path)) return 0;
    if(rfmodule_2m70cm_tx_dev == dev) rfmodule_2m70cm_tx_push(dev, in[0]);
    else cc1200_write_register(&dev->radio, CC1200_REG_CFM_TX_DATA_IN, 0);
    return 1;
}

/* ---- The functions rf.h calls ---- */

static const rf_module_ops rfmodule_2m70cm_ops = {
    .init = rfmodule_2m70cm_init,
    .get_caps = rfmodule_2m70cm_get_caps,
    .configure = rfmodule_2m70cm_configure,
    .set_frequency = rfmodule_2m70cm_set_frequency,
    .set_tx_power = rfmodule_2m70cm_set_tx_power,
    .set_state = rfmodule_2m70cm_set_state,
    .read_rssi = rfmodule_2m70cm_read_rssi,
    .read_samples = rfmodule_2m70cm_read_samples,
    .write_samples = rfmodule_2m70cm_write_samples,
    .sample_clock = rfmodule_2m70cm_sample_clock,
    .rx_bandwidth_hz = rfmodule_2m70cm_rx_bandwidth_hz,
    .set_bandwidth = rfmodule_2m70cm_set_bandwidth,
    .bandwidth_hz = rfmodule_2m70cm_bandwidth_hz,
};

void rfmodule_2m70cm_bind(rf_module *module, rfmodule_2m70cm_t *dev){
    module->ops = &rfmodule_2m70cm_ops;
    module->self = dev;
}

#endif /* RFMODULE_2M70CM_IMPLEMENTATION */
#endif /* RFMODULE_2M70CM_H */
