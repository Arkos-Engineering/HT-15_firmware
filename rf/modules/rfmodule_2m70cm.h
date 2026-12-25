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

#define RFMODULE_TX_TAPS 24u  /* filter length, in audio samples */
#define RFMODULE_TX_RING 64u  /* CFM codes waiting for the chip. A power of two. */

/* Transmit audio on its way to the chip. The interrupt owns r, ticks, gaps and window_us. */
typedef struct {
    f32 history[RFMODULE_TX_TAPS];
    f32 position; /* where the next code falls between two audio samples, 0 to 1 */
    volatile i8 ring[RFMODULE_TX_RING];
    volatile u32 w;
    volatile u32 r;
    volatile u32 ticks;
    volatile u32 gaps; /* the chip asked for a code and none was ready */
    volatile bool8 clocked;
    u32 window_us;
    u32 waiting;
} rfmodule_tx_audio;

typedef struct {
    rf_module_hw config; /* gpio0 = CC1200 reset, gpio1 = PA enable, active low */
    cc1200_t radio;
    rf_path_config path_cfg;
    rf_path active_path;
    rf_state radio_state;
    f32 tx_dbm;
    u32 bandwidth_hz; /* 0 = use the one the mode asked for */
    bool8 announced;
    rfmodule_tx_audio tx;
    bool8 rx_clocked;
    u8 rx_missed;
    u8 rx_bad_windows;
    u32 rx_ticks;
    u32 rx_tick_us;
    u32 rx_window_us;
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
#include "hardware/irq.h"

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

#define RFMODULE_TX_OVERSAMPLE 4u /* CFM codes sent per audio sample */
#define RFMODULE_BANDWIDTH_DEFAULT_HZ 25000u
#define RFMODULE_BANDWIDTH_MAX_HZ 1666667u /* widest receive filter. The narrowest is 9470 Hz. */
#define RFMODULE_DEVIATION_MIN_HZ 20u      /* one step. 0 would send no modulation. */

static u32 rfmodule_bandwidth_hz(void *self){
    rfmodule_2m70cm_t *dev = self;
    u32 hz;
    if(!dev) return 0;
    hz = dev->bandwidth_hz ? dev->bandwidth_hz : dev->path_cfg.bandwidth_hz;
    if(!hz) hz = RFMODULE_BANDWIDTH_DEFAULT_HZ;
    return hz > RFMODULE_BANDWIDTH_MAX_HZ ? RFMODULE_BANDWIDTH_MAX_HZ : hz;
}

static u32 rfmodule_deviation_hz(rfmodule_2m70cm_t *dev){
    if(dev->path_cfg.fm_audio_hz){
        /* An FM signal is 2 x (peak deviation + highest audio frequency) wide. */
        u32 half = rfmodule_bandwidth_hz(dev) / 2u;
        u32 min_half = dev->path_cfg.fm_audio_hz + RFMODULE_DEVIATION_MIN_HZ;
        return half < min_half ? RFMODULE_DEVIATION_MIN_HZ : half - dev->path_cfg.fm_audio_hz;
    }
    return dev->path_cfg.deviation_hz ? dev->path_cfg.deviation_hz : 5u * KHZ;
}

/* Transparent CFM voice path. Same register block the radio was using for NBFM. */
static void rfmodule_apply_baseband(rfmodule_2m70cm_t *dev, bool8 tx){
    bool8 tx_audio = tx && dev->active_path == RF_PATH_FM_BASEBAND;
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
    /* GPIO2 ticks when the chip takes a transmit sample (30) or has a new receive sample (29). */
    cc1200_write_register(radio, CC1200_REG_IOCFG2, tx_audio ? 30 : 29);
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
        /* The chip gives one receive sample per symbol, but takes 16 transmit samples per symbol. */
        if(tx_audio) rate = rate * (float)RFMODULE_TX_OVERSAMPLE / 16.0f;
        cc1200_set_symbol_rate_sps(radio, rate);
    }
    cc1200_set_upsampler(radio, 64);
    /* set_bw halves this when fm_channel_bw is set, so pass twice the peak deviation. */
    cc1200_set_bw(radio, rfmodule_deviation_hz(dev) * 2u);
    /* set_bw also picks a receive filter from the deviation. This is the one that counts. */
    cc1200_set_rx_chan_bw(radio, rfmodule_bandwidth_hz(dev));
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

static u32 rfmodule_sample_rate_hz(const rfmodule_2m70cm_t *dev){
    return dev->path_cfg.sample_rate_hz ? dev->path_cfg.sample_rate_hz : AUDIO_SAMPLE_RATE;
}

/* ---- transmit audio ----
 * Filters the audio and raises it to 4 samples per audio sample. An interrupt hands one to the chip on each tick of its clock.
 * The mic and the chip run from different crystals, so the rate is trimmed slightly to keep the ring at its target level. */
#define RFMODULE_TX_PHASES 64u
#define RFMODULE_TX_CUTOFF 0.4625f /* of the audio sample rate: 3.7 kHz at 8 kHz. Flat to 3 kHz, -2 dB at 3.5 kHz, -58 dB from 4.5 kHz. */
#define RFMODULE_TX_RING_TARGET 12u

static f32 rfmodule_tx_taps[RFMODULE_TX_PHASES][RFMODULE_TX_TAPS];
static rfmodule_2m70cm_t *rfmodule_tx_dev;

static f32 rfmodule_bessel_i0(f32 x){
    f32 sum = 1.0f, term = 1.0f;
    for(u32 k = 1; k < 20; k++){
        term *= (x / (2.0f * (f32)k)) * (x / (2.0f * (f32)k));
        sum += term;
    }
    return sum;
}

/* Kaiser-windowed sinc, one row per position between two audio samples. */
static void rfmodule_tx_filter_init(void){
    const f32 beta = 5.0f;
    ifor(p, RFMODULE_TX_PHASES){
        f32 sum = 0.0f;
        ifor(n, RFMODULE_TX_TAPS){
            f32 t = (f32)n + ((f32)p + 0.5f) / (f32)RFMODULE_TX_PHASES - (f32)RFMODULE_TX_TAPS / 2.0f;
            f32 x = 2.0f * RFMODULE_TX_CUTOFF * t * (f32)M_PI;
            f32 u = 2.0f * t / (f32)RFMODULE_TX_TAPS;
            f32 tap = (sinf(x) / x) * rfmodule_bessel_i0(beta * sqrtf(1.0f - u * u));
            rfmodule_tx_taps[p][n] = tap;
            sum += tap;
        }
        ifor(n, RFMODULE_TX_TAPS) rfmodule_tx_taps[p][n] /= sum;
    }
}

/* One CFM code at a position between two audio samples. history[0] is the newest. */
static i8 rfmodule_tx_code(const rfmodule_tx_audio *tx, f32 position){
    u32 phase = (u32)(position * (f32)RFMODULE_TX_PHASES);
    const f32 *taps = rfmodule_tx_taps[phase < RFMODULE_TX_PHASES ? phase : RFMODULE_TX_PHASES - 1u];
    f32 sum = 0.0f;
    ifor(n, RFMODULE_TX_TAPS) sum += taps[n] * tx->history[n];
    i32 cfm = (i32)lroundf(sum / (f32)RF_FM_COUNT_STEP);
    if(cfm > 64) cfm = 64;
    if(cfm < -64) cfm = -64;
    return (i8)cfm;
}

static void rfmodule_tx_irq_enable(rfmodule_2m70cm_t *dev, bool8 on){
    gpio_set_irq_enabled(dev->config.pin_gpio2, GPIO_IRQ_EDGE_RISE, on);
}

/* Runs on the radio core, once per tick of the chip's transmit clock. */
static void __not_in_flash_func(rfmodule_tx_irq)(void){
    rfmodule_2m70cm_t *dev = rfmodule_tx_dev;
    if(!dev || !(gpio_get_irq_event_mask(dev->config.pin_gpio2) & GPIO_IRQ_EDGE_RISE)) return;
    gpio_acknowledge_irq(dev->config.pin_gpio2, GPIO_IRQ_EDGE_RISE);
    rfmodule_tx_audio *tx = &dev->tx;
    if(!tx->clocked) return;
    if(tx->r != tx->w){
        i8 code = tx->ring[tx->r % RFMODULE_TX_RING];
        tx->r++;
        cc1200_write_register(&dev->radio, CC1200_REG_CFM_TX_DATA_IN, (u8)code);
    } else {
        tx->gaps++;
    }
    if((tx->ticks & 63u) == 0){
        /* Off by more than 5%: not the clock we asked for. One that is much too fast would also leave the core no time
         * for anything else. */
        u32 now = time_us_32();
        u32 took_us = now - tx->window_us;
        u32 want_us = 64u * 1000000u / (rfmodule_sample_rate_hz(dev) * RFMODULE_TX_OVERSAMPLE);
        if(tx->ticks && (took_us < want_us - want_us / 20u || took_us > want_us + want_us / 20u)){
            tx->clocked = 0;
            rfmodule_tx_irq_enable(dev, 0);
        }
        tx->window_us = now;
    }
    tx->ticks++;
}

/* Stops the interrupt, so nothing else uses the SPI bus. */
static void rfmodule_tx_stop(rfmodule_2m70cm_t *dev){
    if(rfmodule_tx_dev != dev) return;
    rfmodule_tx_irq_enable(dev, 0);
    rfmodule_tx_dev = 0;
    printf("RF TX clock=%s gaps=%lu\n", dev->tx.clocked ? "radio" : "timer", (unsigned long)dev->tx.gaps);
    dev->tx.clocked = 0;
}

static void rfmodule_tx_start(rfmodule_2m70cm_t *dev){
    static bool8 handler_added;
    rfmodule_tx_audio *tx = &dev->tx;
    ifor(n, RFMODULE_TX_TAPS) tx->history[n] = 0.0f;
    ifor(n, RFMODULE_TX_RING) tx->ring[n] = 0;
    tx->position = 0.0f;
    tx->r = 0;
    tx->w = RFMODULE_TX_RING_TARGET;
    tx->ticks = 0;
    tx->gaps = 0;
    tx->waiting = 0;
    tx->window_us = time_us_32();
    tx->clocked = 1;
    rfmodule_tx_dev = dev;
    if(!handler_added){
        gpio_add_raw_irq_handler(dev->config.pin_gpio2, rfmodule_tx_irq);
        irq_set_enabled(IO_IRQ_BANK0, 1);
        handler_added = 1;
    }
    gpio_acknowledge_irq(dev->config.pin_gpio2, GPIO_IRQ_EDGE_RISE);
    rfmodule_tx_irq_enable(dev, 1);
}

/* Takes one audio sample. Never waits for the chip. */
static void rfmodule_tx_push(rfmodule_2m70cm_t *dev, i16 sample){
    rfmodule_tx_audio *tx = &dev->tx;
    for(u32 n = RFMODULE_TX_TAPS - 1u; n > 0; n--) tx->history[n] = tx->history[n - 1u];
    tx->history[0] = (f32)sample;

    if(tx->clocked && tx->ticks){
        u32 level = tx->w - tx->r;
        bool8 full = level + RFMODULE_TX_OVERSAMPLE + 1u > RFMODULE_TX_RING;
        tx->waiting = full ? tx->waiting + 1u : 0;
        if(!full){
            f32 trim = 1.0f + 0.0002f * ((f32)level - (f32)RFMODULE_TX_RING_TARGET);
            while(tx->position < 1.0f){
                tx->ring[tx->w % RFMODULE_TX_RING] = rfmodule_tx_code(tx, tx->position);
                tx->w++;
                tx->position += trim / (f32)RFMODULE_TX_OVERSAMPLE;
            }
            tx->position -= 1.0f;
        }
    } else if(tx->clocked){
        tx->waiting++; /* the clock has not started yet */
    }
    /* Stopped or never started, for 5 ms. */
    if(tx->clocked && tx->waiting >= rfmodule_sample_rate_hz(dev) / 200u){
        rfmodule_tx_irq_enable(dev, 0);
        tx->clocked = 0;
    }
    /* No usable clock: one code per audio sample, straight to the chip. */
    if(!tx->clocked) cc1200_write_register(&dev->radio, CC1200_REG_CFM_TX_DATA_IN, (u8)rfmodule_tx_code(tx, 0.0f));
}

/* ---- receive clock ---- */
static bool8 rfmodule_rx_edge(rfmodule_2m70cm_t *dev){
    u32 pin = dev->config.pin_gpio2;
    /* The raw latch. It holds an edge that came while the loop was busy. */
    if(!((io_bank0_hw->intr[pin / 8u] >> (4u * (pin % 8u))) & GPIO_IRQ_EDGE_RISE)) return 0;
    gpio_acknowledge_irq(pin, GPIO_IRQ_EDGE_RISE);
    return 1;
}

static void rfmodule_rx_start(rfmodule_2m70cm_t *dev){
    dev->rx_clocked = 1;
    dev->rx_missed = 0;
    dev->rx_bad_windows = 0;
    dev->rx_ticks = 0;
    dev->rx_tick_us = dev->rx_window_us = time_us_32();
    gpio_acknowledge_irq(dev->config.pin_gpio2, GPIO_IRQ_EDGE_RISE);
}

/* Waits for the next receive sample, for one and a half sample times at most.
 * Goes back to the caller's timer when the clock stops or runs at the wrong rate. */
static void rfmodule_rx_wait(rfmodule_2m70cm_t *dev){
    u32 rate = rfmodule_sample_rate_hz(dev);
    u32 limit_us = 1500000u / rate;
    u32 now;
    while(!rfmodule_rx_edge(dev)){
        now = time_us_32();
        if(now - dev->rx_tick_us >= limit_us){
            dev->rx_tick_us = now;
            if(++dev->rx_missed >= 16u) dev->rx_clocked = 0;
            return;
        }
    }
    now = time_us_32();
    dev->rx_missed = 0;
    dev->rx_tick_us = now;
    if((++dev->rx_ticks & 255u) == 0){
        u32 want_us = 256u * 1000000u / rate;
        u32 took_us = now - dev->rx_window_us;
        dev->rx_window_us = now;
        if(took_us > want_us - want_us / 20u && took_us < want_us + want_us / 20u) dev->rx_bad_windows = 0;
        else if(++dev->rx_bad_windows >= 3u) dev->rx_clocked = 0;
    }
}

static bool8 rfmodule_sample_clock(void *self){
    rfmodule_2m70cm_t *dev = self;
    return dev && dev->radio_state == RF_STATE_RX && dev->rx_clocked;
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
    dev->rx_clocked = 0;
    rfmodule_tx_filter_init();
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
    rfmodule_tx_stop(dev);
    dev->active_path = cfg->path;
    rfmodule_apply_baseband(dev, 0);
    return RF_OK;
}

static rf_err rfmodule_set_frequency(void *self, u32 hz){
    rfmodule_2m70cm_t *dev = self;
    if(!dev) return RF_ERR_PARAM;
    if(dev->radio_state == RF_STATE_TX && !rfmodule_can_tx(hz)) return RF_ERR_PARAM;
    bool8 tx_audio = rfmodule_tx_dev == dev;
    rfmodule_tx_stop(dev);
    bool8 tuned = cc1200_set_frequency(&dev->radio, hz);
    if(tuned && rfmodule_baseband_path(dev->active_path) && dev->radio_state == RF_STATE_RX){
        rfmodule_reassert_baseband(dev);
        cc1200_enter_rx(&dev->radio);
        rfmodule_rx_start(dev);
    } else if(tuned && rfmodule_baseband_path(dev->active_path) && dev->radio_state == RF_STATE_TX){
        cc1200_enter_tx(&dev->radio);
    }
    if(tx_audio) rfmodule_tx_start(dev);
    return tuned ? RF_OK : RF_ERR_PARAM;
}

static rf_err rfmodule_set_tx_power(void *self, f32 dbm){
    rfmodule_2m70cm_t *dev = self;
    if(!dev) return RF_ERR_PARAM;
    dev->tx_dbm = dbm;
    if(dev->radio_state == RF_STATE_TX){
        bool8 tx_audio = rfmodule_tx_dev == dev;
        if(tx_audio) rfmodule_tx_irq_enable(dev, 0);
        rfmodule_program_power(dev);
        if(tx_audio && dev->tx.clocked) rfmodule_tx_irq_enable(dev, 1);
    }
    return RF_OK;
}

static rf_err rfmodule_set_state(void *self, rf_state state){
    rfmodule_2m70cm_t *dev = self;
    if(!dev) return RF_ERR_PARAM;
    rfmodule_tx_stop(dev);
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
        rfmodule_apply_baseband(dev, 1);
        if(dev->radio.current_frequency){
            cc1200_set_frequency(&dev->radio, dev->radio.current_frequency);
        }
        cc1200_write_register(&dev->radio, CC1200_REG_CFM_TX_DATA_IN, 0);
        cc1200_enter_tx(&dev->radio);
        dev->radio_state = RF_STATE_TX;
        if(dev->active_path == RF_PATH_FM_BASEBAND) rfmodule_tx_start(dev);
        return RF_OK;
    }

    rfmodule_apply_baseband(dev, 0);
    if(dev->radio.current_frequency){
        cc1200_set_frequency(&dev->radio, dev->radio.current_frequency);
    }
    rfmodule_reassert_baseband(dev);
    rfmodule_set_amp(dev, 0);
    cc1200_enter_rx(&dev->radio);
    dev->radio_state = RF_STATE_RX;
    rfmodule_rx_start(dev);
    rfmodule_announce(dev);
    return RF_OK;
}

static rf_err rfmodule_read_rssi(void *self, rf_rssi *out){
    rfmodule_2m70cm_t *dev = self;
    f32 dbm = 0.0f;
    u8 rssi0 = 0;
    i8 ok;
    if(!dev || !out) return RF_ERR_PARAM;
    if(rfmodule_tx_dev == dev) return RF_ERR_UNSUPPORTED; /* the transmit interrupt has the SPI bus */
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
    if(!rfmodule_baseband_path(dev->active_path) || rfmodule_tx_dev == dev) return 0;
    if(rfmodule_sample_clock(dev)) rfmodule_rx_wait(dev);
    cfm = (i8)cc1200_read_register(&dev->radio, CC1200_REG_CFM_RX_DATA_OUT);
    sample = (i32)cfm * (i32)RF_FM_COUNT_STEP;
    if(sample > 32767) sample = 32767;
    if(sample < -32768) sample = -32768;
    out[0] = (i16)sample;
    return 1;
}

static u32 rfmodule_write_samples(void *self, const i16 *in, u32 count){
    rfmodule_2m70cm_t *dev = self;
    if(!dev || !in || count == 0) return 0;
    if(!rfmodule_baseband_path(dev->active_path)) return 0;
    if(rfmodule_tx_dev == dev) rfmodule_tx_push(dev, in[0]);
    else cc1200_write_register(&dev->radio, CC1200_REG_CFM_TX_DATA_IN, 0);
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
    .sample_clock = rfmodule_sample_clock,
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
