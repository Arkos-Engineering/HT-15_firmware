/* main firmware library file*/

#if !defined(HT15_H)
#define HT15_H

#define USE_DEBUG_UI 1

#include "definitions.h"

#if defined(__cplusplus)
extern "C" {
#endif

#if !defined(HT15_EXPORT)
#define HT15_EXPORT
#endif

HT15_EXPORT bool8 ht15_initalize(void);
HT15_EXPORT bool8 ht15_run(void);

#if defined(__cplusplus)
}
#endif

/* NO_CHECKIN */ #define HT15_IMPLEMENTATION

#if defined(HT15_IMPLEMENTATION) | defined(MOCK_RADIO)

#if !defined(MOCK_RADIO)
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <pico.h>
#include <pico/stdlib.h>
#include "pico/multicore.h"
#include "pico/rand.h"
#include <stdatomic.h>
#include "hardware/adc.h"
#include "hardware/spi.h"
#include "hardware/i2c.h"
#include "hardware/dma.h"
#include "hardware/pio.h"
#include "hardware/clocks.h"
#include <pico/bootrom.h>

#define HT15_UTIL_IMPLEMENTATION

#include "util.h"

#define PICO_SSD1681_IMPLEMENTATION

#include"pico_ssd1681.h"

#define PICO_TLV320AIC3100_IMPLEMENTATION

#include "pico_tlv320aic3100.h"

#define HT15_RF_IMPLEMENTATION
#include "rf/rf.h"
#undef HT15_RF_IMPLEMENTATION /* the modes include rf.h again */

#define HT15_MODE_REGISTRY_IMPLEMENTATION
#include "modes/registry.h"

#define PICO_MX25L25645_IMPLEMENTATION

#include "pico_mx25l25645.h"
#include "quadrature_encoder.pio.h"

/* Core 1 owns the radio. Core 0 posts PTT and mode changes here. */
#define RF_CMD_Q_SIZE 8u
typedef enum {
    RF_CMD_PTT = 1,
    RF_CMD_NEXT_MODE,
} rf_cmd_kind;
typedef struct {
    u8 kind;
    bool8 ptt;
} rf_cmd;

static volatile bool8 rf_keyed;
static volatile i16 rf_rssi_dbm = -128;
static volatile u8 rf_cs;
static rf_cmd rf_cmd_q[RF_CMD_Q_SIZE];
static _Atomic u32 rf_cmd_w;
static _Atomic u32 rf_cmd_r;
#define HT_RF_MODE_MEM 64
static u8 ht_rf_mode_mem[HT_RF_MODE_MEM];
static const ht_mode *ht_rf_mode;
static volatile u8 ht_rf_mode_index; /* written by core 1, shown on screen by core 0 */
static bool8 ht_rf_next_mode_pending;
static bool8 ht_rf_squelch_open;

mx25_state_t extflash_state = {
    .config = {
        .spi_port     = spi1,
        .spi_pin_mosi = pin_spi1_sdi,  /* same as display */
        .spi_pin_miso = pin_spi1_sdo,
        .spi_pin_sck  = pin_spi1_clk,
        .spi_pin_cs   = pin_flash_cs,
        .spi_baudrate = SPI1_BAUD,
        .spi_shared   = true,          /* SPI1 already used by display/SD */
    },
};

const u8 button_sense_pin[] = {pin_buttonmatrix_0, pin_buttonmatrix_1, pin_buttonmatrix_2, pin_buttonmatrix_3, pin_buttonmatrix_4, pin_buttonmatrix_5};

const u8 button_power_pin[] = {pin_buttonmatrix_a, pin_buttonmatrix_b, pin_buttonmatrix_c, pin_buttonmatrix_d};

bool8 led_status_value = 1;

key_state key_states[key_max_enum] = {key_state_released};

u32 last_key_changed_timestamp[key_max_enum] = {0};

u32 millis_until_repeating = 420;

#define BUTTONS_SIZE array_size(button_power_pin) * array_size(button_sense_pin)

#define BUTTON_DEBOUNCE_BUFFER_SIZE 1<<2
bool8 button_debounce_buffer[BUTTONS_SIZE * BUTTON_DEBOUNCE_BUFFER_SIZE] = {0};
u32 button_debounce_buffer_index = 0;

key_tag key_map[BUTTONS_SIZE] = {
    key_left, key_up,   key_right, key_side2,
    key_back, key_down, key_enter, key_side1,
    key_1,    key_2,    key_3,     key_ptt,
    key_4,    key_5,    key_6,     key_lock,
    key_7,    key_8,    key_9,     key_unknown,
    key_star, key_0,    key_hash,  key_unknown,
};

u32 encoder_last_value = 0;

u8 encoder_debounce_state = 0;

u8 last_volume = 0;

u8 current_volume = 0;

u32 selected_channel_khz = 439000;

#include "audio.h"

static void i2c1_scan_bus(){
    printf("Scanning I2C1 bus...\n");
    for (i8 address = 1; address < 127; address++) {
        u8 txdata[] = {0x00};
        i16 ret = i2c_write_blocking(i2c1, address, txdata, 1, false);
        if (ret >= 0) {
            printf("Found device at address 0x%02X\n", address);
        }
    }
    printf("I2C1 scan complete.\n");
}

static f32 get_battery_voltage(){
    adc_select_input(pin_v_bat-40); /* V_BAT is ADC7, ADC input is 0 indexed */
    return (f32)adc_read()*.003791; /* conversion factor for voltage divider and ADC step size (127/27)*(3.3/4095) */
}

static u8 get_volume_pot(){
    adc_select_input(pin_pot_volume-40); /* POT_VOLUME is ADC5, ADC input is 0 indexed */
    return 99-((u8)((f32)adc_read()*0.02442));
    return 0;
}

static void print_button_debounce_buffer(){
    ifor(i, 1<<2){
        printf("button buffer %"PRIu32":\n", i);
        ifor(b, BUTTONS_SIZE){
            printf("button %"PRIu32" state %"PRIi8"\n", b, button_debounce_buffer[(i * BUTTONS_SIZE) + b]);
        }
        printf("\n");
    }
}

static void print_key_states(){
    static c_str key_names[key_max_enum] = {
        #define X(name) #name,
        KEYS
        #undef X
    };
    static c_str key_state_names[key_max_enum] = {
        #define X(name) #name,
        KEY_STATES
        #undef X
    };
    ifor(k, key_max_enum){
        printf("key %s : %s \n", key_names[k], key_state_names[key_states[k]]);
    }
}

static void spi1_force_select(spi1_device device){
    while(spi_is_busy(spi1)){asm volatile("nop");} //wait for any ongoing SPI transactions to finish
    gpio_put(pin_display_cs, !(device == spi1_device_display));
    gpio_put(pin_flash_cs,   !(device == spi1_device_flash));
    gpio_put(pin_sd_cs,      !(device == spi1_device_sd));
}

/* Core 1 is the radio engine: it is the only code that touches the module.
 * Core 0 posts PTT and mode changes. Frequency stays here because the encoder is sampled here. */

static bool8 rf_cmd_post(rf_cmd cmd){
    u32 w = atomic_load_explicit(&rf_cmd_w, memory_order_relaxed);
    u32 r = atomic_load_explicit(&rf_cmd_r, memory_order_acquire);
    u32 next = (w + 1u) & (RF_CMD_Q_SIZE - 1u);
    if(next == r) return 0;
    rf_cmd_q[w] = cmd;
    atomic_store_explicit(&rf_cmd_w, next, memory_order_release);
    return 1;
}

static bool8 rf_cmd_take(rf_cmd *out){
    u32 r = atomic_load_explicit(&rf_cmd_r, memory_order_relaxed);
    u32 w = atomic_load_explicit(&rf_cmd_w, memory_order_acquire);
    if(r == w) return 0;
    *out = rf_cmd_q[r];
    atomic_store_explicit(&rf_cmd_r, (r + 1u) & (RF_CMD_Q_SIZE - 1u), memory_order_release);
    return 1;
}

static bool8 ht_rf_use_mode(u8 index){
    const ht_mode *mode;
    rf_path_config cfg = {0};
    if(index >= ht_mode_count) return 0;
    mode = ht_modes[index];
    if(!mode || mode->abi_version != HT_MODE_ABI_VERSION) return 0;
    if(mode->state_size > HT_RF_MODE_MEM){
        printf("RF mode %s state %lu exceeds %u\n", mode->name, (unsigned long)mode->state_size, HT_RF_MODE_MEM);
        return 0;
    }
    memset(ht_rf_mode_mem, 0, mode->state_size);
    if(!mode->init(ht_rf_mode_mem, 0, &cfg)) return 0;
    rf_err err = rf_configure(&cfg);
    if(err != RF_OK){
        printf("RF mode %s unsupported (%d)\n", mode->name, (int)err);
        return 0;
    }
    rf_set_frequency(selected_channel_khz * KHZ);
    rf_set_tx_power(25.0f);
    rf_set_state(RF_STATE_RX);
    ht_rf_mode = mode;
    ht_rf_mode_index = index;
    ht_rf_squelch_open = 0;
    rf_keyed = 0;
    printf("RF mode %s\n", mode->name);
    return 1;
}

/**
 * @brief Start or stop transmitting. Radio core only.
 *
 * Stays in receive if the frequency is outside the transmit bands. Does
 * nothing if the radio is already in that state.
 *
 * @param keyed  1 to transmit, 0 to receive.
 */
static void ht_rf_apply_ptt(bool8 keyed){
    if((bool8)rf_keyed == keyed) return;
    if(keyed){
        rf_set_tx_power(25.0f);
        if(rf_set_state(RF_STATE_TX) != RF_OK){
            printf("RF can't transmit on %lu kHz\n", (unsigned long)selected_channel_khz);
            return;
        }
    } else {
        rf_set_state(RF_STATE_RX);
    }
    rf_keyed = keyed;
    if(ht_rf_mode && ht_rf_mode->set_ptt) ht_rf_mode->set_ptt(ht_rf_mode_mem, keyed);
}

/**
 * @brief Switch to the next mode in ht_modes. Radio core only.
 *
 * Skips a mode that will not start. The last try is the current mode, so the
 * radio is never left without one.
 */
static void ht_rf_next_mode(void){
    u8 start = ht_rf_mode_index;
    for(u32 i = 1; i <= ht_mode_count; i++){
        if(ht_rf_use_mode((u8)((start + i) % ht_mode_count))) return;
    }
}

/**
 * @brief Carry out the PTT and mode changes core 0 posted. Radio core only.
 *
 * A mode change that arrives while transmitting waits until PTT is released.
 */
static void ht_rf_drain_cmds(void){
    rf_cmd cmd;
    while(rf_cmd_take(&cmd)){
        if(cmd.kind == RF_CMD_PTT) ht_rf_apply_ptt(cmd.ptt);
        else if(cmd.kind == RF_CMD_NEXT_MODE) ht_rf_next_mode_pending = 1;
        /* A request that arrives while transmitting waits for the end of the transmission. */
        if(ht_rf_next_mode_pending && !rf_keyed){
            ht_rf_next_mode_pending = 0;
            ht_rf_next_mode();
        }
    }
}

/**
 * @brief Start the RF module and the first mode, FM.
 *
 * Runs on core 0 at startup, before the radio core is launched.
 */
static void ht_rf_init(void){
    if(rf_init() != RF_OK){
        printf("Error initializing RF module!\n");
        return;
    }
    if(!ht_rf_use_mode(0)){
        printf("Error starting FM mode\n");
    }
}


static void sd_init(){
/*     gpio_init(pin_sd_card_detect);
    gpio_set_dir(pin_sd_card_detect, GPIO_IN);
    pico_fatfs_set_config(&sd_cfg);
    if(gpio_get(pin_sd_card_detect) == 0){
        printf("SD card detected, initializing...\n");
        // sd_fatfs_return_code = f_mount(&sd_fatfs, "", 1);
        for (int i = 0; i < 5; i++) {
            sd_fatfs_return_code = f_mount(&sd_fatfs, "", 1);
            if (sd_fatfs_return_code == FR_OK) { break; }
            printf("Mount attempt %d failed with return code %d. Retrying...\n", i+1, sd_fatfs_return_code);
            pico_fatfs_reboot_spi();
        }
        if(sd_fatfs_return_code!= FR_OK){
            printf("Failed to mount SD card with return code %d\n", sd_fatfs_return_code);
            return -1;
        }
        // if(sd_fatfs_return_code == FR_OK){
        //     printf("SD card initialized successfully!\n");
        // } else {
        //     printf("SD card initialization failed with return code %d\n", sd_fatfs_return_code);
        //     return -1;
        // }
    } else {
        printf("No SD card detected.\n");
        return 0;
    }
    if (sd_fatfs_return_code == FR_OK) {
        printf("Creating test DIR");
        f_mkdir("HT15");
        // f_unmount("");
    }
    return 1; */
}

/* SPI1 is shared: display sets MOSI+SCK only. Flash reads need MISO too. */

static void spi1_ensure_pins(void){
    /* Shared bus: display_init normally spi_init's SPI1. If display is skipped, flash still needs the controller. */
    static bool8 spi1_started = 0;
    if(!spi1_started){
        spi_init(spi1, SPI1_BAUD);
        spi_set_format(spi1, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
        spi1_started = 1;
    }
    gpio_set_function(pin_spi1_sdi, GPIO_FUNC_SPI); /* MOSI = GPIO11 = DISPLAY_SDI / flash SI */
    gpio_set_function(pin_spi1_sdo, GPIO_FUNC_SPI); /* MISO = GPIO12 = FLASH_SDO */
    gpio_set_function(pin_spi1_clk, GPIO_FUNC_SPI); /* SCK  = GPIO10 */

    /* keep unused CS high so nothing else drives the bus */
    gpio_init(pin_display_cs);
    gpio_set_dir(pin_display_cs, GPIO_OUT);
    gpio_init(pin_sd_cs);
    gpio_set_dir(pin_sd_cs, GPIO_OUT);
    gpio_init(pin_flash_cs);
    gpio_set_dir(pin_flash_cs, GPIO_OUT);
    spi1_force_select(spi1_device_none);
}

static void flash_init(void){
    /* display_init already spi_init'd SPI1; it never muxes MISO */
    spi1_ensure_pins();
    mx25_error_t err = mx25_init(&extflash_state);
    if(err == MX25_ERROR_SUCCESS || err == MX25_ERROR_ID_MISMATCH){
        printf("flash JEDEC %02X %02X %02X  cap=%lu (err=%d)\n",
               extflash_state.manufacturer_id,
               extflash_state.memory_type,
               extflash_state.memory_density,
               (unsigned long)extflash_state.capacity_bytes,
               (int)err);
    }else{
        printf("flash init failed: %d\n", (int)err);
    }
}

/* One-shot bring-up suite for MX25 — not a forever main-loop burn-in. */

static bool8 flash_selftest_done = 0;

static bool8 flash_buf_eq(const u8 *a, const u8 *b, u32 n){
    ifor(i, n){ if(a[i] != b[i]) return 0; }
    return 1;
}

static bool8 flash_buf_all(const u8 *a, u32 n, u8 v){
    ifor(i, n){ if(a[i] != v) return 0; }
    return 1;
}

static void flash_fill_pattern(u8 *buf, u32 n, u32 seed){
    ifor(i, n){
        buf[i] = (u8)((seed + i * 131u + ((i * i) & 0xFFu)) & 0xFFu);
        if(buf[i] == 0) buf[i] = 0xA5; /* avoid all-zero vs MISO-stuck-low */
    }
}

static void flash_test(void){
    if(flash_selftest_done) return;
    flash_selftest_done = 1;
    spi1_ensure_pins();
    printf("=== flash selftest start ===\n");
    u32 fails = 0;
    mx25_error_t err;
    absolute_time_t t0, t1;
    u8 jedec[3] = {0};
    u8 page_w[MX25_PAGE_SIZE];
    u8 page_r[MX25_PAGE_SIZE];
    u8 cross_w[32];
    u8 cross_r[32];
    u8 mid_w[64];
    u8 mid_r[64];
    u8 erased[16];
    /* 1) JEDEC / geometry */
    err = mx25_read_jedec_id(&extflash_state, &jedec[0], &jedec[1], &jedec[2]);
    printf("JEDEC re-read %02X %02X %02X err=%d match=%u cap=%lu\n",
           jedec[0], jedec[1], jedec[2], (int)err,
           (unsigned)mx25_id_matches_expected(&extflash_state),
           (unsigned long)extflash_state.capacity_bytes);
    if(err != MX25_ERROR_SUCCESS || !mx25_id_matches_expected(&extflash_state)) fails++;
    if(extflash_state.capacity_bytes != MX25_CAPACITY_BYTES){
        printf("FAIL capacity expected %lu got %lu\n",
               (unsigned long)MX25_CAPACITY_BYTES,
               (unsigned long)extflash_state.capacity_bytes);
        fails++;
    }
    /* 2) erase leaves 0xFF */
    const u32 sec0 = 0x000000u;
    err = mx25_sector_erase(&extflash_state, sec0);
    printf("sector_erase(0) err=%d\n", (int)err);
    if(err != MX25_ERROR_SUCCESS) fails++;
    err = mx25_read(&extflash_state, sec0, erased, sizeof erased);
    printf("post-erase read err=%d all_FF=%u\n", (int)err,
           (unsigned)flash_buf_all(erased, sizeof erased, 0xFF));
    if(err != MX25_ERROR_SUCCESS || !flash_buf_all(erased, sizeof erased, 0xFF)) fails++;
    /* 3) full 256 B page program + read (page rate) */
    flash_fill_pattern(page_w, MX25_PAGE_SIZE, 0xC0FFEEU);
    t0 = get_absolute_time();
    err = mx25_page_program(&extflash_state, sec0, page_w, MX25_PAGE_SIZE);
    t1 = get_absolute_time();
    i64 page_us = absolute_time_diff_us(t0, t1);
    printf("page_program 256B err=%d time_us=%ld\n", (int)err, (long)page_us);
    if(err != MX25_ERROR_SUCCESS) fails++;
    t0 = get_absolute_time();
    err = mx25_read(&extflash_state, sec0, page_r, MX25_PAGE_SIZE);
    t1 = get_absolute_time();
    i64 read_us = absolute_time_diff_us(t0, t1);
    bool8 page_ok = (err == MX25_ERROR_SUCCESS) && flash_buf_eq(page_w, page_r, MX25_PAGE_SIZE);
    printf("page_read 256B err=%d time_us=%ld match=%u\n", (int)err, (long)read_us, (unsigned)page_ok);
    if(!page_ok) fails++;
    {
        i64 pu = page_us > 0 ? page_us : 1;
        i64 ru = read_us > 0 ? read_us : 1;
        printf("page_program_rate ~ %ld B/s  page_read_rate ~ %ld B/s\n",
               (long)((MX25_PAGE_SIZE * 1000000LL) / pu),
               (long)((MX25_PAGE_SIZE * 1000000LL) / ru));
    }
    /* 4) page_program must reject cross-page span */
    err = mx25_page_program(&extflash_state, sec0 + MX25_PAGE_SIZE - 8, page_w, 16);
    printf("page_program cross-page expect ALIGN err=%d\n", (int)err);
    if(err != MX25_ERROR_ALIGN){
        printf("FAIL expected MX25_ERROR_ALIGN\n");
        fails++;
    }
    /* 5) mx25_write spanning a page boundary (driver splits pages) */
    flash_fill_pattern(cross_w, sizeof cross_w, 0xBEEFU);
    u32 cross_addr = sec0 + MX25_PAGE_SIZE - 8; /* 8 in page0, 24 in page1 */
    err = mx25_sector_erase(&extflash_state, sec0);
    if(err != MX25_ERROR_SUCCESS) fails++;
    t0 = get_absolute_time();
    err = mx25_write(&extflash_state, cross_addr, cross_w, sizeof cross_w);
    t1 = get_absolute_time();
    printf("cross_page write 32B @ +%lu err=%d time_us=%ld\n",
           (unsigned long)(cross_addr - sec0), (int)err,
           (long)absolute_time_diff_us(t0, t1));
    if(err != MX25_ERROR_SUCCESS) fails++;
    err = mx25_read(&extflash_state, cross_addr, cross_r, sizeof cross_r);
    bool8 cross_ok = (err == MX25_ERROR_SUCCESS) && flash_buf_eq(cross_w, cross_r, sizeof cross_w);
    printf("cross_page read match=%u err=%d\n", (unsigned)cross_ok, (int)err);
    if(!cross_ok) fails++;
    /* 6) mid-chip offset */
    const u32 mid = 0x010000u; /* 64 KiB in */
    flash_fill_pattern(mid_w, sizeof mid_w, 0x1234u);
    err = mx25_write_erase(&extflash_state, mid, mid_w, sizeof mid_w);
    printf("mid write_erase @0x%lX 64B err=%d\n", (unsigned long)mid, (int)err);
    if(err != MX25_ERROR_SUCCESS) fails++;
    err = mx25_read(&extflash_state, mid, mid_r, sizeof mid_r);
    bool8 mid_ok = (err == MX25_ERROR_SUCCESS) && flash_buf_eq(mid_w, mid_r, sizeof mid_w);
    printf("mid read match=%u err=%d\n", (unsigned)mid_ok, (int)err);
    if(!mid_ok) fails++;
    /* 7) status idle after ops */
    u8 sr = 0xFF;
    err = mx25_read_status(&extflash_state, &sr);
    printf("status err=%d SR=0x%02X busy=%u\n", (int)err, sr,
           (unsigned)mx25_is_busy(&extflash_state));
    if(err != MX25_ERROR_SUCCESS || (sr & MX25_SR_WIP) || mx25_is_busy(&extflash_state)) fails++;
    /* 8) 64K block erase at mid */
    t0 = get_absolute_time();
    err = mx25_block_erase(&extflash_state, mid);
    t1 = get_absolute_time();
    printf("block_erase @0x%lX err=%d time_us=%ld\n",
           (unsigned long)mid, (int)err, (long)absolute_time_diff_us(t0, t1));
    if(err != MX25_ERROR_SUCCESS) fails++;
    err = mx25_read(&extflash_state, mid, mid_r, sizeof mid_r);
    bool8 blk_ff = (err == MX25_ERROR_SUCCESS) && flash_buf_all(mid_r, sizeof mid_r, 0xFF);
    printf("post-block_erase all_FF=%u err=%d\n", (unsigned)blk_ff, (int)err);
    if(!blk_ff) fails++;
    printf("=== flash selftest done fails=%lu ===\n", (unsigned long)fails);
}

static void display_init(){
    ssd1681_config_t display_config;
    ssd1681_get_default_config_3wire(&display_config);
    display_config.spi_port = 1;
    display_config.spi_baudrate = SPI1_BAUD;
    display_config.spi_mode = SSD1681_SPI_3WIRE;
    display_config.pin_mosi = pin_spi1_sdi;
    display_config.pin_sck = pin_spi1_clk;
    display_config.pin_cs = pin_display_cs;
    display_config.pin_rst = pin_display_reset;
    display_config.pin_busy = pin_display_busy;
    if(ssd1681_init(&display_config)!=0){
        printf("Error initializing display!\n");
        return;
    } else{
        printf("Display initialized successfully!\n");
    }
    // sleep_ms(100);
    // ssd1681_clear(SSD1681_COLOR_BLACK);
    // ssd1681_write_buffer(SSD1681_COLOR_BLACK);
    // ssd1681_update(SSD1681_UPDATE_CLEAN_FULL);
    ssd1681_clear(SSD1681_COLOR_BLACK);
    // ssd1681_clear(SSD1681_COLOR_RED);
    ssd1681_write_buffer(SSD1681_COLOR_BLACK);
    // ssd1681_write_buffer(SSD1681_COLOR_RED);
    ssd1681_update(SSD1681_UPDATE_CLEAN_FULL);
}

static void encoder_init(){
    gpio_init(pin_encoder_a);
    gpio_set_dir(pin_encoder_a, GPIO_IN);
    gpio_init(pin_encoder_b);
    gpio_set_dir(pin_encoder_b, GPIO_IN);
    //cant use PIO in the prototype. GPIO 31 and 32 are in different blocks and the quadrature encoder PIO program needs both pins to be in the same block.
    /* initialize quadrature encoder PIO program on pin_encoder_a and pin_encoder_b */
    // pio_add_program(ENCODER_PIO, &quadrature_encoder_program);
    // quadrature_encoder_program_init(ENCODER_PIO, ENCODER_SM, pin_encoder_a, 0);
}

static i8 encoder_get_difference(){
    encoder_debounce_state=((encoder_debounce_state<<1) | gpio_get(pin_encoder_a)) & 0b111;/* store the last three states of the encoder A pin */
    if(encoder_debounce_state==0b100){
        if(gpio_get(pin_encoder_b)){
            printf("Channel +\n");
            return 1;
        } else{
            printf("Channel -\n");
            return -1;
        }
    }
    return 0;
    // Below is for PIO. cant use it on prototype because of pin assignment issues mentioned in encoder_init()
    // u32 new_value = quadrature_encoder_get_count(ENCODER_PIO, ENCODER_SM);
    // i8 difference = (i32)(new_value - encoder_last_value);
    // printf("Encoder raw value: %"PRIu32"\n", new_value);
    // printf("Encoder difference: %"PRId8"\n", difference);
    // encoder_last_value = new_value;
    // return difference;
}


static inline void _ht_poll_input(ht_state * ht){
    u32 columns = array_size(button_power_pin);
    u32 rows = array_size(button_sense_pin);
    ifor(c, columns){
        gpio_put(button_power_pin[c], 1);
        sleep_us(1);
        ifor(r, rows){
            bool8 pin = gpio_get(button_sense_pin[r]);
            button_debounce_buffer[(button_debounce_buffer_index * columns * rows) + r * columns + c] = pin;
        }
        gpio_put(button_power_pin[c], 0);
        sleep_us(1);
    }
    /* evaluate if a button is released or not */
    bool8 buttons[BUTTONS_SIZE] = {0};
    ifor(b, BUTTONS_SIZE) {
        ifor(d, BUTTON_DEBOUNCE_BUFFER_SIZE){
            u32 buffer_offset = circle_buffer_index_at(2, button_debounce_buffer_index - d);
            /* quick and durty but if the last 4 loops and the button is off we can assume its actually off and not ringing.*/
            buttons[b] = button_debounce_buffer[buffer_offset * BUTTONS_SIZE + b];
        }
    }
    button_debounce_buffer_index = circle_buffer_index_at(2, button_debounce_buffer_index+1);
    ifor(b, BUTTONS_SIZE){
        u32 key = key_map[b];
        if(key == key_unknown) continue;
        if(buttons[b]){
            if(key_states[key] == key_state_repeat) continue;
            else if(key_states[key] == key_state_pressed){
                /* time32 time_sense_last_change = time_us_32() - last_key_changed_timestamp[key];
                printf("button %" PRIu32" time %" PRIu32" \n", b, last_key_changed_timestamp[key]);
                if(time_sense_last_change > millis_until_repeating){
                    key_states[key] = key_state_repeat;
                } */
            }else {
                key_states[key] = key_state_pressed;
                last_key_changed_timestamp[key] = time_us_32();
            }
        }else{
            key_states[key] = key_state_released;
            last_key_changed_timestamp[key] = time_us_32();
        }
    }
    /* process encoder */
    // selected_channel_khz += encoder_get_difference()*25;
    /* read volume pot */
    current_volume = get_volume_pot();
    if(abs(current_volume-last_volume)>2){
        printf("%"PRIu8":volume\n", current_volume);
        last_volume = current_volume;
        audio_amp_set_volume(current_volume);
    }
    /* copy polled keys into ht_state (arrays are not assignable) */
    ifor(k, key_max_enum){
        ht->key_states[k] = key_states[k];
    }
}

#define HTUI_EXTERNAL_EXPORT static

#define HTUI_IMPLEMENTATION

#include "ui_bitmaps.h"

HTUI_EXTERNAL_EXPORT bool8 htui_external_draw(htui_display_draw_command * command, void * p_user_state){
    /*TODO: make this clean just the area not the whole screen.*/
    if(command->mode == htui_draw_command_mode_deep_clean){
        ssd1681_write_buffer_and_update_if_ready(SSD1681_UPDATE_CLEAN_FULL);
    }else if(command->mode == htui_draw_command_mode_full_deep_clean){
        ssd1681_write_buffer_and_update_if_ready(SSD1681_UPDATE_CLEAN_FULL_AGGRESSIVE);
    }
    // printf("COmmand x %d y %d w %d h %d \n", command->x, command->y, command->width, command->height);
    ifor(px, command->width){
        ifor(py, command->height){
            ssd1681_write_point(SSD1681_COLOR_BLACK, command->x + px, command->y + py, !test_bit_at_index(command->buffer, px + py * command->width));
        }
    }
    if(command->mode == htui_draw_command_mode_finished){
        ssd1681_write_buffer_and_update_if_ready(SSD1681_UPDATE_FAST_PARTIAL);
        // ssd1681_write_buffer(SSD1681_COLOR_BLACK);
        // ssd1681_write_cmd(CMD_DISPLAY_UPDATE_CONTROL);
        // ssd1681_write_data(0x00);
        // ssd1681_write_data(0x80);
        // ssd1681_write_cmd(CMD_DISPLAY_UPDATE_CONTROL_2);
        // ssd1681_write_data(0xFE);
        // ssd1681_write_cmd(CMD_MASTER_ACTIVATION);
    }
    return true;
}

#endif /*!defined(MOCK_RADIO)*/

#if !defined(MOCK_RADIO)
#define HT15_AUDIO_TOOLKIT_IMPLEMENTATION
#endif
#define HT15_AUDIO_IMPLEMENTATION
#include "audio.h"
#if !defined(HT15_AUDIO_TOOLKIT)
#define HT15_AUDIO_TOOLKIT_IMPLEMENTATION
#include "audio_toolkit.h"
#endif

HTUI_EXTERNAL_EXPORT bool8 htui_external_list_fonts(fat_str ** out_fonts, u32 * out_fonts_size, void * user_state){
    static fat_str internal_font = {
        .size = array_size("internal_font"),
        .data = "internal_font",
    };
    *out_fonts = &internal_font;
    *out_fonts_size = 1;
    return 1;
}

HTUI_EXTERNAL_EXPORT bool8 htui_external_list_code_points(fat_str const font, u8 ** out_code_points, u32 * out_code_points_size, void * user_state){
    if(memcmp(font.data, "internal_font", font.size)) return false;
    *out_code_points = glyph_code_points;
    *out_code_points_size = 83;
    return 1;
}

HTUI_EXTERNAL_EXPORT bool8 htui_external_get_glyph(fat_str const font, u32 code_point_index, htui_glyph const ** out_glyph, void * user_state){
    if(memcmp(font.data, "internal_font", font.size)) return false;
    if(code_point_index > 'z' || code_point_index < '!') return false;
    *out_glyph = glyphs + (code_point_index-'!');
    return 1;
}

HT15_EXPORT bool8 ht15_initalize(void){

#if !defined(MOCK_RADIO)
    gpio_init(pin_led_status);
    gpio_set_dir(pin_led_status, GPIO_OUT);
    gpio_put(pin_led_status, 1);
    if(!stdio_init_all()){
        ifor(i, blink_code_stdio_failed_to_initalize){
            sleep_ms(333);
            gpio_put(pin_led_status, 0);
            sleep_ms(333);
            gpio_put(pin_led_status, 1);
            /* reset_usb_boot(0,0); */
        }
    }
    ifor(i, 6){
            gpio_init(button_sense_pin[i]);
            gpio_set_dir(button_sense_pin[i], GPIO_IN);
            gpio_pull_down(button_sense_pin[i]);
    }
    ifor(i, 4){
            gpio_init(button_power_pin[i]);
            gpio_set_dir(button_power_pin[i], GPIO_OUT);
            gpio_pull_down(button_power_pin[i]);
    }
    set_sys_clock_khz(PROCESSOR_CLOCK_MHZ * KHZ, false);
    clock_configure(clk_peri, 0, CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLK_SYS, PROCESSOR_CLOCK_MHZ * MHZ, PROCESSOR_CLOCK_MHZ * MHZ); // set periphreal clock to same as system clock to not be limited at USB clock max (48MHz/2)
    sleep_ms(1000);
    printf("System clock: %d MHz\n", clock_get_hz(clk_sys) / MHZ);
    /* initalize i2c */
    i2c1_hw->enable = 0;
    sleep_us(10);
    gpio_set_function(pin_i2c1_sda, GPIO_FUNC_I2C);
    gpio_set_function(pin_i2c1_scl, GPIO_FUNC_I2C);
    i2c_init(i2c1, 100 * KHZ);
    // gpio_init(pin_display_cs);
    // gpio_set_dir(pin_display_cs, GPIO_OUT);
    // gpio_init(pin_sd_cs);
    // gpio_set_dir(pin_sd_cs, GPIO_OUT);
    // gpio_init(pin_flash_cs);
    // gpio_set_dir(pin_flash_cs, GPIO_OUT);
    // spi1_force_select(spi1_device_none); /* deselect all devices on spi1 bus */
    // spi_init(spi1, 8 * MHZ); //8MHz is 20 MHz measured for some reason
    // spi_set_format(spi1, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
    // gpio_set_function(pin_spi1_sdi, GPIO_FUNC_SPI);
    // gpio_set_function(pin_spi1_sdo, GPIO_FUNC_SPI);
    // gpio_set_function(pin_spi1_clk, GPIO_FUNC_SPI);
    /*TODO: all display stuff goes on another thread*/
    printf("initalize display\n");
    display_init();
    printf("initalize encoder\n");
    encoder_init();
    printf("initalize rf\n");
    ht_rf_init();
    printf("initalize audio codec\n");
    audio_init(current_volume);
    printf("initalize onboard flash\n");
    flash_init();
    // flash_test(); /* one-shot before UI; do not run inside draw loop */
    // printf("initalize sd\n");
    /* SD card needs to init before anything else because it starts in SD mode and needs to be switched to SPI mode before the display can be used, which shares the same SPI bus */
    // sd_init();
    adc_init();
    adc_gpio_init(pin_v_bat);
    adc_gpio_init(pin_pot_volume);
#else

#endif
    return 1;
}

u64 realtime_loop_rate_hz = AUDIO_SAMPLE_RATE;
void ht15_run_realtime_core(void){
    bool8 up_pressed = false;
    bool8 down_pressed = false;
    u32 last_channel_khz = 0;
    i16 rx_cfm_last = 0;
    u32 rx_cfm_log_div = 0;
    u32 rx_squelch_div = 0;
    u64 realtime_cycle_count = 0;
    u64 loop_time_target_us = 1000000/realtime_loop_rate_hz;
    u16 slowest_loop_time_us = 0;
    f32 rolling_average_loop_time_us = 0.0f;
    u64 current_time_us = time_us_64();
    u64 loop_target_end_us = current_time_us + loop_time_target_us;
    (void)slowest_loop_time_us;
    (void)rolling_average_loop_time_us;
    while(true){
#if !defined(MOCK_RADIO)
        audio_apply_mic_source();
#endif
        ht_rf_drain_cmds();
        /* sample encoder and buttons every 1ms */
        if((realtime_cycle_count%(realtime_loop_rate_hz/1000)) == 0){
            if(!rf_keyed){
                selected_channel_khz += encoder_get_difference()*25;
                if (key_states[key_up] == key_state_pressed){
                    if(up_pressed){} else{
                        selected_channel_khz += 1000;
                        up_pressed = true;
                    }
                } else{
                    up_pressed = false;
                }
                if (key_states[key_down] == key_state_pressed){
                    if(down_pressed){} else{
                        selected_channel_khz -= 1000;
                        down_pressed = true;
                    }
                } else{
                    down_pressed = false;
                }
                /* enforce HAM bands and roll between 2M and 70CM */
                if(selected_channel_khz > 220000){
                    if(selected_channel_khz>440000){
                        selected_channel_khz -= 296000;
                    } else if(selected_channel_khz<420000){
                        selected_channel_khz -= 272000;
                    }
                } else {
                    if(selected_channel_khz>148000){
                        selected_channel_khz += 272000;
                    } else if(selected_channel_khz<144000){
                        selected_channel_khz += 296000;
                    }
                }
                if(selected_channel_khz != last_channel_khz){
                    rf_set_frequency(selected_channel_khz * KHZ);
                    last_channel_khz = selected_channel_khz;
                }
            }
        }
        if(rf_keyed){
            i32 mic = audio_get_sample();
            i16 rf_out = 0;
            i32 spk = 0;
            ht_mode_io io = {0};
            io.mic = &mic;
            io.rf_out = &rf_out;
            io.speaker = &spk;
            io.count = 1;
            io.ptt = 1;
            io.rssi_dbm = (f32)rf_rssi_dbm;
            io.time_us = loop_target_end_us;
            if(ht_rf_mode && ht_rf_mode->process) ht_rf_mode->process(ht_rf_mode_mem, &io);
            rf_write_samples(&rf_out, 1);
            rx_cfm_last = (i16)(rf_out / RF_FM_COUNT_STEP);
            if(io.emit_audio) audio_play_sample(spk);
        } else{
            bool8 rssi_fresh = 0;
            /* Squelch ~125 Hz. The mode decides. side1 = monitor. */
            if(++rx_squelch_div >= (u32)(realtime_loop_rate_hz / 125u)){
                rx_squelch_div = 0;
                rf_rssi rssi = {0};
                if(rf_read_rssi(&rssi) == RF_OK){
                    rf_cs = rssi.carrier_sense;
                    if(rssi.valid) rf_rssi_dbm = (i16)rssi.dbm;
                }
                rssi_fresh = 1;
            }
            for (i8 i=0; i<AUDIO_CODEC_OVERSAMPLING_RATIO; i++){
                i16 rf_in = 0;
                i32 spk = 0;
                ht_mode_io io = {0};
                /* Waits for the radio's sample clock when it has one. */
                rf_read_samples(&rf_in, 1);
                io.rf_in = &rf_in;
                io.speaker = &spk;
                io.count = 1;
                io.monitor = (key_states[key_side1] != key_state_released);
                io.rssi_dbm = (f32)rf_rssi_dbm;
                io.squelch_open = ht_rf_squelch_open;
                if(rssi_fresh && i == 0 && ht_rf_mode) io.squelch_open = ht_mode_squelch(ht_rf_mode, ht_rf_mode_mem, &io);
                ht_rf_squelch_open = io.squelch_open;
                io.time_us = loop_target_end_us;
                if(ht_rf_mode && ht_rf_mode->process) ht_rf_mode->process(ht_rf_mode_mem, &io);
                rx_cfm_last = (i16)(rf_in / RF_FM_COUNT_STEP);
                if(io.emit_audio) audio_play_sample(spk);
                if(++rx_cfm_log_div >= (u32)(realtime_loop_rate_hz * 5u)){
                    rx_cfm_log_div = 0;
                    printf("RX RSSI=%d dBm cs=%u sq=%u cfm=%d rxBW=%lu %s clock=%s\n",
                        (int)rf_rssi_dbm, (unsigned)rf_cs, (unsigned)ht_rf_squelch_open,
                        (int)rx_cfm_last, (unsigned long)rf_rx_bandwidth_hz(),
                        ht_rf_mode ? ht_rf_mode->name : "?",
                        rf_sample_clock() ? "radio" : "timer");
                }
            }
        }
        realtime_cycle_count += 1;
        current_time_us = time_us_64();
        if(!rf_keyed && rf_sample_clock()){
            loop_target_end_us = current_time_us; /* the radio's clock already set the pace */
        } else {
            sleep_us(loop_target_end_us>current_time_us ? loop_target_end_us-current_time_us : 0);
        }
        loop_target_end_us += loop_time_target_us;
    }
}

HT15_EXPORT bool8 ht_push_screen(ht_state* ht, PFN_display_screen screen,
                                 void* state) {
  if (screen == NULL) return false;
  if (ht->screen_depth == 0) {
    ht->screens[ht->screen_depth] = screen;
    ht->screen_states[ht->screen_depth] = state;
  } else {
    if (ht->current_screen + 2 > UINT8_MAX) return false;
    ht->screen_depth = ht->current_screen + 1;
    ht->screens[ht->screen_depth] = screen;
    ht->screen_states[ht->screen_depth] = state;
    ht->current_screen += 1;
  }
  ht->screen_depth += 1;
  return true;
}

HT15_EXPORT void ht_go_forwards_a_screen(ht_state * ht){
    if(ht->current_screen == 0) return;
    ht->current_screen -=1;
}

HT15_EXPORT void ht_go_backwards_a_screen(ht_state * ht){
    if(ht->current_screen+1 == ht->screen_depth) return;
    ht->current_screen +=1;
}

static inline void _ht_call_current_screen(ht_state * ht){
    ht->screens[ht->current_screen](ht, ht->screen_states[ht->current_screen]);
}

typedef struct{
    u8 selected_channel;
    u8 channel_indices[2];
} home_state;

home_state public_home_state = (home_state){
    .selected_channel = UINT8_MAX,
    .channel_indices = {UINT8_MAX, UINT8_MAX}
};

static void _ht_initalize_home(ht_state * ht, htui_state * ui, void ** p_out_home_state){
    if(!p_out_home_state) return;
    *p_out_home_state = &public_home_state;
}
/*TODO: make sure this can be a callback on the pico like this*/
/* PFN_display_screen is (ht_state*, void*) — no ui arg. Width matches htui_initalize(200,200). */

static void _ht_render_home(ht_state * ht, void * p_home_state){
    /* TODO: display 2 channels here, have the channels render themselves and pass forth and back state like key pressed or enter or whatever so that we can push a screen if needed
     * Channels can be loaded from configured device state, they will load whatever module they are dependent on first.
     * Channels is just a working name until I can figure out what this thing actually is.
     * This could display anythiing from a FM, AM, DMR, M17 channel, to groups, to a DOG COLLOR module with the ability to change levels through the input, or some other programmed application that you want to activate by pressing tx or other keys on the home screen.
     */
    if(!p_home_state) return;
    home_state * state = (home_state *)p_home_state;
    const u16 home_width = 200;
    /*channel 0*/ {
        rect display = (rect){
            .x = 0,
            .x2 = home_width,
            .y = 50,
            .y2 = 100,
        };
        bool8 is_selected = state->selected_channel == 0;
        if(state->channel_indices[0] == UINT8_MAX){
            /*TODO: display emtpy channel*/
        } else if(ht->channels != NULL && state->channel_indices[0] < ht->channels_size){
            ht_channel channel = ht->channels[state->channel_indices[0]];
            if(is_selected){
                if(ht->key_states[key_enter] == key_state_pressed){
                    if(!ht_push_screen(ht, channel.configuration, channel.state)){
                        printf("unable to open configuration for channel %d", state->channel_indices[0]);
                    }
                    return;
                }
                /*TODO:rotary encoder for switching through the configured channels list. */
                /*TODO: ability to goto a screen that lists out channels. */
            }
            if(channel.display){
                channel.display(ht, is_selected, display, channel.state);
            }
        }
    }
    /*channel 1*/ {
        rect display = (rect){
            .x = 0,
            .x2 = home_width,
            .y = 100,
            .y2 = 150,
        };
        bool8 is_selected = state->selected_channel == 1;
        if(state->channel_indices[1] == UINT8_MAX){
            /*TODO: display emtpy channel*/
        } else if(ht->channels != NULL && state->channel_indices[1] < ht->channels_size){
            ht_channel channel = ht->channels[state->channel_indices[1]];
            if(channel.display){
                channel.display(ht, is_selected, display, channel.state);
            }
        }
    }
}
/* checks for a key state and returns true if it hans't already been handled and sets handled to true.*/

HT15_EXPORT bool8 ht15_handle_key(ht_state * ht, key_tag key, key_state state){
    if(ht->key_states_handled[key]) return false;
    else if(ht->key_states[key] == state) return true;
    else return false;
}

HT15_EXPORT bool8 ht15_run(void){
    /*TODO: we probably want this in initalize so that we can put radio metadata that can passed down to side loaded modules*/
    ht_state ht = {0};
    u32 cycle = 0;
    bool8 should_clean_display = 1;
    _ht_poll_input(&ht); // make sure curent_volume is set before launching the realtime core
    multicore_launch_core1(ht15_run_realtime_core);
    htui_state ui_state;
    u32 settings_button_id = 0;
    bool8 last_headset_connected = false; // the audio_init() expects the headset to be disconnected at first
    u32 info_id = 0;
    u32 info_id2 = 0;
    bool8 in_settings = false;
    printf("Initalize\n");
    htui_initalize(200, 200, &ui_state, NULL);
    /* In the future the homescreen can be set through the config.*/
    ht_push_screen(&ht, &_ht_render_home, &public_home_state);
    u64 loop_time_target_us = 10000; //target loop time of 10ms
    u16 slowest_loop_time_us = 0;
    float rolling_average_loop_time_us = 0.0f;
    u64 loop_start_us = time_us_64();
    while(1){
        if(last_headset_connected != audio_get_headset_attached()){
            last_headset_connected = !last_headset_connected;
            if(last_headset_connected){
                audio_set_route_headset_path(true);
                audio_set_route_speaker_path(false);
                audio_set_mic_source(true);
                printf("Headset Connected\n");
            } else{
                audio_set_route_headset_path(false);
                audio_set_route_speaker_path(true);
                audio_set_mic_source(false);
                printf("Headset Disconnected\n");
            }
        }
        _ht_poll_input(&ht);
        /* TODO: we need to pass key state down through external modules.*/
        bool8 any_key_pressed = 0;
        bool8 any_key_held = 0;
        ifor(key, key_max_enum){
            any_key_held |= key_states[key] == key_state_repeat;
            any_key_pressed |= key_states[key] == key_state_pressed;
            if(key == key_enter && key_states[key] == key_state_pressed){
                should_clean_display = 1;
            }
        }
        /* if(any_key_held){ if((cycle & 0b1111) == 0b1111) led_status_value = !led_status_value; }
        else */ if(any_key_pressed && !key_states[key_ptt] && !key_states[key_side1]){
            led_status_value = 0;
            audio_beep(4000, 50, calculate_volume(current_volume/2));
        } else if((cycle & 0b111111) == 0b111111) led_status_value = !led_status_value;
        if(!(cycle & 0b111111)){
            /* DefCon-style exclusive UI: debug framebuffer path OR htui — never both.
             * Drawing both was corrupting the e-ink (garbled TX/vol + black bar). */
            if(USE_DEBUG_UI){
                char voltage_string[8];
                snprintf(voltage_string, sizeof(voltage_string), "%.2fV", get_battery_voltage());
                char channel_string[16];
                snprintf(channel_string, sizeof(channel_string), "%.3f", (float)selected_channel_khz / 1000.0f);
                char volume_string[8];
                snprintf(volume_string, sizeof(volume_string), "%02u", (unsigned)current_volume);
                char rssi_string[6];
                snprintf(rssi_string, sizeof(rssi_string), "%04d", (int)rf_rssi_dbm);
                const char *tx_string = rf_keyed ? "TX  " : "  RX";
                const char *ht15_string = "HT-15";
                const char *proto_string = "Prototype Hardware";
                const char *arkos_string = "ArkosEngineering.com";

#if !defined(MOCK_RADIO)
                /* clear gram each full refresh so partial ghosts/black bars do not stick */
                if(should_clean_display){
                    ssd1681_clear(SSD1681_COLOR_BLACK); /* white paper / clear black plane */
                }
                ssd1681_draw_string(SSD1681_COLOR_BLACK, 10, 10, voltage_string, (uint16_t)strlen(voltage_string), 1, SSD1681_FONT_8);
                ssd1681_draw_string(SSD1681_COLOR_BLACK, 84, 10, tx_string, 4, 1, SSD1681_FONT_8);
                ssd1681_draw_string(SSD1681_COLOR_BLACK, 176, 10, volume_string, (uint16_t)strlen(volume_string), 1, SSD1681_FONT_8);
                ssd1681_draw_string(SSD1681_COLOR_BLACK, 128, 10, rssi_string, (uint16_t)strlen(rssi_string), 1, SSD1681_FONT_8);
                ssd1681_draw_string(SSD1681_COLOR_BLACK, 24, 48, ht15_string, 5, 1, SSD1681_FONT_32);
                ssd1681_draw_string(SSD1681_COLOR_BLACK, 28, 80, proto_string, 18, 1, SSD1681_FONT_8);
                ssd1681_draw_string(SSD1681_COLOR_BLACK, 44, 130, channel_string, (uint16_t)strlen(channel_string), 1, SSD1681_FONT_16);
                char mode_string[5]; /* padded so a shorter name erases a longer one */
                snprintf(mode_string, sizeof(mode_string), "%-4s", ht_modes[ht_rf_mode_index]->name);
                ssd1681_draw_string(SSD1681_COLOR_BLACK, 92, 154, mode_string, (uint16_t)strlen(mode_string), 1, SSD1681_FONT_8);
                ssd1681_draw_string(SSD1681_COLOR_BLACK, 20, 190, arkos_string, 20, 1, SSD1681_FONT_8);
                if(should_clean_display){
                    should_clean_display = ssd1681_write_buffer_and_update_if_ready(SSD1681_UPDATE_FAST_FULL)? 0 : 1;
                } else {
                    ssd1681_write_buffer_and_update_if_ready(SSD1681_UPDATE_FAST_PARTIAL);
                }
#else
                /* mock_radio path: same layout via mock_debug_ui_draw() */
                mock_debug_ui_draw(voltage_string, tx_string, volume_string, ht15_string, proto_string, channel_string, arkos_string, should_clean_display);
                should_clean_display = 0;

#endif
            } else {

#if !defined(MOCK_RADIO)
                if(should_clean_display){
                    ssd1681_wait_busy();
                    should_clean_display = ssd1681_write_buffer_and_update_if_ready(SSD1681_UPDATE_FAST_FULL)? 0 : 1;
                }
                char voltage_string[8];
                snprintf(voltage_string, sizeof(voltage_string), "%.2fV", get_battery_voltage());
                ssd1681_draw_string(SSD1681_COLOR_BLACK, 130, 10, voltage_string, (uint16_t)strlen(voltage_string), 1, SSD1681_FONT_8);
                char volume_string[10];
                u16 written = (u16)snprintf(volume_string, sizeof(volume_string), "%-u", (unsigned)current_volume);
                ssd1681_draw_string(SSD1681_COLOR_BLACK, 180, 10, volume_string, written, 1, SSD1681_FONT_8);

#endif
                htui_area_info main_area_info = { .type = htui_area_type_vertical, };
                htui_begin_area(&ui_state, &main_area_info);
                    if(htui_button(&ui_state, &settings_button_id, "settings") == htui_component_state_pressed){
                        in_settings = true;
                    }
                htui_end(&ui_state);
                _ht_call_current_screen(&ht);
                if(!htui_end_and_render(&ui_state)){
                    printf("end and render failed.\n");
                }
                if(ht15_handle_key(&ht, key_back, key_state_pressed)){
                    ht_go_backwards_a_screen(&ht);
                }
            }
        }
        {
            static bool8 hash_was_down = 0;
            static bool8 ptt_posted = 0;
            bool8 ptt = (key_states[key_ptt] == key_state_pressed) || audio_get_headset_ptt();
            bool8 hash_down = key_states[key_hash] == key_state_pressed;
            if(ptt != ptt_posted){
                rf_cmd cmd = { .kind = RF_CMD_PTT, .ptt = ptt };
                if(rf_cmd_post(cmd)) ptt_posted = ptt;
            }
            /* # cycles FM / CW while receiving. */
            if(hash_down && !hash_was_down && !rf_keyed){
                rf_cmd cmd = { .kind = RF_CMD_NEXT_MODE };
                if(rf_cmd_post(cmd)) hash_was_down = 1;
            } else {
                hash_was_down = hash_down;
            }
        }
        gpio_put(pin_led_status, led_status_value);
        cycle += 1;
        //control loop timing, track slowest loop time and rolling average for performance monitoring
        loop_start_us = time_us_64()-loop_start_us;
        sleep_us(loop_time_target_us>loop_start_us ? loop_time_target_us-loop_start_us : 0);
        if (loop_start_us > slowest_loop_time_us){
            slowest_loop_time_us = loop_start_us;
        }
        rolling_average_loop_time_us = (rolling_average_loop_time_us  *0.999f) + ((float)loop_start_us * 0.001f);
        loop_start_us = time_us_64();
    }
    return 1;
}

#endif /* HT15_IMPLEMENTATION */

#endif /* HT15_H */
