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
#include "pico/mutex.h"
#include "hardware/adc.h"
#include "hardware/spi.h"
#include "hardware/i2c.h"
#include "hardware/dma.h"
#include "hardware/pio.h"
#include "hardware/clocks.h"
#include <pico/bootrom.h>

#define HT15_UTIL_IMPLEMENTATION

#include "util.h"

#define HT15_AUDIO_TOOLKIT_IMPLEMENTATION

#include "audio_toolkit.h"

#define PICO_SSD1681_IMPLEMENTATION

#include"pico_ssd1681.h"

#define PICO_TLV320DAC3100_IMPLEMENTATION

#include "pico_tlv320dac3100.h"

#define RFMODULE_2M70CM_IMPLEMENTATION

#include "pico_rfmodule_2M70CM.h"

#define PICO_MX25L25645_IMPLEMENTATION

#include "pico_mx25l25645.h"
#include "quadrature_encoder.pio.h"

#define PICO_I2S_MIC_IMPLEMENTATION
// Looks like we are going to have to rewire the PCB. This PIO library needs DIN, BCLK, WORDSELECT in that order. on the mic I need to swap SCL and SDO. On the codec, I need to swap SDI, SDO
// #include "pico_i2s.h"

#include "ht15_i2s_mic_in.pio.h"

#define PICO_I2S_CODEC_IMPLEMENTATION

#include "ht15_i2s_codec_io.pio.h"

mutex_t rfmodule_mutex;

rfmodule_2m70cm_state_t rfmodule_state = {
    .config = {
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
    },
};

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

tlv320dac3100_t audioamp;

static f32 calculate_volume(u8 volume);

static void audio_amp_set_volume(u8 volume);

static void audio_stop_system_clock();

static void audio_start_system_clock();

static void audio_amp_reset_hard();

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

/* Re-apply bits that set_bw / set_frequency / upsampler can disturb. */
static void rf_reassert_nbfm_voice_path(void){
    u8 m2 = rfmodule_2m70cm_read_register(&rfmodule_state, CC1200_REG_MDMCFG2);
    rfmodule_2m70cm_write_register(&rfmodule_state, CC1200_REG_MDMCFG2, (u8)(m2 | 0x01));
    rfmodule_2m70cm_write_register(&rfmodule_state, CC1200_REG_MDMCFG0, 0x41);
    rfmodule_2m70cm_write_register(&rfmodule_state, CC1200_REG_MDMCFG1, 0x00);
    rfmodule_2m70cm_write_register(&rfmodule_state, CC1200_REG_PKT_CFG2, 0x03);
    rfmodule_2m70cm_write_register(&rfmodule_state, CC1200_REG_IF_MIX_CFG, 0x1C);
    rfmodule_2m70cm_write_register(&rfmodule_state, CC1200_REG_DCFILT_CFG, 0x5D);
    rfmodule_2m70cm_write_register(&rfmodule_state, CC1200_REG_IQIC, 0xCB);
    rfmodule_2m70cm_write_register(&rfmodule_state, CC1200_REG_FREQOFF_CFG, 0x00);
    rfmodule_2m70cm_write_register(&rfmodule_state, CC1200_REG_TOC_CFG, 0x00);
    rfmodule_2m70cm_write_register(&rfmodule_state, CC1200_REG_AGC_CS_THR, 0x0A); /* ~−89 dBm */
}

static void rf_init(){
    if(rfmodule_2m70cm_init(&rfmodule_state)!=0){
        printf("Error initializing RF module!\n");
        return;
    } else{
        rfmodule_2m70cm_set_modulation(&rfmodule_state, RFMODULE_MODULATION_FM);
        (void)rfmodule_2m70cm_set_symbol_rate_sps(&rfmodule_state, AUDIO_SAMPLE_RATE);
        (void)rfmodule_2m70cm_set_upsampler(&rfmodule_state, 64);
        /* NBFM ±5 kHz peak; set_bw() widens RX CHAN_BW to ≥20 kHz. */
        rfmodule_2m70cm_set_bw(&rfmodule_state, (u32)(10*KHZ));
        rfmodule_2m70cm_set_power_mode(&rfmodule_state, RFMODULE_2M70CM_POWER_MODE_RX_ONLY);
        rfmodule_2m70cm_set_frequency(&rfmodule_state, selected_channel_khz * KHZ);
        rf_reassert_nbfm_voice_path();
        rfmodule_2m70cm_set_rx(&rfmodule_state, true);
        printf("RF RX ready @ %lu kHz (rxBW=%lu Hz, IFMIX=%02X M0=%02X)\n",
            (unsigned long)selected_channel_khz,
            (unsigned long)rfmodule_state.current_rx_chan_bw_hz,
            rfmodule_2m70cm_read_register(&rfmodule_state, CC1200_REG_IF_MIX_CFG),
            rfmodule_2m70cm_read_register(&rfmodule_state, CC1200_REG_MDMCFG0));
    }
}

static void rf_transmit(u64 frequency_hz, bool8 amp_enable, f32 dbm, bool8 state){
    // rfmodule_2m70cm_write_register(&rfmodule_state, CC1200_REG_CFM_TX_DATA_IN, get_rand_32() & 0xFF); /* random data */
    // rfmodule_2m70cm_set_tx_data_raw(&rfmodule_state, get_rand_32()&0xFF);
    // printf("rf part/version: %02X / state %u\n",
    //     rfmodule_2m70cm_read_register(&rfmodule_state, CC1200_REG_PARTVERSION),
    //     rfmodule_2m70cm_read_register(&rfmodule_state, CC1200_REG_MARCSTATE));
    if(state==rfmodule_state.is_keyed){
        return;
    }
    mutex_enter_blocking(&rfmodule_mutex);
    if(!state){
        /* Restore NBFM RX profile after TX. */
        rfmodule_2m70cm_set_modulation(&rfmodule_state, RFMODULE_MODULATION_FM);
        (void)rfmodule_2m70cm_set_symbol_rate_sps(&rfmodule_state, AUDIO_SAMPLE_RATE);
        (void)rfmodule_2m70cm_set_upsampler(&rfmodule_state, 64);
        rfmodule_2m70cm_set_bw(&rfmodule_state, (u32)(10*KHZ));
        rfmodule_2m70cm_set_frequency(&rfmodule_state, frequency_hz);
        rf_reassert_nbfm_voice_path();
        rfmodule_2m70cm_set_power_mode(&rfmodule_state, RFMODULE_2M70CM_POWER_MODE_RX_ONLY);
        rfmodule_2m70cm_set_rx(&rfmodule_state, true);
        mutex_exit(&rfmodule_mutex);
        return;
    }
    rfmodule_2m70cm_write_cmd(&rfmodule_state, CC1200_CMD_SIDLE);
    if(amp_enable){
        rfmodule_2m70cm_set_power_mode(&rfmodule_state, RFMODULE_2M70CM_POWER_MODE_ON);
        rfmodule_2m70cm_set_output_dbm(&rfmodule_state, dbm);
    } else{
        rfmodule_2m70cm_set_power_mode(&rfmodule_state, RFMODULE_2M70CM_POWER_MODE_OFF);
        cc1200_set_output_level(&rfmodule_state, dbm);
    }
    rfmodule_2m70cm_set_modulation(&rfmodule_state, RFMODULE_MODULATION_FM);
    (void)rfmodule_2m70cm_set_symbol_rate_sps(&rfmodule_state, AUDIO_SAMPLE_RATE);
    (void)rfmodule_2m70cm_set_upsampler(&rfmodule_state, 64);
    /* TX: ±5 kHz NBFM peak matches RX scale (10 kHz channel arg → /2). */
    rfmodule_2m70cm_set_bw(&rfmodule_state, (u32)(10*KHZ));
    rfmodule_2m70cm_set_frequency(&rfmodule_state, frequency_hz);
    rfmodule_2m70cm_set_tx_data_raw(&rfmodule_state, 0);
    rfmodule_2m70cm_set_tx(&rfmodule_state, true);
    mutex_exit(&rfmodule_mutex);
    return;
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

static void audio_amp_reset_hard(){
    gpio_init(pin_audioamp_reset);
    gpio_set_dir(pin_audioamp_reset, GPIO_OUT);
    gpio_put(pin_audioamp_reset, 0); /* start_reset */
    sleep_us(10);
    gpio_put(pin_audioamp_reset, 1); /* finish_reset */
}

static void audio_start_system_clock(){
    /* configure microcontroller to output required MCLK signal on pin specified by master_clock_pin, derived from system clock
    set clkout to the crystal oscillator frequency (12MHz) */
    clock_gpio_init(pin_audioamp_masterclock, CLOCKS_CLK_GPOUT0_CTRL_AUXSRC_VALUE_XOSC_CLKSRC, 1);
}

static void audio_stop_system_clock(){
    gpio_init(pin_audioamp_masterclock);
    gpio_set_dir(pin_audioamp_masterclock, GPIO_OUT);
    gpio_put(pin_audioamp_masterclock, 0);
}
/* set volume on audio amp (0-99) */

static void audio_amp_set_volume(u8 volume){
    f32 vol = calculate_volume(volume);
    tlv320_set_channel_volume(&audioamp, 0, vol);  /* Left channel */
    tlv320_set_channel_volume(&audioamp, 1, vol);   /* Right channel */
}

static void mic_init(u32 sample_rate){
    u32 sample_depth = 32;
    f32 clock_div = ((float)PROCESSOR_CLOCK_MHZ * MHZ)/((float)(sample_depth * sample_rate * 8 * 2));
    i8 offset = pio_add_program(I2S_MIC_PIO, &ht15_i2s_mic_in_program);
    if(offset >= 0){
        ht15_i2s_mic_in_program_init(I2S_MIC_PIO, I2S_MIC_SM, offset, pin_mic_scl, clock_div);
        printf("Mic I2S initialized successfully with clock divider of %f!\n", clock_div);
        return;
    }
    printf("Mic failed to init. Could not fit program in PIO memory");
}

static void audio_codec_I2S_init(u32 sample_rate){
    u32 sample_depth = 32;
    f32 clock_div = ((float)PROCESSOR_CLOCK_MHZ * MHZ)/((float)(sample_depth * sample_rate * 10 * 2));
    i8 offset = pio_add_program(I2S_CODEC_PIO, &ht15_i2s_codec_io_program);
    if(offset >= 0){
        ht15_i2s_codec_io_init(I2S_CODEC_PIO, I2S_CODEC_SM, offset, pin_audioamp_sdi, clock_div);
        printf("Codec I2S initialized successfully with clock divider of %f!\n", clock_div);
        return;
    }
    printf("Codec I2S failed to init. Could not fit program in PIO memory");
}

static void audio_codec_init(){
    // init I2S PIO block
    audio_codec_I2S_init(AUDIO_SAMPLE_RATE*AUDIO_CODEC_OVERSAMPLING_RATIO);
    audio_amp_reset_hard();
    // Initialize TLV320DAC3100 audio amplifier over I2C and init audio_config->audioamp
    tlv320_init(&audioamp, i2c1, audioamp_i2c_address);
    audio_start_system_clock();
    // Set DAC processing block (PRB_P25 supports beep generator)
    tlv320_set_dac_processing_block(&audioamp, 25);
    // Set PLL clock input to MCLK (12MHz from RP2350)
    tlv320_set_pll_clock_input(&audioamp, TLV320DAC3100_PLL_CLKIN_BCLK);
    sleep_ms(10);
    // Set codec clock input to PLL (12MHz from RP2350)
    tlv320_set_codec_clock_input(&audioamp, TLV320DAC3100_CODEC_CLKIN_PLL);
    if(AUDIO_SAMPLE_RATE != 8*KHZ){
        printf("Sample rates other than 8KHZ are currently not supported by the audio codec. Defaulting to 8KHZ. Some things may not work as expected");
    }
    // Set clock dividers for 8kHz sample rate
    tlv320_set_ndac(&audioamp, true, 12);
    tlv320_set_mdac(&audioamp, true, 8);
    tlv320_set_dosr(&audioamp, 128);
    //PLL_CLK = CLK_IN * (R*(J+(D/10000)))/P
    tlv320_set_pll_values(&audioamp, 1, 16, 12, 0); // Set PLL to 98.304MHz
    tlv320_power_pll(&audioamp, true);
    // tlv320_set_codec_clock_input(&audioamp, TLV320DAC3100_CODEC_CLKIN_BCLK);
    // if(AUDIO_SAMPLE_RATE != 8*KHZ){
    //      printf("Sample rates other than 8KHZ are currently not supported by the audio codec. Defaulting to 8KHZ. Some things may not work as expected");
    // }
    // tlv320_set_ndac(&audioamp, true, 1);
    // tlv320_set_mdac(&audioamp, true, 1);
    // tlv320_set_dosr(&audioamp, 64);
    // Configure codec interface - I2S, 32-bit, codec is slave
    // IMPORTANT: Must be set BEFORE configuring BCLK dividers per datasheet power-up sequence
    tlv320_set_codec_interface(&audioamp, TLV320DAC3100_FORMAT_I2S, TLV320DAC3100_DATA_LEN_32, false, false);
    // Configure BCLK generation:
    // tlv320_set_bclk_n(&audioamp, true, 1);  // Enable BCLK divider with N=1
    // Configure BCLK output behavior (Page 1, Reg 0x1D):
    // - invert_bclk=false: normal polarity
    // - active_when_powered_down=true: keep BCLK running
    // - source=DAC_MOD_CLK: derive from DAC_MOD_CLK (2MHz) for cleaner division
    // tlv320_set_bclk_config(&audioamp, false, false, TLV320DAC3100_BCLK_SRC_DAC_MOD_CLK);
    // Configure timer/delay clock divider (Page 3, Reg 16)
    // For 12MHz MCLK, divider of 12 gives ~1MHz timer clock for beep generator
    // Per TLV320DAC3100 datasheet Section 7.4.3
    tlv320_config_delay_divider(&audioamp, true, 12);
    // Route DAC to speaker mixer (not headphone)
    tlv320_configure_analog_inputs(&audioamp, TLV320_DAC_ROUTE_MIXER, TLV320_DAC_ROUTE_MIXER, false, false, false, false);
    sleep_ms(50);
    // Power on DAC
    // Enable DAC data path - both channels on, normal routing
    tlv320_set_dac_data_path(&audioamp, true, true, TLV320_DAC_PATH_NORMAL, TLV320_DAC_PATH_NORMAL, TLV320_VOLUME_STEP_2SAMPLE);
    // Unmute DAC channels
    tlv320_set_dac_volume_control(&audioamp, false, false, TLV320_VOL_RIGHT_TO_LEFT);
    // Set DAC digital volume (0dB for left and right channels)
    tlv320_set_channel_volume(&audioamp, false, 0);  // Left channel 0dB
    tlv320_set_channel_volume(&audioamp, true, 0);   // Right channel 0dB
    // Enable speaker amplifier
    tlv320_enable_speaker(&audioamp, true);
    // Configure speaker driver - gain and unmute
    // TLV320_SPK_GAIN_6DB = +6dB gain stage
    tlv320_configure_spk_pga(&audioamp, TLV320_SPK_GAIN_6DB, true);
    // Set speaker analog volume - route enabled, 0dB gain
    tlv320_set_spk_volume(&audioamp, true, 0);
    tlv320_set_bclk_offset(&audioamp, 1);
    // Wait for output drivers to stabilize
    sleep_ms(50);
    audio_amp_set_volume(current_volume);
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
    rf_init();
    printf("initalize audio codec\n");
    audio_codec_init();
    printf("initalize mic\n");
    mic_init(AUDIO_MIC_OVERSAMPLING_RATIO*AUDIO_SAMPLE_RATE);
    printf("initalize onboard flash\n");
    flash_init();
    flash_test(); /* one-shot before UI; do not run inside draw loop */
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
/* map 0-99 to -61 to 0 dB */

static f32 calculate_volume(u8 volume){ return ((f32)volume * 0.619191f) - 61.0f; }

static void audio_beep(u16 frequency_hz, u16 duration_ms, i8 volume_db){

#if !defined(MOCK_RADIO)
    // Sample rate is 8kHz based on our clock divider configuration
    const u32 sample_rate = AUDIO_SAMPLE_RATE;
    // Frequency must be less than sample_rate/4 per datasheet
    if (frequency_hz >= sample_rate / 4) {
        frequency_hz = sample_rate / 4 - 1;
    }
    // Configure the beep tone (sin/cos coefficients and length)
    // This calculates the proper phase increment for the DDS
    if (!tlv320_configure_beep_tone(&audioamp, (f32)frequency_hz, duration_ms, sample_rate)) {
        printf("Failed to configure beep tone\n");
        return;
    }
    // Set beep volume (0dB max, -61dB min)
    // Using same volume for both channels
    tlv320_set_beep_volume(&audioamp, volume_db, volume_db);
    // Start the beep
    tlv320_enable_beep(&audioamp, true);
    // printf("Beep: %dHz, %dms, %ddB\n", frequency_hz, duration_ms, volume_db);

#endif
}

u64 realtime_loop_rate_hz = AUDIO_SAMPLE_RATE;
void ht15_run_realtime_core(void){
    u16 tone_hz = 1000;
    bool8 transmit_tone = false;
    bool8 up_pressed = false;
    bool8 down_pressed = false;
    u32 last_channel_khz = 0;
    // f32 mic_gain_multiplier = .0000001;
    u16 mic_highpass_cutoff_hz = 300;
    u16 mic_lowpass_cutoff_hz = 3000;
    f32 mic_gain_db = 0.0f; /* coarse; leave headroom for close-talk */
    /* Cast to i32 before >> so sign extends (u32>>8 turns negative peaks into huge +vals). */
    f32 mic_highpass_tracker = (f32)(((i32)ht15_i2s_mic_get_one_sample_raw_blocking()) >> 8);
    f32 mic_lowpass_antialias_tracker = mic_highpass_tracker;
    f32 mic_autogain_tracker = 0.0f;   /* AGC envelope; must start at 0 */
    f32 mic_peak_limiter_gain = 1.0f;  /* peak limiter; must start at 1 */
    i32 mic_oversample_buffer[AUDIO_MIC_OVERSAMPLING_RATIO];
    i32 tx_audio_sample = 0;
    /* NBFM audio: CFM soft bits → PCM. 75 µs de-emphasis is HAM FM standard. */
    u16 speaker_highpass_cutoff_hz = 300;   /* CTCSS / DC reject */
    u16 speaker_deemphasis_hz = 2122;       /* τ=75 µs → 1/(2π·75e-6) */
    u16 speaker_lowpass_cutoff_hz = 3400;   /* voice band; keep above deemphasis */
    f32 speaker_highpass_tracker = 0.0f;
    f32 speaker_deemphasis_tracker = 0.0f;
    f32 speaker_lowpass_tracker = 0.0f;
    f32 speaker_limiter_tracker = 0.0f;
    i8 rx_cfm_last = 0;
    u32 rx_cfm_log_div = 0;
    u32 rx_squelch_div = 0;
    bool8 rx_squelch_open = false;
    i16 rx_squelch_rssi_dbm = -128;
    u8 rx_squelch_cs = 0;
    u8 rx_squelch_close_count = 0;
    /* Idle ≈ −95 dBm on this board; close must sit above that or it never drops. */
    const i16 rx_squelch_open_dbm = -88;
    const i16 rx_squelch_close_dbm = -90;
    i32 speaker_oversample_buffer[AUDIO_CODEC_OVERSAMPLING_RATIO];
    i32 rx_audio_sample = 0;
    u64 realtime_cycle_count = 0;
    u64 loop_time_target_us = 1000000/realtime_loop_rate_hz;
    u16 slowest_loop_time_us = 0;
    f32 rolling_average_loop_time_us = 0.0f;
    u64 current_time_us = time_us_64();
    u64 loop_target_end_us = current_time_us + loop_time_target_us;
    while(true){
        //sample encoder and buttons every 1ms
        if((realtime_cycle_count%(realtime_loop_rate_hz/1000)) == 0){
            if(!rfmodule_state.is_keyed){
                selected_channel_khz += encoder_get_difference()*25;
                //up and down buttons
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
                // enforce HAM bands and roll between 2M and 70CM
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
                    mutex_enter_blocking(&rfmodule_mutex);
                    rfmodule_2m70cm_set_frequency(&rfmodule_state, selected_channel_khz*KHZ);
                    rf_reassert_nbfm_voice_path();
                    rfmodule_2m70cm_set_rx(&rfmodule_state, true);
                    mutex_exit(&rfmodule_mutex);
                    last_channel_khz = selected_channel_khz;
                }
            }
        }
        //tx
        if(rfmodule_state.is_keyed){
            // Oversample the mic and convert the 32 bit value to a 24 bit (hardware samples at 24 but packs into 32). This oversampling can cause a block if the PIO FIFO is not already full. TODO DMA will solve this - Ben 07/14/2026
            for(i8 i=0; i<AUDIO_MIC_OVERSAMPLING_RATIO; i++){
                i32 mic_s = ((i32)ht15_i2s_mic_get_one_sample_raw_blocking()) >> 8; /* 24-bit, arithmetic */
                mic_oversample_buffer[i] = audio_toolkit_lowpass_filter_i32(&mic_lowpass_antialias_tracker, mic_s, mic_lowpass_cutoff_hz, realtime_loop_rate_hz*AUDIO_MIC_OVERSAMPLING_RATIO);
            }
            tx_audio_sample = audio_toolkit_oversample_i32(mic_oversample_buffer, AUDIO_MIC_OVERSAMPLING_RATIO); // decimate (well, average) to finish the oversampling
            tx_audio_sample = audio_toolkit_highpass_filter_i32(&mic_highpass_tracker, tx_audio_sample, mic_highpass_cutoff_hz, realtime_loop_rate_hz);
            tx_audio_sample = audio_toolkit_gain_i32(tx_audio_sample, mic_gain_db);
            /*
             * Process ~20 dB below the peak ceiling so FX has headroom:
             * AGC holds average near −34; speech crests then hit the −24 limiter.
             * max makeup must be >0 or quiet mic never reaches the limiter and
             * the final +23 dB still leaves CFM near empty (was the quiet-TX bug).
             */
            tx_audio_sample = audio_toolkit_autogain_i32(&mic_autogain_tracker, tx_audio_sample,
                -38.0f, /* target average — ~10 dB under peak ceiling */
                -60.0f, /* min gain — pull down hard when close */
                56.0f,  /* max makeup when quiet / far */
                0.020f, /* attack */
                0.100f, /* release */
                realtime_loop_rate_hz);
            /* Hold peaks at −24 dBFS, then +23 dB → −1 dBFS into CFM. */
            tx_audio_sample = audio_toolkit_peak_limiter_i32(&mic_peak_limiter_gain, tx_audio_sample,
                -24.0f, /* threshold */
                0.00f, /* attack */
                0.050f, /* release */
                realtime_loop_rate_hz);
            tx_audio_sample = audio_toolkit_gain_i32(tx_audio_sample, 23.0f);
            //add tone to audio to transmit
            if(transmit_tone){
                tx_audio_sample = audio_toolkit_add_i32(tx_audio_sample, audio_toolkit_generate_tone_i32(tone_hz, loop_target_end_us));
            }
            // printf("RF Module Keyed");
            if(mutex_try_enter(&rfmodule_mutex, 0)){
                /*
                 * CFM: f_offset = f_dev * cfm / 64, cfm in [-64,+63].
                 * Linear map: 0 dBFS PCM → ±63. After −24 limiter and +23 dB,
                 * peaks sit at −1 dBFS → cfm ≈ ±56 (1 dB headroom under full
                 * deviation). Do NOT scale −1 dBFS up to ±63 — that burns the
                 * headroom and any overshoot hard-clips (flat-top) in CFM.
                 */
                i32 cfm = (i32)lround(((f64)tx_audio_sample * 63.0) / (f64)INT32_MAX);
                if(cfm > 63) cfm = 63;
                if(cfm < -64) cfm = -64;
                rfmodule_2m70cm_set_tx_data_raw(&rfmodule_state, (u8)(i8)cfm);
                mutex_exit(&rfmodule_mutex);
            }
        } else{ //rx
            /* Squelch ~125 Hz. side1 = monitor (force open). */
            if(++rx_squelch_div >= (u32)(realtime_loop_rate_hz / 125u)){
                rx_squelch_div = 0;
                if(mutex_enter_timeout_ms(&rfmodule_mutex, 2)){
                    f32 rssi_dbm_f = -128.0f;
                    i8 rssi_ok = rfmodule_2m70cm_read_rssi_dbm(&rfmodule_state, &rssi_dbm_f);
                    u8 rssi0 = rfmodule_2m70cm_read_register(&rfmodule_state, CC1200_REG_RSSI0);
                    mutex_exit(&rfmodule_mutex);
                    rx_squelch_cs = (u8)((rssi0 >> 2) & 0x01u);
                    if(rssi_ok == 0){
                        rx_squelch_rssi_dbm = (i16)rssi_dbm_f;
                    }
                    /* RSSI hysteresis only. */
                    bool8 monitor = (key_states[key_side1] != key_state_released);
                    if(monitor){
                        rx_squelch_open = true;
                        rx_squelch_close_count = 0;
                    } else if(rx_squelch_open){
                        if(rx_squelch_rssi_dbm < rx_squelch_close_dbm){
                            if(++rx_squelch_close_count >= 3){ /* ~24 ms at 125 Hz */
                                rx_squelch_open = false;
                                rx_squelch_close_count = 0;
                            }
                        } else {
                            rx_squelch_close_count = 0;
                        }
                    } else if(rx_squelch_rssi_dbm >= rx_squelch_open_dbm){
                        rx_squelch_open = true;
                        rx_squelch_close_count = 0;
                    }
                }
            }
            for(i8 i=0; i<AUDIO_CODEC_OVERSAMPLING_RATIO; i++){
                i8 cfm = rx_cfm_last;
                /* Free-run at symbol rate; CLKEN_CFM on GPIO2 (IOCFG2=29) for later sync. */
                if(mutex_enter_timeout_ms(&rfmodule_mutex, 2)){
                    cfm = rfmodule_2m70cm_get_rx_data_raw(&rfmodule_state);
                    rx_cfm_last = cfm;
                    mutex_exit(&rfmodule_mutex);
                }
                if(rx_squelch_open){
                    /* ±64 soft-bits = ±f_dev. Map ±48 ≈ −6 dBFS; no heavy pre-LPF
                     * (old 0.5/0.5 smear was ~900 Hz and muddied voice). */
                    f32 x = (f32)cfm / 48.0f;
                    if(x > 1.0f) x = 1.0f;
                    if(x < -1.0f) x = -1.0f;
                    rx_audio_sample = (i32)(x * (f32)(INT32_MAX / 2));
                    rx_audio_sample = audio_toolkit_highpass_filter_i32(&speaker_highpass_tracker, rx_audio_sample, speaker_highpass_cutoff_hz, realtime_loop_rate_hz);
                    rx_audio_sample = audio_toolkit_lowpass_filter_i32(&speaker_deemphasis_tracker, rx_audio_sample, speaker_deemphasis_hz, realtime_loop_rate_hz);
                    rx_audio_sample = audio_toolkit_lowpass_filter_i32(&speaker_lowpass_tracker, rx_audio_sample, speaker_lowpass_cutoff_hz, realtime_loop_rate_hz);
                    /* Soft limiter only (max_gain 0 = no makeup with absolute clamp semantics). */
                    rx_audio_sample = audio_toolkit_autogain_i32(&speaker_limiter_tracker, rx_audio_sample, -9.0f, -12.0f, 12.0f, 0.01f, 0.2f, realtime_loop_rate_hz);
                } else {
                    rx_audio_sample = 0;
                    speaker_highpass_tracker = 0.0f;
                    speaker_deemphasis_tracker = 0.0f;
                    speaker_lowpass_tracker = 0.0f;
                    speaker_limiter_tracker = 0.0f;
                }
                ht15_i2s_codec_io_put_one_sample_raw_blocking(rx_audio_sample); //L
                ht15_i2s_codec_io_put_one_sample_raw_blocking(rx_audio_sample); //R
                if(++rx_cfm_log_div >= (u32)(realtime_loop_rate_hz * 5u)){
                    rx_cfm_log_div = 0;
                    printf("RX RSSI=%d dBm cs=%u sq=%u cfm=%d rxBW=%lu\n",
                        (int)rx_squelch_rssi_dbm, (unsigned)rx_squelch_cs, (unsigned)rx_squelch_open,
                        (int)rx_cfm_last, (unsigned long)rfmodule_state.current_rx_chan_bw_hz);
                }
            }
        }
        realtime_cycle_count += 1;
        //control loop timing, track slowest loop time and rolling average for performance monitoring
        current_time_us = time_us_64();
        sleep_us(loop_target_end_us>current_time_us ? loop_target_end_us-current_time_us : 0);
        // if (loop_start_us > slowest_loop_time_us){
        //     slowest_loop_time_us = loop_start_us;
        // }
        // if(realtime_cycle_count%8000 == 0){
        //     printf("realtime avg loop time microseconds: %f\n", rolling_average_loop_time_us);
        // }
        // rolling_average_loop_time_us = (rolling_average_loop_time_us  *0.999f) + ((float)loop_start_us * 0.001f);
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
    mutex_init(&rfmodule_mutex);
    multicore_launch_core1(ht15_run_realtime_core);
    htui_state ui_state;
    u32 settings_button_id = 0;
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
        else */ if(any_key_pressed && !key_states[key_ptt]){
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
                float rssi_dbm_f;
                rfmodule_2m70cm_read_rssi_dbm(&rfmodule_state, &rssi_dbm_f);
                snprintf(rssi_string, sizeof(rssi_string), "%.1f", rssi_dbm_f);
                const char *tx_string = rfmodule_state.is_keyed ? "TX  " : "  RX";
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
        rf_transmit(selected_channel_khz*KHZ, true, 25, key_states[key_ptt] == key_state_pressed);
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
