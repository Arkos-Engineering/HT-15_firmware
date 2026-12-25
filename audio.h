#if !defined(HT15_AUDIO)
#define HT15_AUDIO

#include "definitions.h"

typedef struct {
    tlv320aic3100_t audioamp;
    u8 ptt_debounce;
    u8 headset_conn_debounce;
    f32 input_highpass;
    f32 input_antialias;
    f32 input_level;
    f32 input_peak_gain;
    i32 input_oversample[AUDIO_MIC_OVERSAMPLING_RATIO];
    f32 output_highpass;
    f32 output_deemphasis;
    f32 output_lowpass;
    f32 output_level;
    f32 input_headset_lowpass;
    u64 input_last_us;
    volatile bool8 mic_external;
    volatile bool8 mic_external_request;
    bool8 input_reseed;
} audio_t;

/**
 * @brief Map UI volume 0-99 to TLV320 channel volume in dB.
 *
 * Linear map: 0 -> -61 dB, 99 -> 0 dB.
 *
 * @param volume  UI volume 0-99.
 * @return        Volume in dB for tlv320_set_channel_volume / beep.
 */
static f32 calculate_volume(u8 volume);

/**
 * @brief Play a short beep via the TLV320 DAC beep generator.
 *
 * No-op under MOCK_RADIO. Frequency is clamped below sample_rate/4 per
 * the TLV320 datasheet. Uses AUDIO_SAMPLE_RATE for tone length math.
 *
 * @param frequency_hz  Beep frequency in Hz.
 * @param duration_ms   Beep length in milliseconds.
 * @param volume_db     Beep level in dB (0 max, -61 min); both channels.
 */
static void audio_beep(u16 frequency_hz, u16 duration_ms, i8 volume_db);

/**
 * @brief Read the microphone and return one processed PCM sample.
 *
 * Oversamples, highpasses, then runs gain, AGC, and the peak limiter.
 *
 * @return  Sample in the int32 full-scale range.
 */
static i32 audio_get_sample(void);

/**
 * @brief Filter one PCM sample and write it to both playback channels.
 */
static void audio_play_sample(i32 sample);

#if !defined(MOCK_RADIO)

/**
 * @brief Set left and right TLV320 channel volumes from a UI 0-99 value.
 *
 * Converts via calculate_volume() then applies to both DAC channels.
 *
 * @param volume  UI volume 0-99.
 */
static void audio_amp_set_volume(u8 volume);

/**
 * @brief Stop the amp MCLK output and drive pin_audioamp_masterclock low.
 */
static void audio_stop_system_clock(void);

/**
 * @brief Output XOSC (12 MHz) on pin_audioamp_masterclock as TLV320 MCLK.
 */
static void audio_start_system_clock(void);

/**
 * @brief Hard-reset the TLV320 via pin_audioamp_reset (active-low pulse).
 */
static void audio_amp_reset_hard(void);

/**
 * @brief Load and start the codec I2S PIO program at the given sample rate.
 *
 * Programs I2S_CODEC_PIO / I2S_CODEC_SM with pin_audioamp_sdi as the data
 * pin. Prints success or PIO-memory failure.
 *
 * @param sample_rate  I2S sample rate in Hz (typically AUDIO_SAMPLE_RATE *
 *                     AUDIO_CODEC_OVERSAMPLING_RATIO).
 */
static void audio_codec_I2S_init(u32 sample_rate);

/**
 * @brief True when a headset is attached.
 *
 * Reads pin_headset_conn (active-low).
 *
 * @return  1 if attached, 0 otherwise.
 */
static bool8 audio_get_headset_attached(void);

/**
 * @brief True when the headset PTT button is pressed.
 *
 * Reads pin_headset_ptt (active-low).
 *
 * @return  1 if pressed, 0 otherwise.
 */
static bool8 audio_get_headset_ptt(void);

/**
 * @brief Bring up headset GPIOs, mic and codec I2S, MCLK, and TLV320 for 8 kHz.
 *
 * Resets the amp, inits I2C TLV320, configures PLL/DAC/speaker path, then
 * applies current_volume via audio_amp_set_volume(). Assumes I2C1 is already
 * initialized. Only 8 kHz AUDIO_SAMPLE_RATE is fully supported.
 */
static void audio_init(u8 default_volume);

/**
 * @brief Enable or disable the onboard speaker (class-D) path.
 *
 * Enable routes both DACs into the mixers, powers the class-D amplifier,
 * sets the +6 dB driver gain, and routes the left mixer to the speaker at 0 dB.
 * Disable mutes and powers down the class-D driver and leaves the DAC mixers
 * routed so the headphone path can stay active.
 */
static void audio_set_route_speaker_path(bool8 enable);

/**
 * @brief Enable or disable the headphone path. Only the left driver is used.
 *
 * Enable routes the left DAC into the left mixer, powers HPL as a headphone
 * driver, and leaves HPR powered down. Disable mutes and powers down HPL.
 */
static void audio_set_route_headset_path(bool8 enable);

/**
 * @brief Enable or disable the codec microphone input.
 *
 * The headset jack is AC-coupled to MIC1LM, with MICBIAS on that same node.
 * Enable biases the mic at 2.5 V, routes MIC1LM single-ended into the PGA,
 * powers the ADC, waits until the converter and PGA are ready, then unmutes.
 * Disable mutes the ADC, lets that ramp finish, powers the ADC down, and
 * drops the bias. NADC and MADC stay running.
 */
static void audio_set_route_headset_mic_path(bool8 enable);

/**
 * @brief Select the microphone that audio_get_sample reads.
 *
 * external false selects the onboard microphone. external true selects the
 * headset microphone on the codec ADC and powers that input. false powers
 * the codec microphone input back down.
 */
static void audio_set_mic_source(bool8 external);

/**
 * @brief Apply a pending microphone selection on the core that reads samples.
 *
 * Capture switches to the headset microphone only after that input is ready,
 * and switches back to the onboard microphone before the headset input is
 * powered down.
 */
static void audio_apply_mic_source(void);

#endif /* !defined(MOCK_RADIO) */

#endif /* HT15_AUDIO */

#if defined(HT15_AUDIO_IMPLEMENTATION)
#if !defined(HT15_AUDIO_IMPLEMENTATION_ONCE)
#define HT15_AUDIO_IMPLEMENTATION_ONCE

static f32 calculate_volume(u8 volume){ return ((f32)volume * 0.619191f) - 61.0f; }

#if !defined(MOCK_RADIO)

#include "audio_toolkit.h"
#include "ht15_i2s_mic_in.pio.h"
#include "ht15_i2s_codec_io.pio.h"

audio_t audio_data;

static void audio_amp_reset_hard(void){
    gpio_init(pin_audioamp_reset);
    gpio_set_dir(pin_audioamp_reset, GPIO_OUT);
    gpio_put(pin_audioamp_reset, 0); /* start_reset */
    sleep_us(10);
    gpio_put(pin_audioamp_reset, 1); /* finish_reset */
}

static void audio_start_system_clock(void){
    clock_gpio_init(pin_audioamp_masterclock, CLOCKS_CLK_GPOUT0_CTRL_AUXSRC_VALUE_XOSC_CLKSRC, 1);
}

static void audio_stop_system_clock(void){
    gpio_init(pin_audioamp_masterclock);
    gpio_set_dir(pin_audioamp_masterclock, GPIO_OUT);
    gpio_put(pin_audioamp_masterclock, 0);
}

static void audio_amp_set_volume(u8 volume){
    f32 vol = calculate_volume(volume);
    tlv320_set_channel_volume(&audio_data.audioamp, 0, vol);  /* Left channel */
    tlv320_set_channel_volume(&audio_data.audioamp, 1, vol);   /* Right channel */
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

static void audio_mic_i2s_init(u32 sample_rate){
    /* Mic base pin is BCLK. Codec base pin is DO. The two pinouts differ. */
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

static i32 audio_read_mic(void){
    /* 24-bit sample packed in the top of a 32-bit word. Arithmetic shift keeps the sign. */
    return ((i32)ht15_i2s_mic_get_one_sample_raw_blocking()) >> 8;
}

static void audio_drain_rx(PIO pio, uint sm){
    while(!pio_sm_is_rx_fifo_empty(pio, sm)){
        (void)pio_sm_get(pio, sm);
    }
}

static i32 audio_read_headset_mic(void){
    /* The mono ADC puts the same sample on both I2S slots. Keep one frame aligned. */
    i32 sample = (i32)pio_sm_get_blocking(I2S_CODEC_PIO, I2S_CODEC_SM);
    (void)pio_sm_get_blocking(I2S_CODEC_PIO, I2S_CODEC_SM);
    /* The captured MSB is not the sample sign. Bits 30-0 hold the waveform, and
     * bit 30 carries the sign for levels that fit in 31 bits. */
    sample = (sample & 0x7FFFFFFF) | ((sample & 0x40000000) ? (i32)0x80000000 : 0);
    /* Match the onboard microphone scale, which is a 24-bit value after >> 8. */
    return sample >> 8;
}

static void audio_apply_mic_source(void){
    bool8 want = audio_data.mic_external_request;
    if(want == audio_data.mic_external) return;
    if(want){
        audio_drain_rx(I2S_CODEC_PIO, I2S_CODEC_SM);
    } else {
        audio_drain_rx(I2S_MIC_PIO, I2S_MIC_SM);
    }
    audio_data.input_level = 0.0f;
    audio_data.input_peak_gain = 1.0f;
    audio_data.input_reseed = true;
    audio_data.mic_external = want;
}

static void audio_set_mic_source(bool8 external){
    if(external){
        /* Power and settle the headset input before capture is allowed to use it. */
        audio_set_route_headset_mic_path(true);
        audio_data.mic_external_request = true;
        return;
    }
    /* Leave the headset input powered until capture has switched back. */
    audio_data.mic_external_request = false;
    u32 start = time_us_32();
    while(audio_data.mic_external && (u32)(time_us_32() - start) < 50000u){
        tight_loop_contents();
    }
    audio_set_route_headset_mic_path(false);
}

static bool8 audio_get_headset_attached(void){
    audio_data.headset_conn_debounce = (audio_data.headset_conn_debounce << 1) | (!gpio_get(pin_headset_conn) & 0b00000001);
    return (audio_data.headset_conn_debounce & 0b00000111) == 7;
}

static bool8 audio_get_headset_ptt(void){
    audio_data.ptt_debounce = (audio_data.ptt_debounce << 1) | (!gpio_get(pin_headset_ptt) & 0b00000001);
    return (audio_data.ptt_debounce & 0b00000111) == 7;
}

static void audio_set_route_speaker_path(bool8 enable){
    if(enable){
        /* Both DACs feed the mixers. The class-D amp takes the left mixer. */
        tlv320_configure_analog_inputs(&audio_data.audioamp, TLV320_DAC_ROUTE_MIXER, TLV320_DAC_ROUTE_MIXER, false, false, false, false);
        tlv320_enable_speaker(&audio_data.audioamp, true);
        tlv320_configure_spk_pga(&audio_data.audioamp, TLV320_SPK_GAIN_6DB, true);
        tlv320_set_spk_volume(&audio_data.audioamp, true, 0);
        return;
    }
    tlv320_configure_spk_pga(&audio_data.audioamp, TLV320_SPK_GAIN_6DB, false);
    tlv320_set_spk_volume(&audio_data.audioamp, false, 0);
    tlv320_enable_speaker(&audio_data.audioamp, false);
}

static i32 audio_get_sample(void){
    audio_apply_mic_source();
    u64 now = time_us_64();
    /* An unread FIFO keeps the samples from the moment it filled. Drop those
     * when capture starts again, then take the next live frame. */
    if(audio_data.input_last_us == 0 || (now - audio_data.input_last_us) > 1000u){
        if(audio_data.mic_external){
            audio_drain_rx(I2S_CODEC_PIO, I2S_CODEC_SM);
        } else {
            audio_drain_rx(I2S_MIC_PIO, I2S_MIC_SM);
        }
        audio_data.input_reseed = true;
        audio_data.input_level = 0.0f;
        audio_data.input_peak_gain = 1.0f;
    }
    i32 sample;
    if(audio_data.mic_external){
        /* The codec ADC already delivers one sample per 8 kHz frame. */
        sample = audio_read_headset_mic();
        if(audio_data.input_reseed){
            audio_data.input_headset_lowpass = (f32)sample;
        }
        sample = audio_toolkit_lowpass_filter_i32(&audio_data.input_headset_lowpass, sample, 3000, AUDIO_SAMPLE_RATE);
    } else {
        u32 input_rate = AUDIO_SAMPLE_RATE * AUDIO_MIC_OVERSAMPLING_RATIO;
        for(i8 i = 0; i < AUDIO_MIC_OVERSAMPLING_RATIO; i++){
            i32 mic_s = audio_read_mic();
            if(audio_data.input_reseed && i == 0){
                audio_data.input_antialias = (f32)mic_s;
            }
            audio_data.input_oversample[i] = audio_toolkit_lowpass_filter_i32(&audio_data.input_antialias, mic_s, 3000, input_rate);
        }
        sample = audio_toolkit_oversample_i32(audio_data.input_oversample, AUDIO_MIC_OVERSAMPLING_RATIO);
    }
    if(audio_data.input_reseed){
        audio_data.input_highpass = (f32)sample;
        audio_data.input_reseed = false;
    }
    sample = audio_toolkit_highpass_filter_i32(&audio_data.input_highpass, sample, 300, AUDIO_SAMPLE_RATE);
    sample = audio_toolkit_gain_i32(sample, 0.0f);
    /*
     * Process ~20 dB below the peak ceiling so the chain has headroom:
     * AGC holds average near −34; speech crests then hit the −24 limiter.
     * max makeup must be >0 or a quiet mic never reaches the limiter and
     * the final +23 dB still leaves the sample near empty.
     */
    sample = audio_toolkit_autogain_i32(&audio_data.input_level, sample,
        -38.0f, /* target average — ~10 dB under peak ceiling */
        -60.0f, /* min gain — pull down hard when close */
        56.0f,  /* max makeup when quiet / far */
        0.020f, /* attack */
        0.100f, /* release */
        AUDIO_SAMPLE_RATE);
    /* Hold peaks at −24 dBFS, then +23 dB → −1 dBFS. */
    sample = audio_toolkit_peak_limiter_i32(&audio_data.input_peak_gain, sample,
        -24.0f, /* threshold */
        0.00f,  /* attack */
        0.050f, /* release */
        AUDIO_SAMPLE_RATE);
    sample = audio_toolkit_gain_i32(sample, 23.0f);
    audio_data.input_last_us = time_us_64();
    return sample;
}

static void audio_play_sample(i32 sample){
    /* 300 Hz highpass, 75 µs deemphasis (2122 Hz), then a 3400 Hz voice lowpass. */
    sample = audio_toolkit_highpass_filter_i32(&audio_data.output_highpass, sample, 300, AUDIO_SAMPLE_RATE);
    sample = audio_toolkit_lowpass_filter_i32(&audio_data.output_deemphasis, sample, 2122, AUDIO_SAMPLE_RATE);
    sample = audio_toolkit_lowpass_filter_i32(&audio_data.output_lowpass, sample, 3400, AUDIO_SAMPLE_RATE);
    sample = audio_toolkit_autogain_i32(&audio_data.output_level, sample, -9.0f, -12.0f, 12.0f, 0.01f, 0.2f, AUDIO_SAMPLE_RATE);
    /* The radio's sample clock and the codec's drift apart. When the codec is about to run dry, play this
     * sample twice. Otherwise the codec plays a zero, which clicks. */
    if(pio_sm_is_tx_fifo_empty(I2S_CODEC_PIO, I2S_CODEC_SM)){
        ht15_i2s_codec_io_put_one_sample_raw_blocking(sample); //L
        ht15_i2s_codec_io_put_one_sample_raw_blocking(sample); //R
    }
    ht15_i2s_codec_io_put_one_sample_raw_blocking(sample); //L
    ht15_i2s_codec_io_put_one_sample_raw_blocking(sample); //R
}

static void audio_set_route_headset_path(bool8 enable){
    if(enable){
        /* Left channel only. HPR is not connected on this board. */
        tlv320_configure_analog_inputs(&audio_data.audioamp, TLV320_DAC_ROUTE_MIXER, TLV320_DAC_ROUTE_NONE, false, false, false, false);
        tlv320_headphone_lineout(&audio_data.audioamp, false, false);
        tlv320_configure_headphone_driver(&audio_data.audioamp, true, false, TLV320_HP_COMMON_1_35V, false);
        tlv320_configure_hpl_pga(&audio_data.audioamp, 9, true);
        tlv320_set_hpl_volume(&audio_data.audioamp, true, 0);
        tlv320_configure_hpr_pga(&audio_data.audioamp, 9, false);
        tlv320_set_hpr_volume(&audio_data.audioamp, false, 0);
        return;
    }
    tlv320_configure_hpl_pga(&audio_data.audioamp, 0, false);
    tlv320_set_hpl_volume(&audio_data.audioamp, false, 0);
    tlv320_configure_headphone_driver(&audio_data.audioamp, false, false, TLV320_HP_COMMON_1_35V, false);
}

/* Fixed headset PGA. 0 dB is the starting gain until a level measurement sets it. */
#define AUDIO_HEADSET_MIC_PGA_DB 0.0f

static void audio_wait_adc_ready(bool8 powered_want){
    u32 start = time_us_32();
    while((u32)(time_us_32() - start) < 20000u){
        bool powered = false;
        bool applied = false;
        if(!tlv320_adc_powered(&audio_data.audioamp, &powered)) {
            sleep_us(200);
            continue;
        }
        if(powered_want){
            (void)tlv320_mic_pga_gain_applied(&audio_data.audioamp, &applied);
            if(powered && applied) return;
        } else if(!powered){
            return;
        }
        sleep_us(200);
    }
}

static void audio_set_route_headset_mic_path(bool8 enable){
    if(enable){
        tlv320_config_micbias(&audio_data.audioamp, false, true, TLV320_MICBIAS_2_5V);
        /* MIC1LP and MIC1RP are open on this board. Hold them at common mode. */
        tlv320_set_input_common_mode(&audio_data.audioamp, true, true, false);
        /* MIC1LM on the P terminal, common mode on the M terminal, both at 20 kΩ. */
        tlv320_set_mic_pga_p(&audio_data.audioamp, TLV320_MIC_IN_OFF, TLV320_MIC_IN_OFF, TLV320_MIC_IN_20K);
        tlv320_set_mic_pga_m(&audio_data.audioamp, TLV320_MIC_IN_20K, TLV320_MIC_IN_OFF);
        tlv320_configure_mic_pga(&audio_data.audioamp, AUDIO_HEADSET_MIC_PGA_DB, true);
        tlv320_set_adc_agc(&audio_data.audioamp, false);
        tlv320_set_adc_coarse_volume(&audio_data.audioamp, 0.0f);
        tlv320_set_adc_fine_volume(&audio_data.audioamp, true, 0);
        tlv320_power_adc(&audio_data.audioamp, true);
        /* Bias reaches the jack through R46. Wait for the electret, ADC, and PGA. */
        sleep_ms(5);
        audio_wait_adc_ready(true);
        tlv320_set_adc_fine_volume(&audio_data.audioamp, false, 0);
        return;
    }
    tlv320_set_adc_fine_volume(&audio_data.audioamp, true, 0);
    sleep_ms(2);
    tlv320_configure_mic_pga(&audio_data.audioamp, AUDIO_HEADSET_MIC_PGA_DB, false);
    tlv320_power_adc(&audio_data.audioamp, false);
    audio_wait_adc_ready(false);
    tlv320_set_mic_pga_p(&audio_data.audioamp, TLV320_MIC_IN_OFF, TLV320_MIC_IN_OFF, TLV320_MIC_IN_OFF);
    tlv320_set_mic_pga_m(&audio_data.audioamp, TLV320_MIC_IN_OFF, TLV320_MIC_IN_OFF);
    tlv320_set_input_common_mode(&audio_data.audioamp, true, true, true);
    tlv320_config_micbias(&audio_data.audioamp, false, false, TLV320_MICBIAS_OFF);
}

static void audio_init(u8 default_volume){
    //init headset GPIO
    gpio_set_dir(pin_headset_conn, GPIO_IN);
    gpio_set_dir(pin_headset_ptt, GPIO_IN);
    gpio_init(pin_headset_conn);
    gpio_init(pin_headset_ptt);
    // init I2S PIO block
    audio_codec_I2S_init(AUDIO_SAMPLE_RATE*AUDIO_CODEC_OVERSAMPLING_RATIO);
    audio_amp_reset_hard();
    // Initialize TLV320AIC3100 audio amplifier over I2C and init audio_config->audioamp
    tlv320_init(&audio_data.audioamp, i2c1, audioamp_i2c_address);
    audio_start_system_clock();
    // Set DAC processing block (PRB_P25 supports beep generator)
    tlv320_set_dac_processing_block(&audio_data.audioamp, 25);
    // Set PLL clock input to MCLK (12MHz from RP2350)
    tlv320_set_pll_clock_input(&audio_data.audioamp, TLV320AIC3100_PLL_CLKIN_BCLK);
    sleep_ms(10);
    // Set codec clock input to PLL (12MHz from RP2350)
    tlv320_set_codec_clock_input(&audio_data.audioamp, TLV320AIC3100_CODEC_CLKIN_PLL);
    if(AUDIO_SAMPLE_RATE != 8*KHZ){
        printf("Sample rates other than 8KHZ are currently not supported by the audio codec. Defaulting to 8KHZ. Some things may not work as expected");
    }
    // Set clock dividers for 8kHz sample rate
    tlv320_set_ndac(&audio_data.audioamp, true, 12);
    tlv320_set_mdac(&audio_data.audioamp, true, 8);
    tlv320_set_dosr(&audio_data.audioamp, 128);
    tlv320_set_nadc(&audio_data.audioamp, true, 12);
    tlv320_set_madc(&audio_data.audioamp, true, 8);
    tlv320_set_aosr(&audio_data.audioamp, 128);
    //PLL_CLK = CLK_IN * (R*(J+(D/10000)))/P
    tlv320_set_pll_values(&audio_data.audioamp, 1, 16, 12, 0); // Set PLL to 98.304MHz
    tlv320_power_pll(&audio_data.audioamp, true);
    // tlv320_set_codec_clock_input(&audio_data.audioamp, TLV320AIC3100_CODEC_CLKIN_BCLK);
    // if(AUDIO_SAMPLE_RATE != 8*KHZ){
    //      printf("Sample rates other than 8KHZ are currently not supported by the audio codec. Defaulting to 8KHZ. Some things may not work as expected");
    // }
    // tlv320_set_ndac(&audio_data.audioamp, true, 1);
    // tlv320_set_mdac(&audio_data.audioamp, true, 1);
    // tlv320_set_dosr(&audio_data.audioamp, 64);
    // Configure codec interface - I2S, 32-bit, codec is slave
    // IMPORTANT: Must be set BEFORE configuring BCLK dividers per datasheet power-up sequence
    tlv320_set_codec_interface(&audio_data.audioamp, TLV320AIC3100_FORMAT_I2S, TLV320AIC3100_DATA_LEN_32, false, false);
    // Configure BCLK generation:
    // tlv320_set_bclk_n(&audio_data.audioamp, true, 1);  // Enable BCLK divider with N=1
    // Configure BCLK output behavior (Page 1, Reg 0x1D):
    // - invert_bclk=false: normal polarity
    // - active_when_powered_down=true: keep BCLK running
    // - source=DAC_MOD_CLK: derive from DAC_MOD_CLK (2MHz) for cleaner division
    // tlv320_set_bclk_config(&audio_data.audioamp, false, false, TLV320AIC3100_BCLK_SRC_DAC_MOD_CLK);
    // Configure timer/delay clock divider (Page 3, Reg 16)
    // For 12MHz MCLK, divider of 12 gives ~1MHz timer clock for beep generator
    // Per TLV320AIC3100 datasheet Section 7.4.3
    tlv320_config_delay_divider(&audio_data.audioamp, true, 12);
    // Power on DAC
    // Enable DAC data path - both channels on, normal routing
    tlv320_set_dac_data_path(&audio_data.audioamp, true, true, TLV320_DAC_PATH_NORMAL, TLV320_DAC_PATH_NORMAL, TLV320_VOLUME_STEP_2SAMPLE);
    // Unmute DAC channels
    tlv320_set_dac_volume_control(&audio_data.audioamp, false, false, TLV320_VOL_RIGHT_TO_LEFT);
    // Set DAC digital volume (0dB for left and right channels)
    tlv320_set_channel_volume(&audio_data.audioamp, false, 0);  // Left channel 0dB
    tlv320_set_channel_volume(&audio_data.audioamp, true, 0);   // Right channel 0dB
    audio_set_route_speaker_path(true);
    audio_set_route_headset_path(false);
    /* Keep VOL/MICDET from driving DAC volume. The pin shares the mic node through R52. */
    tlv320_config_vol_adc(&audio_data.audioamp, false, false, TLV320_VOL_HYST_NONE, TLV320_VOL_RATE_15_625HZ);
    audio_data.mic_external = false;
    audio_data.mic_external_request = false;
    audio_data.input_reseed = true;
    audio_set_route_headset_mic_path(false);
    tlv320_set_bclk_offset(&audio_data.audioamp, 1);
    // Wait for output drivers to stabilize
    sleep_ms(50);
    audio_amp_set_volume(default_volume);
    audio_mic_i2s_init(AUDIO_SAMPLE_RATE * AUDIO_MIC_OVERSAMPLING_RATIO);
    /* Peak limiter gain must start at 1. AGC and the highpass seed from one mic sample. */
    audio_data.input_peak_gain = 1.0f;
    i32 seed = audio_read_mic();
    audio_data.input_highpass = (f32)seed;
    audio_data.input_antialias = (f32)seed;
}

#else

static i32 audio_get_sample(void){
    return 0;
}

static void audio_play_sample(i32 sample){
    (void)sample;
}

#endif /* !defined(MOCK_RADIO) */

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
    if (!tlv320_configure_beep_tone(&audio_data.audioamp, (f32)frequency_hz, duration_ms, sample_rate)) {
        printf("Failed to configure beep tone\n");
        return;
    }
    // Set beep volume (0dB max, -61dB min)
    // Using same volume for both channels
    tlv320_set_beep_volume(&audio_data.audioamp, volume_db, volume_db);
    // Start the beep
    tlv320_enable_beep(&audio_data.audioamp, true);
    // printf("Beep: %dHz, %dms, %ddB\n", frequency_hz, duration_ms, volume_db);

#else
    (void)frequency_hz;
    (void)duration_ms;
    (void)volume_db;
#endif
}

#endif /* HT15_AUDIO_IMPLEMENTATION_ONCE */
#endif /* HT15_AUDIO_IMPLEMENTATION */
