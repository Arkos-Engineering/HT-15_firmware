#if !defined(RFMODULE_2M70CM_H)
#define RFMODULE_2M70CM_H
#include "definitions.h"

#ifdef __cplusplus
extern "C" {
#endif


typedef enum {
    STATE_IDLE = 0,
    STATE_RX = 1,
    STATE_TX = 2,
    STATE_FSTXON = 3,
    STATE_CALIBRATE = 4,
    STATE_SETTLING = 5,
    STATE_RXFIFO_OVERFLOW = 6,
    STATE_TXFIFO_UNDERFLOW = 7
} cc1200_state_t;

typedef enum {
    RFMODULE_ERROR_SUCCESS,
    RFMODULE_MISSING_MODULE,
    RFMODULE_ERROR_INVALID_PARAM,
    RFMODULE_ERROR_UNSUPPORTED,
    RFMODULE_ERROR_UNIMPLEMENTED,
    RFMODULE_ERROR_INIT_FAILED
} rfmodule_error_code_t;

typedef enum {
    RFMODULE_2M70CM_POWER_MODE_OFF = 0,
    RFMODULE_2M70CM_POWER_MODE_ON = 1,
    RFMODULE_2M70CM_POWER_MODE_RX_ONLY = 2,
} rfmodule_power_mode_t;

typedef enum {
    RFMODULE_MODULATION_NONE,
    RFMODULE_MODULATION_FM,
    RFMODULE_MODULATION_CW,
    RFMODULE_MODULATION_AM,
    RFMODULE_MODULATION_2GFSK,
    RFMODULE_MODULATION_2GMSK,
    RFMODULE_MODULATION_4GFSK,
    RFMODULE_MODULATION_4GMSK,
    RFMODULE_MODULATION_LORA
} rfmodule_modulation_t;

typedef struct {
    spi_inst_t *spi_port;             /**< SPI port: spi0 or spi1 */
    u8 spi_pin_mosi;             /**< MOSI pin */
    u8 spi_pin_miso;             /**< MISO pin */
    u8 spi_pin_sck;              /**< SCK pin */
    u8 spi_pin_cs;               /**< CS pin */
    u32 spi_baudrate;        /**< SPI clock frequency in Hz */
    bool8 spi_shared;        /**< Whether the SPI bus is shared with other devices (e.g. display). if true, the SPI bus is expected to be initalized before use and will not be initialized by the RF module */

    i2c_inst_t *i2c_port;         /**< I2C port: i2c0 or i2c1 */
    u8 i2c_pin_sda;             /**< I2C SDA pin */
    u8 i2c_pin_scl;             /**< I2C SCL pin */
    u32 i2c_baudrate;        /**< I2C clock frequency in Hz */
    bool8 i2c_shared;       /**< Whether the I2C pins are shared with other devices (e.g. audio amp) if true, the I2C bus is expected to be initalized before use and will not be initialized by the RF module */
    
    u8 pin_gpio0;           
    u8 pin_gpio1;
    u8 pin_gpio2;
    u8 pin_gpio3;
} rfmodule_2m70cm_config_t;

typedef struct {
    rfmodule_2m70cm_config_t config;
    cc1200_state_t state_status_byte; //cached copy of state byte read from CC1200, updated by sending commands or load_status_byte()
    bool8 chip_ready; //cached copy of ready bit from CC1200 Chip Status Byte. 0 if chip is ready, 1 if power and crystal are still stabalizing. update by sending commands or load_status_byte()
    bool8 is_keyed;
    rfmodule_modulation_t current_modulation;
    rfmodule_power_mode_t current_power_mode;
    u32 current_frequency;
    u32 current_bw;              /* last FM channel BW from set_bw() (reported) */
    u32 current_rx_chan_bw_hz;   /* actual RX/RSSI channel filter BW in CHAN_BW */
    i8 rssi_offset_db;           /* software RSSI offset; AGC_GAIN_ADJUST stays 0; ~-99 narrow / ~-81 wide */
    float current_symbol_rate;
} rfmodule_2m70cm_state_t;

typedef enum {
    CC1200_CMD_SRES = 0x30, /* Reset chip. */
    CC1200_CMD_SFSTXON,/* Enable and calibrate frequency synthesizer (if MCSM0.FS_AUTOCAL=1). */
    CC1200_CMD_SXOFF, /* Turn off crystal oscillator. */
    CC1200_CMD_SCAL, /* Calibrate frequency synthesizer and turn it off. */
    CC1200_CMD_SRX, /* Enable RX. Perform calibration first if coming from */
    CC1200_CMD_STX, /* Enable TX. Perform calibration first if coming from */
    CC1200_CMD_SIDLE, /* Exit RX / TX, turn off frequency synthesizer and exit Wake-On-Radio mode if applicable. */
    CC1200_CMD_SAFC, /* Perform AFC adjustment of the frequency synthesizer */
    CC1200_CMD_SWOR, /* Start automatic RX polling sequence (Wake-on-Radio) */
    CC1200_CMD_SPWD, /* Enter power down mode when CSn goes high. */
    CC1200_CMD_SFRX, /* Flush the RX FIFO buffer. Only issue SFRX in IDLE or RXFIFO_OVERFLOW states. */
    CC1200_CMD_SFTX, /* Flush the TX FIFO buffer. Only issue SFTX in IDLE or TXFIFO_UNDERFLOW states. */
    CC1200_CMD_SWORRST, /* Reset real time clock. Only issue SWORRST in IDLE state. */
    CC1200_CMD_SNOP /* No operation. May be used to get access to the chip status byte. */
}rfmodule_2m70cm_cmd_strobe_t;

// CC1200 register addresses. This is AI generated. Verify against datasheet if any issues arise
typedef enum {
    /* normal register space */
    CC1200_REG_IOCFG3           = 0x0000,
    CC1200_REG_IOCFG2           = 0x0001,
    CC1200_REG_IOCFG1           = 0x0002,
    CC1200_REG_IOCFG0           = 0x0003,
    CC1200_REG_SYNC3            = 0x0004,
    CC1200_REG_SYNC2            = 0x0005,
    CC1200_REG_SYNC1            = 0x0006,
    CC1200_REG_SYNC0            = 0x0007,
    CC1200_REG_SYNC_CFG1        = 0x0008,
    CC1200_REG_SYNC_CFG0        = 0x0009,
    CC1200_REG_DEVIATION_M      = 0x000A,
    CC1200_REG_MODCFG_DEV_E     = 0x000B,
    CC1200_REG_DCFILT_CFG       = 0x000C,
    CC1200_REG_PREAMBLE_CFG1    = 0x000D,
    CC1200_REG_PREAMBLE_CFG0    = 0x000E,
    CC1200_REG_IQIC             = 0x000F,
    CC1200_REG_CHAN_BW          = 0x0010,
    CC1200_REG_MDMCFG1          = 0x0011,
    CC1200_REG_MDMCFG0          = 0x0012,
    CC1200_REG_SYMBOL_RATE2     = 0x0013,
    CC1200_REG_SYMBOL_RATE1     = 0x0014,
    CC1200_REG_SYMBOL_RATE0     = 0x0015,
    CC1200_REG_AGC_REF          = 0x0016,
    CC1200_REG_AGC_CS_THR       = 0x0017,
    CC1200_REG_AGC_GAIN_ADJUST  = 0x0018,
    CC1200_REG_AGC_CFG3         = 0x0019,
    CC1200_REG_AGC_CFG2         = 0x001A,
    CC1200_REG_AGC_CFG1         = 0x001B,
    CC1200_REG_AGC_CFG0         = 0x001C,
    CC1200_REG_FIFO_CFG         = 0x001D,
    CC1200_REG_DEV_ADDR         = 0x001E,
    CC1200_REG_SETTLING_CFG     = 0x001F,
    CC1200_REG_FS_CFG           = 0x0020,
    CC1200_REG_WOR_CFG1         = 0x0021,
    CC1200_REG_WOR_CFG0         = 0x0022,
    CC1200_REG_WOR_EVENT0_MSB   = 0x0023,
    CC1200_REG_WOR_EVENT0_LSB   = 0x0024,
    CC1200_REG_RXDCM_TIME       = 0x0025,
    CC1200_REG_PKT_CFG2         = 0x0026,
    CC1200_REG_PKT_CFG1         = 0x0027,
    CC1200_REG_PKT_CFG0         = 0x0028,
    CC1200_REG_RFEND_CFG1       = 0x0029,
    CC1200_REG_RFEND_CFG0       = 0x002A,
    CC1200_REG_PA_CFG1          = 0x002B,
    CC1200_REG_PA_CFG0          = 0x002C,
    CC1200_REG_ASK_CFG          = 0x002D,
    CC1200_REG_PKT_LEN          = 0x002E,

    /* extended register space */
    CC1200_REG_IF_MIX_CFG       = 0x2F00,
    CC1200_REG_FREQOFF_CFG      = 0x2F01,
    CC1200_REG_TOC_CFG          = 0x2F02,
    CC1200_REG_MARC_SPARE       = 0x2F03,
    CC1200_REG_ECG_CFG          = 0x2F04,
    CC1200_REG_MDMCFG2          = 0x2F05,
    CC1200_REG_EXT_CTRL         = 0x2F06,
    CC1200_REG_RCCAL_FINE       = 0x2F07,
    CC1200_REG_RCCAL_COARSE     = 0x2F08,
    CC1200_REG_RCCAL_OFFSET     = 0x2F09,
    CC1200_REG_FREQOFF1         = 0x2F0A,
    CC1200_REG_FREQOFF0         = 0x2F0B,
    CC1200_REG_FREQ2            = 0x2F0C,
    CC1200_REG_FREQ1            = 0x2F0D,
    CC1200_REG_FREQ0            = 0x2F0E,
    CC1200_REG_IF_ADC2          = 0x2F0F,
    CC1200_REG_IF_ADC1          = 0x2F10,
    CC1200_REG_IF_ADC0          = 0x2F11,
    CC1200_REG_FS_DIG1          = 0x2F12,
    CC1200_REG_FS_DIG0          = 0x2F13,
    CC1200_REG_FS_CAL3          = 0x2F14,
    CC1200_REG_FS_CAL2          = 0x2F15,
    CC1200_REG_FS_CAL1          = 0x2F16,
    CC1200_REG_FS_CAL0          = 0x2F17,
    CC1200_REG_FS_CHP           = 0x2F18,
    CC1200_REG_FS_DIVTWO        = 0x2F19,
    CC1200_REG_FS_DSM1          = 0x2F1A,
    CC1200_REG_FS_DSM0          = 0x2F1B,
    CC1200_REG_FS_DVC1          = 0x2F1C,
    CC1200_REG_FS_DVC0          = 0x2F1D,
    CC1200_REG_FS_LBI           = 0x2F1E,
    CC1200_REG_FS_PFD           = 0x2F1F,
    CC1200_REG_FS_PRE           = 0x2F20,
    CC1200_REG_FS_REG_DIV_CML   = 0x2F21,
    CC1200_REG_FS_SPARE         = 0x2F22,
    CC1200_REG_FS_VCO4          = 0x2F23,
    CC1200_REG_FS_VCO3          = 0x2F24,
    CC1200_REG_FS_VCO2          = 0x2F25,
    CC1200_REG_FS_VCO1          = 0x2F26,
    CC1200_REG_FS_VCO0          = 0x2F27,
    CC1200_REG_GBIAS6           = 0x2F28,
    CC1200_REG_GBIAS5           = 0x2F29,
    CC1200_REG_GBIAS4           = 0x2F2A,
    CC1200_REG_GBIAS3           = 0x2F2B,
    CC1200_REG_GBIAS2           = 0x2F2C,
    CC1200_REG_GBIAS1           = 0x2F2D,
    CC1200_REG_GBIAS0           = 0x2F2E,
    CC1200_REG_IFAMP            = 0x2F2F,
    CC1200_REG_LNA              = 0x2F30,
    CC1200_REG_RXMIX            = 0x2F31,
    CC1200_REG_XOSC5            = 0x2F32,
    CC1200_REG_XOSC4            = 0x2F33,
    CC1200_REG_XOSC3            = 0x2F34,
    CC1200_REG_XOSC2            = 0x2F35,
    CC1200_REG_XOSC1            = 0x2F36,
    CC1200_REG_XOSC0            = 0x2F37,
    CC1200_REG_ANALOG_SPARE     = 0x2F38,
    CC1200_REG_PA_CFG3          = 0x2F39,
    CC1200_REG_WOR_TIME1        = 0x2F64,
    CC1200_REG_WOR_TIME0        = 0x2F65,
    CC1200_REG_WOR_CAPTURE1     = 0x2F66,
    CC1200_REG_WOR_CAPTURE0     = 0x2F67,
    CC1200_REG_BIST             = 0x2F68,
    CC1200_REG_DCFILTOFFSET_I1  = 0x2F69,
    CC1200_REG_DCFILTOFFSET_I0  = 0x2F6A,
    CC1200_REG_DCFILTOFFSET_Q1  = 0x2F6B,
    CC1200_REG_DCFILTOFFSET_Q0  = 0x2F6C,
    CC1200_REG_IQIE_I1          = 0x2F6D,
    CC1200_REG_IQIE_I0          = 0x2F6E,
    CC1200_REG_IQIE_Q1          = 0x2F6F,
    CC1200_REG_IQIE_Q0          = 0x2F70,
    CC1200_REG_RSSI1            = 0x2F71,
    CC1200_REG_RSSI0            = 0x2F72,
    CC1200_REG_MARCSTATE        = 0x2F73,
    CC1200_REG_LQI_VAL          = 0x2F74,
    CC1200_REG_PQT_SYNC_ERR     = 0x2F75,
    CC1200_REG_DEM_STATUS       = 0x2F76,
    CC1200_REG_FREQOFF_EST1     = 0x2F77,
    CC1200_REG_FREQOFF_EST0     = 0x2F78,
    CC1200_REG_AGC_GAIN3        = 0x2F79,
    CC1200_REG_AGC_GAIN2        = 0x2F7A,
    CC1200_REG_AGC_GAIN1        = 0x2F7B,
    CC1200_REG_AGC_GAIN0        = 0x2F7C,
    CC1200_REG_CFM_RX_DATA_OUT  = 0x2F7D,
    CC1200_REG_CFM_TX_DATA_IN   = 0x2F7E,
    CC1200_REG_ASK_SOFT_RX_DATA = 0x2F7F,
    CC1200_REG_RNDGEN           = 0x2F80,
    CC1200_REG_MAGN2            = 0x2F81,
    CC1200_REG_MAGN1            = 0x2F82,
    CC1200_REG_MAGN0            = 0x2F83,
    CC1200_REG_ANG1             = 0x2F84,
    CC1200_REG_ANG0             = 0x2F85,
    CC1200_REG_CHFILT_I2        = 0x2F86,
    CC1200_REG_CHFILT_I1        = 0x2F87,
    CC1200_REG_CHFILT_I0        = 0x2F88,
    CC1200_REG_CHFILT_Q2        = 0x2F89,
    CC1200_REG_CHFILT_Q1        = 0x2F8A,
    CC1200_REG_CHFILT_Q0        = 0x2F8B,
    CC1200_REG_GPIO_STATUS      = 0x2F8C,
    CC1200_REG_FSCAL_CTRL       = 0x2F8D,
    CC1200_REG_PHASE_ADJUST     = 0x2F8E,
    CC1200_REG_PARTNUMBER       = 0x2F8F,
    CC1200_REG_PARTVERSION      = 0x2F90,
    CC1200_REG_SERIAL_STATUS    = 0x2F91,
    CC1200_REG_MODEM_STATUS1    = 0x2F92,
    CC1200_REG_MODEM_STATUS0    = 0x2F93,
    CC1200_REG_MARC_STATUS1     = 0x2F94,
    CC1200_REG_MARC_STATUS0     = 0x2F95,
    CC1200_REG_PA_IFAMP_TEST    = 0x2F96,
    CC1200_REG_FSRF_TEST        = 0x2F97,
    CC1200_REG_PRE_TEST         = 0x2F98,
    CC1200_REG_PRE_OVR          = 0x2F99,
    CC1200_REG_ADC_TEST         = 0x2F9A,
    CC1200_REG_DVC_TEST         = 0x2F9B,
    CC1200_REG_ATEST            = 0x2F9C,
    CC1200_REG_ATEST_LVDS       = 0x2F9D,
    CC1200_REG_ATEST_MODE       = 0x2F9E,
    CC1200_REG_XOSC_TEST1       = 0x2F9F,
    CC1200_REG_XOSC_TEST0       = 0x2FA0,
    CC1200_REG_AES              = 0x2FA1,
    CC1200_REG_MDM_TEST         = 0x2FA2,
    CC1200_REG_RXFIRST          = 0x2FD2,
    CC1200_REG_TXFIRST          = 0x2FD3,
    CC1200_REG_RXLAST           = 0x2FD4,
    CC1200_REG_TXLAST           = 0x2FD5,
    CC1200_REG_NUM_TXBYTES      = 0x2FD6,
    CC1200_REG_NUM_RXBYTES      = 0x2FD7,
    CC1200_REG_FIFO_NUM_TXBYTES = 0x2FD8,
    CC1200_REG_FIFO_NUM_RXBYTES = 0x2FD9,
    CC1200_REG_RXFIFO_PRE_BUF   = 0x2FDA,
    CC1200_REG_AES_KEY0         = 0x2FE0,
    CC1200_REG_AES_KEY1         = 0x2FE1,
    CC1200_REG_AES_KEY2         = 0x2FE2,
    CC1200_REG_AES_KEY3         = 0x2FE3,
    CC1200_REG_AES_KEY4         = 0x2FE4,
    CC1200_REG_AES_KEY5         = 0x2FE5,
    CC1200_REG_AES_KEY6         = 0x2FE6,
    CC1200_REG_AES_KEY7         = 0x2FE7,
    CC1200_REG_AES_KEY8         = 0x2FE8,
    CC1200_REG_AES_KEY9         = 0x2FE9,
    CC1200_REG_AES_KEY10        = 0x2FEA,
    CC1200_REG_AES_KEY11        = 0x2FEB,
    CC1200_REG_AES_KEY12        = 0x2FEC,
    CC1200_REG_AES_KEY13        = 0x2FED,
    CC1200_REG_AES_KEY14        = 0x2FEE,
    CC1200_REG_AES_KEY15        = 0x2FEF,
    CC1200_REG_AES_BUFFER0      = 0x2FF0,
    CC1200_REG_AES_BUFFER1      = 0x2FF1,
    CC1200_REG_AES_BUFFER2      = 0x2FF2,
    CC1200_REG_AES_BUFFER3      = 0x2FF3,
    CC1200_REG_AES_BUFFER4      = 0x2FF4,
    CC1200_REG_AES_BUFFER5      = 0x2FF5,
    CC1200_REG_AES_BUFFER6      = 0x2FF6,
    CC1200_REG_AES_BUFFER7      = 0x2FF7,
    CC1200_REG_AES_BUFFER8      = 0x2FF8,
    CC1200_REG_AES_BUFFER9      = 0x2FF9,
    CC1200_REG_AES_BUFFER10     = 0x2FFA,
    CC1200_REG_AES_BUFFER11     = 0x2FFB,
    CC1200_REG_AES_BUFFER12     = 0x2FFC,
    CC1200_REG_AES_BUFFER13     = 0x2FFD,
    CC1200_REG_AES_BUFFER14     = 0x2FFE,
    CC1200_REG_AES_BUFFER15     = 0x2FFF
} cc1200_reg_t;


u8 rfmodule_2m70cm_write_cmd(rfmodule_2m70cm_state_t *dev, rfmodule_2m70cm_cmd_strobe_t addr);
u8 rfmodule_2m70cm_write_register(rfmodule_2m70cm_state_t *dev, u16 addr, u8 value);
u8 rfmodule_2m70cm_read_register(rfmodule_2m70cm_state_t *dev, u16 addr);
i8 rfmodule_2m70cm_init(rfmodule_2m70cm_state_t *dev);
i8 rfmodule_2m70cm_hw_reset(rfmodule_2m70cm_state_t *dev);
i8 rfmodule_2m70cm_set_power_mode(rfmodule_2m70cm_state_t *dev, rfmodule_power_mode_t mode);
rfmodule_error_code_t rfmodule_2m70cm_set_modulation(rfmodule_2m70cm_state_t *dev, rfmodule_modulation_t modulation);
float rfmodule_2m70cm_set_symbol_rate_sps(rfmodule_2m70cm_state_t *dev, float rate_sps);
u8 rfmodule_2m70cm_set_upsampler(rfmodule_2m70cm_state_t *dev, u8 factor);
bool8 rfmodule_2m70cm_set_frequency(rfmodule_2m70cm_state_t *dev, u32 frequency_hz);
u32 rfmodule_2m70cm_set_bw(rfmodule_2m70cm_state_t *dev, u32 bandwidth_hz);
/* Program CC1200 CHAN_BW (RX channel filter) + matching AGC/DVGA. Returns actual BW Hz. */
u32 rfmodule_2m70cm_set_rx_chan_bw(rfmodule_2m70cm_state_t *dev, u32 bandwidth_hz);
/* Apply / update AGC profile for current RX channel BW (AGC_REF, AGC_CFGx). */
void rfmodule_2m70cm_configure_rx_agc(rfmodule_2m70cm_state_t *dev);
/* Board RSSI cal offset (software). AGC_GAIN_ADJUST left 0. TI EM start ~-99 narrow BW. */
void rfmodule_2m70cm_set_rssi_offset(rfmodule_2m70cm_state_t *dev, i8 offset_db);
/* Single RSSI sample: wait RSSI_VALID; dBm = (int8)RSSI1 + rssi_offset_db. 0 ok, -1 invalid/timeout. */
i8 rfmodule_2m70cm_read_rssi_dbm(rfmodule_2m70cm_state_t *dev, f32 *out_dbm);
/* Average N valid RSSI samples (software filter). n clamped to 1..64. */
i8 rfmodule_2m70cm_read_rssi_dbm_averaged(rfmodule_2m70cm_state_t *dev, u8 n, f32 *out_dbm);
i8 rfmodule_2m70cm_get_rx_data_raw(rfmodule_2m70cm_state_t *dev);
rfmodule_error_code_t rfmodule_2m70cm_set_tx_data_raw(rfmodule_2m70cm_state_t *dev, u8 data);
rfmodule_error_code_t rfmodule_2m70cm_set_tx(rfmodule_2m70cm_state_t *dev, bool8 state);
rfmodule_error_code_t rfmodule_2m70cm_set_rx(rfmodule_2m70cm_state_t *dev, bool8 state);
f32 cc1200_set_output_level(rfmodule_2m70cm_state_t *dev, f32 dbm);
f32 rfmodule_2m70cm_set_output_dbm(rfmodule_2m70cm_state_t *dev, f32 dbm);


#if defined(RFMODULE_2M70CM_IMPLEMENTATION)
#include <math.h>
#define F_XOSC 40*MHZ

/* RSSI0 bitfields (SWRU346) */
#define CC1200_RSSI0_RSSI_VALID          (1u << 0)
#define CC1200_RSSI0_CARRIER_SENSE_VALID (1u << 1)
#define CC1200_RSSI0_CARRIER_SENSE       (1u << 2)
#define CC1200_RSSI0_RSSI_3_0_SHIFT      3

/* CHAN_BW bitfields */
#define CC1200_CHAN_BW_BB_CIC_SHIFT      0
#define CC1200_CHAN_BW_ADC_CIC_SHIFT     6

/* MDMCFG1.DVGA_GAIN at bits 2:1 — 0 dB preferred when RX BW < 100 kHz */
#define CC1200_MDMCFG1_DVGA_GAIN_SHIFT   1
#define CC1200_MDMCFG1_DVGA_GAIN_MASK    (0x3u << CC1200_MDMCFG1_DVGA_GAIN_SHIFT)

/* AGC_CFG0.RSSI_VALID_CNT at bits 3:2 */
#define CC1200_AGC_CFG0_RSSI_VALID_CNT_SHIFT 2
#define CC1200_AGC_CFG0_RSSI_VALID_CNT_MASK  (0x3u << CC1200_AGC_CFG0_RSSI_VALID_CNT_SHIFT)

static f32 _cc1200_rx_filter_bw_hz(u8 adc_cic_dec, u8 bb_cic_dec){
    /* RX Filter BW = f_xosc / (DecimationFactor * BB_CIC_DECFACT * 2) */
    return (f32)F_XOSC / ((f32)adc_cic_dec * (f32)bb_cic_dec * 2.0f);
}

void _rfmodule_2m70cm_process_status_byte(rfmodule_2m70cm_state_t *dev, u8 status){
    dev->chip_ready = ((status & (1 << 7)) == 0);
    dev->state_status_byte = ((status >> 4) & 0x7);
}

// SPI chip select 
void _rfmodule_2m70cm_set_cs(rfmodule_2m70cm_state_t *dev, bool8 value){
    gpio_put(dev->config.spi_pin_cs, value); /* active low CS */
}

i8 rfmodule_2m70cm_init(rfmodule_2m70cm_state_t *dev){

    //init CC1200 reset pin
    gpio_init(dev->config.pin_gpio0);
    gpio_set_dir(dev->config.pin_gpio0, GPIO_OUT);

    //init rf amp power control pin
    gpio_init(dev->config.pin_gpio1);
    gpio_set_dir(dev->config.pin_gpio1, GPIO_OUT);

    //init SPI if not shared, otherwise assume it is already initialized and configured correctly
    if(!dev->config.spi_shared){
        spi_init(dev->config.spi_port, dev->config.spi_baudrate);
        gpio_set_function(dev->config.spi_pin_mosi, GPIO_FUNC_SPI);
        gpio_set_function(dev->config.spi_pin_miso, GPIO_FUNC_SPI);
        gpio_set_function(dev->config.spi_pin_sck, GPIO_FUNC_SPI);
        gpio_init(dev->config.spi_pin_cs);
        gpio_set_dir(dev->config.spi_pin_cs, GPIO_OUT);
        gpio_put(dev->config.spi_pin_cs, 1); /* deselect */
    }
    
    //init I2C if not shared, otherwise assume it is already initialized and configured correctly
    if(!dev->config.i2c_shared){
        i2c_init(dev->config.i2c_port, dev->config.i2c_baudrate);
        gpio_set_function(dev->config.i2c_pin_sda, GPIO_FUNC_I2C);
        gpio_set_function(dev->config.i2c_pin_scl, GPIO_FUNC_I2C);
        gpio_pull_up(dev->config.i2c_pin_sda);
        gpio_pull_up(dev->config.i2c_pin_scl);
    }

    //power down RF amp and reset the module to start in a known state
    rfmodule_2m70cm_set_power_mode(dev, RFMODULE_2M70CM_POWER_MODE_OFF);
    rfmodule_2m70cm_hw_reset(dev);

    /* Software RSSI offset (AGC_GAIN_ADJUST stays 0). TI EM narrowband start: -99. */
    dev->rssi_offset_db = (i8)-99;
    dev->current_rx_chan_bw_hz = 0;
    dev->current_bw = 0;
    rfmodule_2m70cm_set_rssi_offset(dev, dev->rssi_offset_db);
    /* Default RX channel filter; RF init may call set_bw() again (e.g. 10 kHz CFM). */
    rfmodule_2m70cm_set_rx_chan_bw(dev, (u32)(25 * KHZ));

    return 0;
}


u8 rfmodule_2m70cm_write_cmd(rfmodule_2m70cm_state_t *dev, rfmodule_2m70cm_cmd_strobe_t addr){
    u8 unprocessed_status = 0;
    _rfmodule_2m70cm_set_cs(dev, 0);
    spi_write_read_blocking(dev->config.spi_port, &addr, &unprocessed_status, 1);
    _rfmodule_2m70cm_set_cs(dev, 1);
    _rfmodule_2m70cm_process_status_byte(dev, unprocessed_status);
    return unprocessed_status;
}

u8 rfmodule_2m70cm_write_register(rfmodule_2m70cm_state_t *dev, u16 addr, u8 value){
    u8 txd[3] = {addr>>8, addr&0xFF, value}; //raw bytes to write
    u8 unprocessed_status = 0;

    _rfmodule_2m70cm_set_cs(dev, 0);
    if(txd[0] == 0){ // standard register space
        txd[1] = 0<<7 | 0<<6 | (txd[1]&0x3F); /* clear read bit (7), clear burst bit (6) on first byte sent (address byte in this case)*/
        spi_write_read_blocking(dev->config.spi_port, txd+1, &unprocessed_status, 1); //write txd[1] (address). It's a read because this gives us the status byte to process later
        spi_write_blocking(dev->config.spi_port, txd+2, 1); //write txd[2] (value)
	}
    else{ //extended register space, needs extended address byte
        txd[0] = 0<<7 | 0<<6 | (txd[0]&0x3F); /* clear read bit (7), clear burst bit (6) on first byte sent (set extended address space byte in this case)*/
        spi_write_read_blocking(dev->config.spi_port, txd, &unprocessed_status, 1); //write txd[0] (trigger extended address space). it's a read because this gives us the status byte to process later
        spi_write_blocking(dev->config.spi_port, txd+1, 2); //write txd[1] (address), and txd[2] (value)
	}

    _rfmodule_2m70cm_process_status_byte(dev, unprocessed_status);

	_rfmodule_2m70cm_set_cs(dev, 1);
    return value;
}

u8 rfmodule_2m70cm_read_register(rfmodule_2m70cm_state_t *dev, u16 addr){
    uint8_t txd[2] = {addr>>8, addr&0xFF};
    u8 unprocessed_status = 0;
    u8 value = 0;

    _rfmodule_2m70cm_set_cs(dev, 0);
    if(txd[0] == 0){
        txd[1] = 1<<7 | 0<<6 | (txd[1]&0x3F); /* set read bit (7), clear burst bit (6) on first byte sent (address byte in this case)*/
        spi_write_read_blocking(dev->config.spi_port, txd+1, &unprocessed_status, 1); //write txd[1] (address). It's a read because this gives us the status byte to process later
	}
    else{
        txd[0] = 1<<7 | 0<<6 | (txd[0]&0x3F); /* set read bit (7), clear burst bit (6) on first byte sent (set extended address space byte in this case)*/
        spi_write_read_blocking(dev->config.spi_port, txd, &unprocessed_status, 1); //write txd[0] (trigger extended address space). it's a read because this gives us the status byte to process later
        spi_write_blocking(dev->config.spi_port, txd+1, 1); //write txd[1] (address)
	}

    //read status byte from CC1200 and update cached status in driver state struct. This is necessary because the CC1200 replies with the status byte on every SPI access.
    _rfmodule_2m70cm_process_status_byte(dev, unprocessed_status);

    //read the requested register value
    spi_read_blocking(dev->config.spi_port, 0, &value, 1);
	_rfmodule_2m70cm_set_cs(dev, 1);

    return value;
}
// C++ examples from CC1200.cpp for reference when implementing the above functions in case there are any nuances to the CC1200 SPI interface that need to be accounted for. Note that the CC1200 is the same RF IC used on the 2M70CM module, so the SPI interface should be the same.
// uint8_t CC1200::readRegister(CC1200::Register reg)
// {
// 	spi.select();
// 	loadStatusByte(spi.write(CC1200_READ | static_cast<uint8_t>(reg)));
// 	uint8_t regValue = spi.write(0);
// 	spi.deselect();
// 	return regValue;
// }
// uint8_t CC1200::readRegister(CC1200::ExtRegister reg)
// {
// 	spi.select();
// 	loadStatusByte(spi.write(CC1200_READ | CC1200_EXT_ADDR));
// 	spi.write(static_cast<uint8_t>(reg));
// 	uint8_t regValue = spi.write(0);
// 	spi.deselect();
// 	return regValue;
// }
// void CC1200::writeRegister(Register reg, uint8_t value)
// {
// 	spi.select();
// 	loadStatusByte(spi.write(CC1200_WRITE | static_cast<uint8_t>(reg)));
// 	spi.write(value);
// 	spi.deselect();
// }
// void CC1200::writeRegister(CC1200::ExtRegister reg, uint8_t value)
// {
// 	spi.select();
// 	loadStatusByte(spi.write(CC1200_WRITE | CC1200_EXT_ADDR));
// 	spi.write(static_cast<uint8_t>(reg));
// 	spi.write(value);
// 	spi.deselect();
// }
// void CC1200::writeRegisters(CC1200::Register startReg, uint8_t const *values, size_t numRegisters)
// {
// 	spi.select();
// 	loadStatusByte(spi.write(CC1200_WRITE | CC1200_BURST | static_cast<uint8_t>(startReg)));
// 	for(size_t byteIndex = 0; byteIndex < numRegisters; ++byteIndex)
// 	{
// 		spi.write(values[byteIndex]);
// 	}
// 	spi.deselect();
// }
// void CC1200::writeRegisters(CC1200::ExtRegister startReg, uint8_t const *values, size_t numRegisters)
// {
// 	spi.select();
// 	loadStatusByte(spi.write(CC1200_WRITE | CC1200_BURST | CC1200_EXT_ADDR));
// 	spi.write(static_cast<uint8_t>(startReg));
// 	for(size_t byteIndex = 0; byteIndex < numRegisters; ++byteIndex)
// 	{
// 		spi.write(values[byteIndex]);
// 	}
// 	spi.deselect();
// }
// void CC1200::loadStatusByte(uint8_t status)
// {
// 	chipReady = !(status >> 7);
// 	state = static_cast<State>((status >> 4) & 0x7);
// }
// void CC1200::sendCommand(CC1200::Command command)
// {
// 	spi.select();
// 	loadStatusByte(spi.write(static_cast<uint8_t>(command)));
// 	spi.deselect();
// }

i8 rfmodule_2m70cm_set_power_mode(rfmodule_2m70cm_state_t *dev, rfmodule_power_mode_t mode){
    switch(mode){
        case RFMODULE_2M70CM_POWER_MODE_OFF:
            gpio_put(dev->config.pin_gpio1, 1);
            break;
        case RFMODULE_2M70CM_POWER_MODE_ON:
            gpio_put(dev->config.pin_gpio1, 0);
            break;
        case RFMODULE_2M70CM_POWER_MODE_RX_ONLY:
            gpio_put(dev->config.pin_gpio1, 1);
            break;
        default:
            return -1; /* invalid mode */
    }
    dev->current_power_mode = mode;
    return 0;
}

i8 rfmodule_2m70cm_hw_reset(rfmodule_2m70cm_state_t *dev){
    gpio_put(dev->config.pin_gpio0, 0); /* assert reset */
    sleep_ms(10);
    gpio_put(dev->config.pin_gpio0, 1); /* deassert reset */
    sleep_ms(10);
    return 0;
}

rfmodule_error_code_t rfmodule_2m70cm_set_modulation(rfmodule_2m70cm_state_t *dev, rfmodule_modulation_t modulation){
    rfmodule_2m70cm_write_cmd(dev, CC1200_CMD_SIDLE);

    if(modulation == RFMODULE_MODULATION_FM ||
    modulation == RFMODULE_MODULATION_CW){
        /*
         * Analog NBFM voice via CFM_RX_DATA_OUT (SWRU346 §5.2.4 + TI E2E).
         *
         * Required combo:
         *   TRANSPARENT_MODE_EN=1, PKT_FORMAT=11b, FIFO_EN=0, CFM_DATA_EN=1,
         *   FOC_EN=0 (FOC tracks voice → DC → silent after HPF).
         *
         * Critical: reset IF_MIX_CFG is Zero-IF. SmartRF narrowband 2-FSK uses
         * a real IF (CMIX=0x1C). Zero-IF + IQIC off + weak DCFILT yields the
         * classic AM/slope sound (voice off-freq, quiet on-center). Contiki /
         * SmartRF 12.5 kHz templates use IF_MIX=0x1C, DCFILT=0x5D, IQIC=0xCB.
         */
        /* 2-FSK; DEV_E filled by set_bw() */
        u8 modcfg = rfmodule_2m70cm_read_register(dev, CC1200_REG_MODCFG_DEV_E);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_MODCFG_DEV_E, (u8)(modcfg & 0x07));

        u8 mdmcfg2 = rfmodule_2m70cm_read_register(dev, CC1200_REG_MDMCFG2);
        mdmcfg2 = (u8)((mdmcfg2 & 0xF0) | 0x01); /* CFM_DATA_EN; UPSAMPLER set later */
        rfmodule_2m70cm_write_register(dev, CC1200_REG_MDMCFG2, mdmcfg2);

        /* SmartRF transparent: TRANSPARENT_MODE_EN=1, INTFACT=1x, reserved=01.
         * (0x49 also sets DATA_FILTER; 0x41 matches TI transparent examples.) */
        rfmodule_2m70cm_write_register(dev, CC1200_REG_MDMCFG0, 0x41);

        /* FIFO_EN=0, DVGA=0 dB (narrow BW). Clear CS gate / Manchester / invert. */
        rfmodule_2m70cm_write_register(dev, CC1200_REG_MDMCFG1, 0x00);

        /* PKT_FORMAT=11b transparent. CCA always-clear. */
        rfmodule_2m70cm_write_register(dev, CC1200_REG_PKT_CFG2, 0x03);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_PKT_CFG1, 0x00);
        /* LENGTH_CONFIG=10b infinite */
        rfmodule_2m70cm_write_register(dev, CC1200_REG_PKT_CFG0, 0x40);

        rfmodule_2m70cm_write_register(dev, CC1200_REG_SYNC_CFG1, 0x00);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_SYNC_CFG0, 0x00);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_PREAMBLE_CFG1, 0x00);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_PREAMBLE_CFG0, 0x0A); /* PQT_EN=0 */

        /* Non-zero IF + SmartRF DC/IQIC ( Contiki 1.2kbps / 12.5 kHz template ). */
        rfmodule_2m70cm_write_register(dev, CC1200_REG_IF_MIX_CFG, 0x1C);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_DCFILT_CFG, 0x5D);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_IQIC, 0xCB);

        /* AGC from same SmartRF narrowband family (RSSI offset stays software -99). */
        rfmodule_2m70cm_write_register(dev, CC1200_REG_AGC_REF, 0x20);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_AGC_GAIN_ADJUST, 0x00);
        /* CS compares to RSSI1 raw (before software offset). Want ~-90 dBm with
         * offset -99 → thr ≈ +9. 0xEC (−20) asserted CS on open-channel noise. */
        rfmodule_2m70cm_write_register(dev, CC1200_REG_AGC_CS_THR, 0x0A);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_AGC_CFG3, 0x83);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_AGC_CFG2, 0x0C);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_AGC_CFG1, 0x51);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_AGC_CFG0, 0x87);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_FIFO_CFG, 0x00);

        /* FOC off for analog voice; TOC blind/off so transparent CFM isn't gated. */
        rfmodule_2m70cm_write_register(dev, CC1200_REG_FREQOFF_CFG, 0x00);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_TOC_CFG, 0x00);

        /* Stay in RX; don't terminate on missing sync/PQT. */
        rfmodule_2m70cm_write_register(dev, CC1200_REG_RFEND_CFG1, 0x3F); /* RX_TIME=off */
        rfmodule_2m70cm_write_register(dev, CC1200_REG_RFEND_CFG0, 0x00);

        /* CLKEN_CFM (29) — sample CFM_RX at symbol rate, not SERIAL_RX GPIO. */
        rfmodule_2m70cm_write_register(dev, CC1200_REG_IOCFG2, 29);
        gpio_init(dev->config.pin_gpio2);
        gpio_set_dir(dev->config.pin_gpio2, GPIO_IN);
        gpio_pull_down(dev->config.pin_gpio2);

        /* BURST_ADDR_INCR_EN=0 for repeated CFM_RX reads. */
        {
            u8 ext = rfmodule_2m70cm_read_register(dev, CC1200_REG_EXT_CTRL);
            ext = (u8)(ext & (u8)~(1u << 0));
            rfmodule_2m70cm_write_register(dev, CC1200_REG_EXT_CTRL, ext);
        }

        rfmodule_2m70cm_write_register(dev, CC1200_REG_CFM_TX_DATA_IN, 0);
        dev->current_modulation = modulation;
        return RFMODULE_ERROR_SUCCESS;
    }

    if(modulation == RFMODULE_MODULATION_NONE ||
    modulation == RFMODULE_MODULATION_AM ||
    modulation == RFMODULE_MODULATION_2GFSK ||
    modulation == RFMODULE_MODULATION_2GMSK ||
    modulation == RFMODULE_MODULATION_4GFSK ||
    modulation == RFMODULE_MODULATION_4GMSK ){
        return RFMODULE_ERROR_UNIMPLEMENTED;
    } else {
        return RFMODULE_ERROR_UNSUPPORTED;
    }
}

/*
* sets the symbol rate to rate_sps, and returns the exact rate set
*/
float rfmodule_2m70cm_set_symbol_rate_sps(rfmodule_2m70cm_state_t *dev, float rate_sps){

	// Datasheet says that the cc1200 works in ksps, but testing with SmartRF studio
	// shows that it actually is sps. - cc1200-driver.cpp on github

    // srate_e is a 4 bit uint, srate_m is a 20 bit uint
    // e=0: rate_sps = (srate_m/2^38)*F_XOSC
    // e>0: rate_sps = (((2^20+srate_m)*2^srate_e)/2^39)*F_XOSC
    u32 srate_m = 0;
    u8 srate_e = 0;
    double xosc_float = (double)F_XOSC;

    double max_symbol_rate_if_srate_e_is_zero =
        ((double)((1ULL << 20) - 1) / (double)(1ULL << 38)) * xosc_float;

    if(rate_sps <= max_symbol_rate_if_srate_e_is_zero){
        srate_m = (u32)((rate_sps / xosc_float) * (double)(1ULL << 38)+0.5);
        if(srate_m > ((1UL << 20) - 1UL)){
            srate_m = (1UL << 20) - 1UL;
        }
    } else {
        for(srate_e = 1; srate_e <= 15; srate_e++){
            double mantissa =
                (rate_sps * (double)(1ULL << 39)) /
                (xosc_float * (double)(1ULL << srate_e)) -
                (double)(1ULL << 20);

            if(mantissa >= 0.0 && mantissa <= (double)((1ULL << 20) - 1)){
                srate_m = (u32)(mantissa + 0.5);
                if(srate_m > ((1UL << 20) - 1UL)){
                    srate_m = (1UL << 20) - 1UL;
                }
                break;
            }
        }

        if(srate_e > 15){
            srate_e = 15;
            srate_m = (1UL << 20) - 1UL;
        }
    }

    // printf("rate_mantissa: %i, rate_exponent: %i\n", srate_m, srate_e);

    rfmodule_2m70cm_write_register(dev, CC1200_REG_SYMBOL_RATE0, (srate_m) & 0xFF);
    rfmodule_2m70cm_write_register(dev, CC1200_REG_SYMBOL_RATE1, (srate_m >> 8) & 0xFF);
    rfmodule_2m70cm_write_register(dev, CC1200_REG_SYMBOL_RATE2, ((srate_m >> 16) & 0x0F) | ((srate_e << 4) & 0xF0));

    double actual_rate_sps;
    if(srate_e == 0){
        actual_rate_sps = ((double)srate_m / (double)(1ULL << 38)) * xosc_float;
    } else {
        actual_rate_sps =
            ((((double)(1ULL << 20) + (double)srate_m) * (double)(1ULL << srate_e)) /
            (double)(1ULL << 39)) * xosc_float;
    }

    dev->current_symbol_rate = actual_rate_sps;
    return actual_rate_sps;
}

/*
* sets the upsampler for CFM modulation. 
* factor should be 0(default), 1(bypass), 2, 4, 8, 16, 32, 64
* returns: actual value set
*/
u8 rfmodule_2m70cm_set_upsampler(rfmodule_2m70cm_state_t *dev, u8 factor){
    if(factor == 0){
        factor = 1;
    }

    //check if value is invalid
    switch (factor) {
    case 1:
    case 2:
    case 4:
    case 8:
    case 16:
    case 32:
    case 64:
        break;
    default:
        factor = 1; //default value if invalid
        break;
    }

    //check that requested factor value is valid against the current symbol rate, lower it and check again if it is not
    while (factor > 1 &&
        ((u64)dev->current_symbol_rate * (u64)16 * (u64)factor) > ((u64)F_XOSC / ((u64)4u))) {
        factor >>= 1;
    }

    u8 upsampler_p = 0;
    switch (factor) {
        case 1:  upsampler_p = 0b000; break;
        case 2:  upsampler_p = 0b001; break;
        case 4:  upsampler_p = 0b010; break;
        case 8:  upsampler_p = 0b011; break;
        case 16: upsampler_p = 0b100; break;
        case 32: upsampler_p = 0b101; break;
        case 64: upsampler_p = 0b110; break;
        default:
            upsampler_p = 0b000;
            break;
    }

    u8 mdmcfg2 = rfmodule_2m70cm_read_register(dev, CC1200_REG_MDMCFG2);
    mdmcfg2 &= 0b11110001;
    mdmcfg2 |= upsampler_p << 1; // upsampler value
    rfmodule_2m70cm_write_register(dev, CC1200_REG_MDMCFG2, mdmcfg2);

    return factor;

}

bool8 rfmodule_2m70cm_set_frequency(rfmodule_2m70cm_state_t *dev, u32 freq){
    static const u32 cc1200_xosc_hz = F_XOSC;
    static const u32 cc1200_freq_word_scale = 1 << 16;

    u8 fs_cfg_bandselect = 0;
    u8 lo_divider = 0;

    if(freq >= 820 * MHZ && freq <= 960 * MHZ){
        fs_cfg_bandselect = 0x02;
        lo_divider = 4;
    } else if(freq >= 410 * MHZ && freq <= 480 * MHZ){
        fs_cfg_bandselect = 0x04;
        lo_divider = 8;
    } else if(freq >= 273300 * KHZ && freq <= 320 * MHZ){
        fs_cfg_bandselect = 0x06;
        lo_divider = 12;
    } else if(freq >= 205 * MHZ && freq <= 240 * MHZ){
        fs_cfg_bandselect = 0x08;
        lo_divider = 16;
    } else if(freq >= 162 * MHZ && freq <= 192 * MHZ){
        fs_cfg_bandselect = 0x0A;
        lo_divider = 20;
    } else if(freq >= 136700 * KHZ && freq <= 162 * MHZ){
        fs_cfg_bandselect = 0x0B;
        lo_divider = 24;
    } else{
        return false;
    }

    rfmodule_2m70cm_write_cmd(dev, CC1200_CMD_SIDLE);
    sleep_us(100);

    {
        u32 freq_word = (u32)((((u64)freq * lo_divider * cc1200_freq_word_scale) + (cc1200_xosc_hz / 2)) / cc1200_xosc_hz);
        u8 next_fs_cfg = 0x10 | fs_cfg_bandselect; /* enable lock indicator and select synth band */

        /* Common synth settings taken from the working CC1200 reference driver in docs_resources. */
        rfmodule_2m70cm_write_register(dev, CC1200_REG_IF_ADC1,        0xEE);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_IF_ADC0,        0x10);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_FS_DIG1,        0x04);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_FS_CAL1,        0x40);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_FS_CAL0,        0x0E);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_FS_DIVTWO,      0x03);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_FS_DSM0,        0x33);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_FS_DVC1,        0xF7);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_FS_PFD,         0x00);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_FS_PRE,         0x6E);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_FS_REG_DIV_CML, 0x1C);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_FS_SPARE,       0xAC);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_FS_VCO0,        0xB5);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_XOSC5,          0x0E);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_XOSC1,          0x03);

        if(lo_divider == 4){
            rfmodule_2m70cm_write_register(dev, CC1200_REG_FS_DIG0, 0x55);
            rfmodule_2m70cm_write_register(dev, CC1200_REG_FS_DVC0, 0x17);
            rfmodule_2m70cm_write_register(dev, CC1200_REG_IFAMP,   0x09);
        } else if(lo_divider == 8){
            rfmodule_2m70cm_write_register(dev, CC1200_REG_FS_DIG0, 0xA3);
            rfmodule_2m70cm_write_register(dev, CC1200_REG_FS_DVC0, 0x0F);
            rfmodule_2m70cm_write_register(dev, CC1200_REG_IFAMP,   0x0D);
        } else {
            /* Reference code uses the 164-192 MHz values as a fallback for lower bands. */
            rfmodule_2m70cm_write_register(dev, CC1200_REG_FS_DIG0, 0x50);
            rfmodule_2m70cm_write_register(dev, CC1200_REG_FS_DVC0, 0x0F);
            rfmodule_2m70cm_write_register(dev, CC1200_REG_IFAMP,   0x0D);
        }

        rfmodule_2m70cm_write_register(dev, CC1200_REG_FS_CFG, next_fs_cfg);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_FREQ2, (freq_word >> 16) & 0xFF);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_FREQ1, (freq_word >> 8) & 0xFF);
        rfmodule_2m70cm_write_register(dev, CC1200_REG_FREQ0, freq_word & 0xFF);
    }
    dev->current_frequency = freq;
    return true;
}

/*
 * Program RX channel filter (CHAN_BW) per SWRU346 §6.1.
 * Prefers highest ADC CIC decimation that can hit the target (TI rule of thumb).
 * Also updates DVGA and AGC profile for that BW.
 * Returns the actual programmed RX filter BW in Hz.
 */
u32 rfmodule_2m70cm_set_rx_chan_bw(rfmodule_2m70cm_state_t *dev, u32 bandwidth_hz){
    static const u8 adc_decs[3] = {12, 24, 48};
    /* CC1200 max BB_CIC_DECFACT is 44 for all ADC decimations (CC1201 is tighter). */
    static const u8 max_bb[3] = {44, 44, 44};
    const u8 min_bb = 1;

    if(bandwidth_hz < 1000u){
        bandwidth_hz = 1000u;
    }
    if(bandwidth_hz > 1666700u){
        bandwidth_hz = 1666700u;
    }

    rfmodule_2m70cm_write_cmd(dev, CC1200_CMD_SIDLE);

    u8 best_adc_idx = 0;
    u8 best_bb = 1;
    f32 best_err = 1e30f;

    for(u8 i = 0; i < 3; i++){
        f32 exact_bb = (f32)F_XOSC / (2.0f * (f32)bandwidth_hz * (f32)adc_decs[i]);
        if(exact_bb < (f32)min_bb) exact_bb = (f32)min_bb;
        if(exact_bb > (f32)max_bb[i]) exact_bb = (f32)max_bb[i];
        u8 bb = (u8)(exact_bb + 0.5f);
        if(bb < min_bb) bb = min_bb;
        if(bb > max_bb[i]) bb = max_bb[i];

        f32 actual = _cc1200_rx_filter_bw_hz(adc_decs[i], bb);
        f32 err = actual - (f32)bandwidth_hz;
        if(err < 0.0f) err = -err;

        /* Prefer higher ADC decimation on ties (iterate 12→24→48, keep last best). */
        if(err <= best_err){
            best_err = err;
            best_adc_idx = i;
            best_bb = bb;
        }
    }

    u8 chan_bw = (u8)((best_adc_idx << CC1200_CHAN_BW_ADC_CIC_SHIFT) |
                      ((best_bb & 0x3F) << CC1200_CHAN_BW_BB_CIC_SHIFT));
    rfmodule_2m70cm_write_register(dev, CC1200_REG_CHAN_BW, chan_bw);

    f32 actual_bw = _cc1200_rx_filter_bw_hz(adc_decs[best_adc_idx], best_bb);
    dev->current_rx_chan_bw_hz = (u32)(actual_bw + 0.5f);

    /* DVGA_GAIN: 0 dB if BW < 100 kHz, -18 dB if >= 100 kHz (datasheet preference).
     * Keep FIFO_EN cleared — CFM soft RX requires non-FIFO modem path. */
    u8 mdmcfg1 = rfmodule_2m70cm_read_register(dev, CC1200_REG_MDMCFG1);
    mdmcfg1 &= (u8)~CC1200_MDMCFG1_DVGA_GAIN_MASK;
    mdmcfg1 &= (u8)~(1u << 6); /* FIFO_EN=0 */
    if(actual_bw >= 100000.0f){
        mdmcfg1 |= (u8)(1u << CC1200_MDMCFG1_DVGA_GAIN_SHIFT);
        /* Wide-BW DVGA changes RSSI offset family (~-81 vs ~-99). Software only. */
        if(dev->rssi_offset_db == (i8)-99){
            dev->rssi_offset_db = (i8)-81;
        }
    } else {
        if(dev->rssi_offset_db == (i8)-81){
            dev->rssi_offset_db = (i8)-99;
        }
    }
    rfmodule_2m70cm_write_register(dev, CC1200_REG_MDMCFG1, mdmcfg1);

    /* Keep AGC_GAIN_ADJUST = 0; offset applied in software (HT-15 proven path). */
    rfmodule_2m70cm_write_register(dev, CC1200_REG_AGC_GAIN_ADJUST, 0x00);
    rfmodule_2m70cm_configure_rx_agc(dev);

    return dev->current_rx_chan_bw_hz;
}

/*
 * Light AGC touch only: raise on-chip RSSI moving-average length.
 * Do NOT rewrite AGC_REF/CFG3/2/1 here — those thrash absolute RSSI and were
 * the reason idle looked like -18 dBm after the first cut of this work.
 */
void rfmodule_2m70cm_configure_rx_agc(rfmodule_2m70cm_state_t *dev){
    (void)dev;
    u8 agc_cfg0 = rfmodule_2m70cm_read_register(dev, CC1200_REG_AGC_CFG0);
    agc_cfg0 &= (u8)~CC1200_AGC_CFG0_RSSI_VALID_CNT_MASK;
    /* 0b10 ≈ more internal samples before RSSI_VALID (SWRU346). */
    agc_cfg0 |= (u8)(0x2u << CC1200_AGC_CFG0_RSSI_VALID_CNT_SHIFT);
    rfmodule_2m70cm_write_register(dev, CC1200_REG_AGC_CFG0, agc_cfg0);
    /* Offset is software-only; chip adjust stays 0 so we never double-apply. */
    rfmodule_2m70cm_write_register(dev, CC1200_REG_AGC_GAIN_ADJUST, 0x00);
}

/*
 * Store board RSSI offset used by read_rssi_dbm().
 * Leaves AGC_GAIN_ADJUST = 0 (SWRU346 / HT-15: either chip OR software, not both).
 * TI EM starting point for narrow BW: -99.
 */
void rfmodule_2m70cm_set_rssi_offset(rfmodule_2m70cm_state_t *dev, i8 offset_db){
    dev->rssi_offset_db = offset_db;
    rfmodule_2m70cm_write_register(dev, CC1200_REG_AGC_GAIN_ADJUST, 0x00);
}

/*
 * Read RSSI only when RSSI_VALID is set.
 * HT-15 standing formula (SWRU346 8-bit path):
 *   dBm = (int8_t)RSSI1 + rssi_offset_db
 * with AGC_GAIN_ADJUST = 0 and rssi_offset_db typically -99.
 * Do not flip signs. Invalid raw -128 → fail.
 */
i8 rfmodule_2m70cm_read_rssi_dbm(rfmodule_2m70cm_state_t *dev, f32 *out_dbm){
    if(out_dbm == 0){
        return -1;
    }

    u8 rssi0 = 0;
    u8 rssi1 = 0;
    const u32 max_tries = 50; /* 50 * 100 us = 5 ms — keep RT-friendly */
    u32 tries = 0;
    for(; tries < max_tries; tries++){
        rssi1 = rfmodule_2m70cm_read_register(dev, CC1200_REG_RSSI1);
        rssi0 = rfmodule_2m70cm_read_register(dev, CC1200_REG_RSSI0);
        if(rssi0 & CC1200_RSSI0_RSSI_VALID){
            break;
        }
        sleep_us(100);
    }
    if(tries >= max_tries){
        return -1;
    }

    i8 raw = (i8)rssi1;
    if(raw == (i8)-128){
        return -1; /* invalid marker */
    }

    /* printed dBm must equal raw + offset (verify on serial). */
    *out_dbm = (f32)raw + (f32)dev->rssi_offset_db;
    return 0;
}

i8 rfmodule_2m70cm_read_rssi_dbm_averaged(rfmodule_2m70cm_state_t *dev, u8 n, f32 *out_dbm){
    if(out_dbm == 0){
        return -1;
    }
    if(n < 1) n = 1;
    if(n > 64) n = 64;

    f32 sum = 0.0f;
    u8 got = 0;
    for(u8 i = 0; i < n; i++){
        f32 sample = 0.0f;
        if(rfmodule_2m70cm_read_rssi_dbm(dev, &sample) == 0){
            sum += sample;
            got++;
        }
        /* Pace slightly above RSSI update so samples aren't identical. */
        sleep_us(500);
    }
    if(got == 0){
        return -1;
    }
    *out_dbm = sum / (f32)got;
    return 0;
}

u32 rfmodule_2m70cm_set_bw(rfmodule_2m70cm_state_t *dev, u32 bandwidth_hz){
    rfmodule_2m70cm_write_cmd(dev, CC1200_CMD_SIDLE);

    /*
     * bandwidth_hz is the user-facing FM *channel* bandwidth (RSSI / RX filter target).
     * CFM quirk: peak deviation registers are programmed at ~half that width, then we
     * report 2×actual deviation as the channel BW. RX CHAN_BW must follow that same
     * FM channel width so RSSI integrates the FM channel, not a stale/default filter.
     */
    u32 fm_channel_bw_request = bandwidth_hz;
    u32 tx_dev_target = bandwidth_hz;
    if(dev->current_modulation == RFMODULE_MODULATION_FM){
        tx_dev_target = bandwidth_hz / 2u;
        if(tx_dev_target < 1u){
            tx_dev_target = 1u;
        }
    }

    //TX peak-deviation target (Hz)
    /** Formulas:
     * f_dev = (F_XOSC/2^21)*DEV_M //if DEV_E = 0
     * f_dev = (F_XOSC/2^22)*(256+DEV_M)*(2^DEV_E) //if DEV_E > 0
     *
     * DEV_E is u3, Least significant 3 bits of the MODCFG_DEV_E register.
     * DEV_M is u8, the DEVIATION_M register.
     *
     * for FM (CFM in the datasheet):
     * f_OFFSET = ((f_dev*CFM_TX_DATA)/64) // CFM_TX_DATA is signed 8-bit to CFM_TX_DATA_IN
     */

    u64 dev_m = 0;
    u8 dev_e = 0;
    u32 actual_dev_hz = 0;
    const u64 xosc_hz = F_XOSC;
    const u64 dev_e0_divisor = 1ULL << 21;
    const u64 dev_e_nonzero_divisor = 1ULL << 22;
    u32 bandwidth_hz_tx = tx_dev_target;

    if(bandwidth_hz_tx <= ((xosc_hz * 255ULL) / dev_e0_divisor)){
        dev_e = 0;
        dev_m = (((u64)bandwidth_hz_tx * dev_e0_divisor) + (xosc_hz / 2ULL)) / xosc_hz;
        if(dev_m > 255ULL){
            dev_m = 255ULL;
        }
        actual_dev_hz = (u32)((xosc_hz * dev_m) / dev_e0_divisor);

    } else {
        u64 max_bw_if_dev_m_max = 0;
        for(u8 i=1; i<8; i++){
            max_bw_if_dev_m_max = (xosc_hz * (256ULL + 255ULL) * (1ULL << i)) / dev_e_nonzero_divisor;
            if(bandwidth_hz_tx <= max_bw_if_dev_m_max){
                dev_e = i;
                break;
            }
        }
        if(dev_e == 0){
            dev_e = 7;
        }
        u64 dev_m_with_offset = (((u64)bandwidth_hz_tx * dev_e_nonzero_divisor) + ((xosc_hz * (1ULL << dev_e)) / 2ULL)) / (xosc_hz * (1ULL << dev_e));
        if(dev_m_with_offset < 256ULL){
            dev_m = 0ULL;
        } else if(dev_m_with_offset > 511ULL){
            dev_m = 255ULL;
        } else {
            dev_m = dev_m_with_offset - 256ULL;
        }
        actual_dev_hz = (u32)((xosc_hz * (256ULL + dev_m) * (1ULL << dev_e)) / dev_e_nonzero_divisor);
    }

    /* Keep MOD_FORMAT=2-FSK (bits7:5=000) for CFM; only update DEV_E. */
    u8 reg_modcfg_dev_e;
    if(dev->current_modulation == RFMODULE_MODULATION_FM ||
       dev->current_modulation == RFMODULE_MODULATION_CW){
        reg_modcfg_dev_e = (u8)(dev_e & 0x07);
    } else {
        reg_modcfg_dev_e = (u8)((rfmodule_2m70cm_read_register(dev, CC1200_REG_MODCFG_DEV_E) & 0xF8) | (dev_e & 0x07));
    }

    rfmodule_2m70cm_write_register(dev, CC1200_REG_MODCFG_DEV_E, reg_modcfg_dev_e);
    rfmodule_2m70cm_write_register(dev, CC1200_REG_DEVIATION_M, dev_m & 0xFF);

    /*
     * RSSI / RX channel filter:
     *   FM NBFM: Carson BW ≈ 2*(f_dev + f_audio). 2*f_dev alone is too narrow for
     *            voice to ~3 kHz and clips the IF → distorted / silent CFM soft bits.
     *   else: programmed deviation target
     */
    u32 rssi_filter_bw;
    u32 reported_bw;
    if(dev->current_modulation == RFMODULE_MODULATION_FM){
        /* Audio to ~3.5 kHz + margin; floor ~20 kHz so ±5 kHz NBFM isn't IF-clipped. */
        u32 carson_bw = 2u * (actual_dev_hz + 3500u);
        rssi_filter_bw = carson_bw;
        if(fm_channel_bw_request > rssi_filter_bw){
            rssi_filter_bw = fm_channel_bw_request;
        }
        if(rssi_filter_bw < 20000u){
            rssi_filter_bw = 20000u;
        }
        reported_bw = actual_dev_hz * 2u; /* keep "channel BW" as 2× peak deviation */
        if(reported_bw < 1000u){
            reported_bw = fm_channel_bw_request;
        }
    } else {
        rssi_filter_bw = actual_dev_hz;
        reported_bw = actual_dev_hz;
    }

    (void)rfmodule_2m70cm_set_rx_chan_bw(dev, rssi_filter_bw);
    dev->current_bw = reported_bw;

    return reported_bw;
}

/*
 * CFM_RX_DATA_OUT is 8-bit two's-complement soft FM offset (SWRU346).
 * f_offset_hz ~= cfm_sample * f_dev_hz / 64. Requires RX + CFM_DATA_EN + non-FIFO PKT.
 */
i8 rfmodule_2m70cm_get_rx_data_raw(rfmodule_2m70cm_state_t *dev){
    if(!dev) return 0;
    if(dev->current_modulation != RFMODULE_MODULATION_FM &&
       dev->current_modulation != RFMODULE_MODULATION_CW){
        return 0;
    }
    return (i8)rfmodule_2m70cm_read_register(dev, CC1200_REG_CFM_RX_DATA_OUT);
}

rfmodule_error_code_t rfmodule_2m70cm_set_tx_data_raw(rfmodule_2m70cm_state_t *dev, u8 data){
    if(dev->current_modulation == RFMODULE_MODULATION_FM){
        /* data is two's-complement frequency word in [-64,+63] bit pattern */
        rfmodule_2m70cm_write_register(dev, CC1200_REG_CFM_TX_DATA_IN, data);
        return RFMODULE_ERROR_SUCCESS;
    }
    if(dev->current_modulation == RFMODULE_MODULATION_CW){
        rfmodule_2m70cm_write_register(dev, CC1200_REG_CFM_TX_DATA_IN, 0);
        return RFMODULE_ERROR_SUCCESS;
    }
    return RFMODULE_ERROR_UNIMPLEMENTED;
}

rfmodule_error_code_t rfmodule_2m70cm_set_tx(rfmodule_2m70cm_state_t *dev, bool state){
    dev->is_keyed = state;
    if(state){
        rfmodule_2m70cm_write_cmd(dev, CC1200_CMD_STX);
        return RFMODULE_ERROR_SUCCESS;
    }
    rfmodule_2m70cm_write_cmd(dev, CC1200_CMD_SIDLE);
    return RFMODULE_ERROR_SUCCESS;
}

rfmodule_error_code_t rfmodule_2m70cm_set_rx(rfmodule_2m70cm_state_t *dev, bool state){
    dev->is_keyed = false;
    if(state){
        rfmodule_2m70cm_write_cmd(dev, CC1200_CMD_SIDLE);
        rfmodule_2m70cm_write_cmd(dev, CC1200_CMD_SCAL);
        /* wait calibrate -> idle (MARCSTATE.IDLE ~= 0x01) */
        for(u16 i = 0; i < 500; i++){
            u8 m = rfmodule_2m70cm_read_register(dev, CC1200_REG_MARCSTATE) & 0x1F;
            if(m == 0x01) break;
            sleep_us(100);
        }
        rfmodule_2m70cm_write_cmd(dev, CC1200_CMD_SRX);
        for(u16 i = 0; i < 500; i++){
            u8 m = rfmodule_2m70cm_read_register(dev, CC1200_REG_MARCSTATE) & 0x1F;
            if(m == 0x0D || m == 0x0E || m == 0x0F) break; /* RX / settle */
            sleep_us(100);
        }
        return RFMODULE_ERROR_SUCCESS;
    }
    rfmodule_2m70cm_write_cmd(dev, CC1200_CMD_SIDLE);
    return RFMODULE_ERROR_SUCCESS;
}

f32 cc1200_set_output_level(rfmodule_2m70cm_state_t *dev, f32 dbm){
    //valid levels are -16dBm to +14dBm in steps of 0.5dBm
    u8 pa_power_ramp;
    f32 corrected_dbm = (round(dbm * 2))*.5; // rounds to the nearest .5
    
    //constrain dbm
    if(corrected_dbm > 14.25){
        corrected_dbm = 14.0;
    } else if(corrected_dbm < -16.25){
        corrected_dbm = -16;
    }

    //PA_POWER_RAMP = (2(corrected_dbm+18))-1 // PA_POWER_RAMP must be in (3,63)
    pa_power_ramp = (u8)(((2*(corrected_dbm+18))-1)+.5); // +.5 to make sure the float rounds correctly

    u8 pa_cfg1 = rfmodule_2m70cm_read_register(dev, CC1200_REG_PA_CFG1);
    pa_cfg1 &= 0b11000000; // clear pa_power_ramp bits
    pa_cfg1 |= pa_power_ramp & 0b00111111; // write pa_power_amp bits
    rfmodule_2m70cm_write_register(dev, CC1200_REG_PA_CFG1, pa_cfg1);

    return corrected_dbm;
}

/*
* valid levels are (25, 36) .5db step
* this code assumes the amp is on
*/
f32 rfmodule_2m70cm_set_output_dbm(rfmodule_2m70cm_state_t *dev, f32 dbm){
    //TODO Ben 2026-05-14 This should use a lookup table to calculate the actual radiated dBm output based on effeciency of the tuned RF path, not just the expected amp gain.
    f32 amp_gain_db = 41;
    f32 corrected_dbm = dbm;

    //constrain dbm
    if(corrected_dbm > 30){ //realistically this should be 36ish, however i am limiting it because I blew an amp the other day
        corrected_dbm = 30;
    } else if(corrected_dbm < 25){
        corrected_dbm = 25;
    }
    return cc1200_set_output_level(dev, corrected_dbm - amp_gain_db);
}


#endif /* HT15_RFMODULE_2M70CM_IMPLEMENTATION */
#ifdef __cplusplus
}
#endif
#endif /* RFMODULE_2M70CM_H */
