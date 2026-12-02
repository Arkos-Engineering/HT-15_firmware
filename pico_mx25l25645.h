#if !defined(PICO_MX25L25645_H)
#define PICO_MX25L25645_H
#include "definitions.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * MX25L25645 SPI NOR flash driver for the HT-15 external flash (U5).
 *
 * Bus notes (main board):
 *   - Lives on SPI1 with the e-ink and SD card (shared SCLK/MOSI/MISO).
 *   - Own CS: pin_flash_cs
 *   - When spi_shared is true, caller must init SPI1 + pin funcs first and
 *     keep other SPI1 CS lines high while talking to this chip (see
 *     spi1_force_select() in ht15.h).
 *
 * Geometry (MX25L25645G):
 *   - 256 Mbit = 32 MiB
 *   - page program: 256 bytes
 *   - sector erase: 4 KiB
 *   - block erase:  64 KiB
 *   - JEDEC: C2 20 19 (Macronix, density 0x19)
 *
 * Style matches pico_rfmodule_2M70CM.h / other pico_* SPI headers:
 *   config + state structs, spi_shared, IMPLEMENTATION guard, _private helpers.
 */

typedef enum {
    MX25_ERROR_SUCCESS = 0,
    MX25_ERROR_INVALID_PARAM,
    MX25_ERROR_NOT_INIT,
    MX25_ERROR_TIMEOUT,
    MX25_ERROR_ID_MISMATCH,
    MX25_ERROR_BUSY,
    MX25_ERROR_ALIGN,
} mx25_error_t;

typedef struct {
    spi_inst_t *spi_port;   /**< SPI port: spi0 or spi1 */
    u8 spi_pin_mosi;        /**< MOSI pin (board: pin_spi1_sdi on HT-15 SPI1) */
    u8 spi_pin_miso;        /**< MISO pin (board: pin_spi1_sdo on HT-15 SPI1) */
    u8 spi_pin_sck;         /**< SCK pin */
    u8 spi_pin_cs;          /**< CS pin, active low */
    u32 spi_baudrate;       /**< SPI clock frequency in Hz */
    bool8 spi_shared;       /**< If true, SPI is expected already initialized (shared bus) */
} mx25_config_t;

typedef struct {
    mx25_config_t config;
    bool8 initialized;
    bool8 addr_4byte;       /**< true after EN4B; required for full 32 MiB space */
    u8 manufacturer_id;     /**< JEDEC byte 0 */
    u8 memory_type;         /**< JEDEC byte 1 */
    u8 memory_density;      /**< JEDEC byte 2 */
    u32 capacity_bytes;
} mx25_state_t;

/* JEDEC / size helpers */
#define MX25_JEDEC_MACRONIX          0xC2u
#define MX25_JEDEC_TYPE_SERIAL_NOR   0x20u
#define MX25_JEDEC_DENSITY_256MBIT   0x19u
#define MX25_CAPACITY_BYTES          (32u * 1024u * 1024u)
#define MX25_PAGE_SIZE               256u
#define MX25_SECTOR_SIZE             (4u * 1024u)
#define MX25_BLOCK_SIZE              (64u * 1024u)

/* Standard SPI NOR op-codes used by this driver */
typedef enum {
    MX25_CMD_WRDI       = 0x04, /* Write disable */
    MX25_CMD_RDSR       = 0x05, /* Read status register */
    MX25_CMD_WREN       = 0x06, /* Write enable */
    MX25_CMD_READ       = 0x03, /* Read data (address width depends on EN4B) */
    MX25_CMD_FAST_READ  = 0x0B, /* Fast read + 1 dummy byte */
    MX25_CMD_PP         = 0x02, /* Page program */
    MX25_CMD_SE         = 0x20, /* 4 KiB sector erase */
    MX25_CMD_BE_64K     = 0xD8, /* 64 KiB block erase */
    MX25_CMD_CE         = 0xC7, /* Chip erase */
    MX25_CMD_RDID       = 0x9F, /* JEDEC ID */
    MX25_CMD_EN4B       = 0xB7, /* Enter 4-byte address mode */
    MX25_CMD_EX4B       = 0xE9, /* Exit 4-byte address mode */
    MX25_CMD_RDSCUR     = 0x2B, /* Read security register (optional) */
} mx25_cmd_t;

/* Status register bits (RDSR) */
#define MX25_SR_WIP   (1u << 0) /* Write in progress */
#define MX25_SR_WEL   (1u << 1) /* Write enable latch */
#define MX25_SR_BP0   (1u << 2)
#define MX25_SR_BP1   (1u << 3)
#define MX25_SR_BP2   (1u << 4)
#define MX25_SR_BP3   (1u << 5)
#define MX25_SR_QE    (1u << 6) /* Quad enable (not used; board is 1-1-1 SPI) */
#define MX25_SR_SRWD  (1u << 7)

/**
 * @brief Initialize CS, optional SPI pins, probe JEDEC ID, enter 4-byte mode.
 *
 * If config.spi_shared is false: inits the SPI peripheral and MOSI/MISO/SCK
 * pinmux. If true: assumes SPI is already up (HT-15 SPI1 with display/SD);
 * only owns pin_cs. Fills manufacturer_id / memory_type / memory_density /
 * capacity_bytes from RDID.
 *
 * @param dev  Flash state; config fields must be filled by caller first.
 * @return     MX25_ERROR_SUCCESS, MX25_ERROR_ID_MISMATCH (still usable if
 *             JEDEC read worked), or param/timeout errors.
 */
mx25_error_t mx25_init(mx25_state_t *dev);

/**
 * @brief Deselect CS, exit 4-byte mode, optionally deinit non-shared SPI.
 *
 * Safe no-op if dev is null or not initialized.
 *
 * @param dev  Flash state from mx25_init.
 */
void mx25_deinit(mx25_state_t *dev);

/**
 * @brief Read JEDEC ID (RDID 0x9F) and cache it on dev.
 *
 * Also derives capacity_bytes from the density byte when it looks valid.
 * Optional out pointers may be null.
 *
 * @param dev           Initialized flash state.
 * @param manufacturer  Out: JEDEC byte 0, or null.
 * @param type          Out: JEDEC byte 1, or null.
 * @param density       Out: JEDEC byte 2, or null.
 * @return              MX25_ERROR_SUCCESS or param / not-init.
 */
mx25_error_t mx25_read_jedec_id(mx25_state_t *dev, u8 *manufacturer, u8 *type, u8 *density);

/**
 * @brief True if cached JEDEC matches Macronix MX25L25645 (C2 20 19).
 *
 * @param dev  Flash state (IDs from init / read_jedec_id).
 * @return     1 if match, 0 otherwise (including null dev).
 */
bool8 mx25_id_matches_expected(const mx25_state_t *dev);

/**
 * @brief Read status register (RDSR). Bit0 = WIP (write in progress).
 *
 * @param dev     Initialized flash state.
 * @param status  Out: status register byte (must be non-null).
 * @return        MX25_ERROR_SUCCESS or param / not-init.
 */
mx25_error_t mx25_read_status(mx25_state_t *dev, u8 *status);

/**
 * @brief True while a program/erase is still running (status WIP set).
 *
 * On status read failure, returns busy (1) so callers stall safely.
 *
 * @param dev  Initialized flash state.
 * @return     1 if busy or unreadable, 0 if idle.
 */
bool8 mx25_is_busy(mx25_state_t *dev);

/**
 * @brief Poll WIP until clear or timeout_ms elapses.
 *
 * @param dev         Initialized flash state.
 * @param timeout_ms  Max wait in milliseconds.
 * @return            MX25_ERROR_SUCCESS or MX25_ERROR_TIMEOUT / param / not-init.
 */
mx25_error_t mx25_wait_ready(mx25_state_t *dev, u32 timeout_ms);

/**
 * @brief Fast-read len bytes starting at address into buf.
 *
 * Waits for ready first. Uses 4-byte address after init. Does not erase
 * or program. address+len must not exceed capacity when known.
 *
 * @param dev      Initialized flash state.
 * @param address  Byte offset in flash.
 * @param buf      Destination buffer (len bytes).
 * @param len      Byte count (must be > 0).
 * @return         MX25_ERROR_SUCCESS or param / not-init / timeout.
 */
mx25_error_t mx25_read(mx25_state_t *dev, u32 address, u8 *buf, u32 len);

/**
 * @brief Program up to one page (256 B). Does NOT erase first.
 *
 * NOR flash only clears bits 1->0 on program; erase (1s) required first.
 * address+len must stay inside a single 256-byte page or returns ALIGN.
 *
 * @param dev      Initialized flash state.
 * @param address  Start offset (any byte within a page).
 * @param buf      Source data.
 * @param len      1..256, no page wrap.
 * @return         MX25_ERROR_SUCCESS, ALIGN, or other errors.
 */
mx25_error_t mx25_page_program(mx25_state_t *dev, u32 address, const u8 *buf, u32 len);

/**
 * @brief Program an arbitrary length by splitting into page programs.
 *
 * Does NOT erase. Region must already be 0xFF (erased) where bits need to
 * go 0. Prefer mx25_write_erase when the range needs a fresh erase.
 *
 * @param dev      Initialized flash state.
 * @param address  Start offset.
 * @param buf      Source data.
 * @param len      Byte count (must be > 0).
 * @return         First error from page_program, or SUCCESS.
 */
mx25_error_t mx25_write(mx25_state_t *dev, u32 address, const u8 *buf, u32 len);

/**
 * @brief Erase the 4 KiB sector containing address (aligns down).
 *
 * Blocks until done or timeout (~2 s budget). Destroys the whole sector.
 *
 * @param dev      Initialized flash state.
 * @param address  Any byte inside the target sector.
 * @return         MX25_ERROR_SUCCESS or param / not-init / timeout.
 */
mx25_error_t mx25_sector_erase(mx25_state_t *dev, u32 address);

/**
 * @brief Erase the 64 KiB block containing address (aligns down).
 *
 * Larger/faster than many sector erases when the range is block-aligned.
 *
 * @param dev      Initialized flash state.
 * @param address  Any byte inside the target block.
 * @return         MX25_ERROR_SUCCESS or param / not-init / timeout.
 */
mx25_error_t mx25_block_erase(mx25_state_t *dev, u32 address);

/**
 * @brief Erase the entire chip. Slow; can take minutes.
 *
 * Prefer sector/block/range erase for normal use. 180 s wait budget.
 *
 * @param dev  Initialized flash state.
 * @return     MX25_ERROR_SUCCESS or param / not-init / timeout.
 */
mx25_error_t mx25_chip_erase(mx25_state_t *dev);

/**
 * @brief Erase every sector/block covering [address, address+len).
 *
 * Aligns start down to a 4 KiB sector. Uses 64 KiB block erase when the
 * remaining range is block-aligned and at least one full block long.
 *
 * @param dev      Initialized flash state.
 * @param address  First byte of the logical range.
 * @param len      Length in bytes (must be > 0).
 * @return         MX25_ERROR_SUCCESS or first erase error / overflow.
 */
mx25_error_t mx25_erase_range(mx25_state_t *dev, u32 address, u32 len);

/**
 * @brief Erase the range covering [address, address+len), then program buf.
 *
 * Convenience for whole-record rewrites. Erase granularity is still
 * sector/block - neighboring data in those units is wiped too.
 *
 * @param dev      Initialized flash state.
 * @param address  Start offset to write.
 * @param buf      Source data (len bytes).
 * @param len      Byte count.
 * @return         Erase or write error, or SUCCESS.
 */
mx25_error_t mx25_write_erase(mx25_state_t *dev, u32 address, const u8 *buf, u32 len);

#ifdef __cplusplus
}
#endif

#if defined(PICO_MX25L25645_IMPLEMENTATION)

#include "hardware/spi.h"
#include "hardware/gpio.h"
#include "pico/time.h"

/* ----- private SPI helpers (same CS polarity pattern as rfmodule) ----- */

/**
 * @brief Drive CS pin. high=1 deselects (idle), high=0 selects (active low).
 */
static void _mx25_set_cs(mx25_state_t *dev, bool8 high){
    gpio_put(dev->config.spi_pin_cs, high); /* active low CS */
}

/**
 * @brief Assert CS (start transaction).
 */
static void _mx25_select(mx25_state_t *dev){
    /* Shared SPI1 with 3-wire e-ink (9-bit). Claim 8-bit before every xfer. */
    spi_set_format(dev->config.spi_port, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
    if(dev->config.spi_baudrate && spi_get_baudrate(dev->config.spi_port) != dev->config.spi_baudrate){
        spi_set_baudrate(dev->config.spi_port, dev->config.spi_baudrate);
    }
    _mx25_set_cs(dev, 0);
}

/**
 * @brief Deassert CS (end transaction).
 */
static void _mx25_deselect(mx25_state_t *dev){
    _mx25_set_cs(dev, 1);
}

/**
 * @brief Clock out 3- or 4-byte address depending on dev->addr_4byte.
 *
 * Must be called with CS already asserted, after the opcode byte.
 */
static void _mx25_tx_addr(mx25_state_t *dev, u32 address){
    u8 a[4];
    if(dev->addr_4byte){
        a[0] = (u8)((address >> 24) & 0xFF);
        a[1] = (u8)((address >> 16) & 0xFF);
        a[2] = (u8)((address >>  8) & 0xFF);
        a[3] = (u8)((address      ) & 0xFF);
        spi_write_blocking(dev->config.spi_port, a, 4);
    }else{
        a[0] = (u8)((address >> 16) & 0xFF);
        a[1] = (u8)((address >>  8) & 0xFF);
        a[2] = (u8)((address      ) & 0xFF);
        spi_write_blocking(dev->config.spi_port, a, 3);
    }
}

/**
 * @brief Issue WREN so the next program/erase is accepted.
 */
static mx25_error_t _mx25_write_enable(mx25_state_t *dev){
    u8 cmd = (u8)MX25_CMD_WREN;
    _mx25_select(dev);
    spi_write_blocking(dev->config.spi_port, &cmd, 1);
    _mx25_deselect(dev);
    return MX25_ERROR_SUCCESS;
}

/**
 * @brief Issue a single-byte command with no address/data payload.
 */
static mx25_error_t _mx25_cmd_only(mx25_state_t *dev, u8 cmd){
    _mx25_select(dev);
    spi_write_blocking(dev->config.spi_port, &cmd, 1);
    _mx25_deselect(dev);
    return MX25_ERROR_SUCCESS;
}

/**
 * @brief Read status register (RDSR). Bit0 = WIP (write in progress).
 *
 * @param dev     Initialized flash state.
 * @param status  Out: status register byte (must be non-null).
 * @return        MX25_ERROR_SUCCESS or param / not-init.
 */
mx25_error_t mx25_read_status(mx25_state_t *dev, u8 *status){
    if(!dev || !status) return MX25_ERROR_INVALID_PARAM;
    if(!dev->initialized) return MX25_ERROR_NOT_INIT;
    u8 cmd = (u8)MX25_CMD_RDSR;
    u8 sr = 0;
    _mx25_select(dev);
    spi_write_blocking(dev->config.spi_port, &cmd, 1);
    spi_read_blocking(dev->config.spi_port, 0, &sr, 1);
    _mx25_deselect(dev);
    *status = sr;
    return MX25_ERROR_SUCCESS;
}

/**
 * @brief True while a program/erase is still running (status WIP set).
 *
 * On status read failure, returns busy (1) so callers stall safely.
 *
 * @param dev  Initialized flash state.
 * @return     1 if busy or unreadable, 0 if idle.
 */
bool8 mx25_is_busy(mx25_state_t *dev){
    u8 sr = 0;
    if(mx25_read_status(dev, &sr) != MX25_ERROR_SUCCESS) return 1;
    return (sr & MX25_SR_WIP) != 0;
}

/**
 * @brief Poll WIP until clear or timeout_ms elapses.
 *
 * @param dev         Initialized flash state.
 * @param timeout_ms  Max wait in milliseconds.
 * @return            MX25_ERROR_SUCCESS or MX25_ERROR_TIMEOUT / param / not-init.
 */
mx25_error_t mx25_wait_ready(mx25_state_t *dev, u32 timeout_ms){
    if(!dev) return MX25_ERROR_INVALID_PARAM;
    if(!dev->initialized) return MX25_ERROR_NOT_INIT;
    absolute_time_t deadline = make_timeout_time_ms(timeout_ms);
    while(mx25_is_busy(dev)){
        if(absolute_time_diff_us(get_absolute_time(), deadline) <= 0){
            return MX25_ERROR_TIMEOUT;
        }
        tight_loop_contents();
        sleep_us(50);
    }
    return MX25_ERROR_SUCCESS;
}

/**
 * @brief Read JEDEC ID (RDID 0x9F) and cache it on dev.
 *
 * Also derives capacity_bytes from the density byte when it looks valid.
 * Optional out pointers may be null.
 *
 * @param dev           Initialized flash state.
 * @param manufacturer  Out: JEDEC byte 0, or null.
 * @param type          Out: JEDEC byte 1, or null.
 * @param density       Out: JEDEC byte 2, or null.
 * @return              MX25_ERROR_SUCCESS or param / not-init.
 */
mx25_error_t mx25_read_jedec_id(mx25_state_t *dev, u8 *manufacturer, u8 *type, u8 *density){
    if(!dev) return MX25_ERROR_INVALID_PARAM;
    if(!dev->initialized) return MX25_ERROR_NOT_INIT;
    u8 cmd = (u8)MX25_CMD_RDID;
    u8 id[3] = {0};
    _mx25_select(dev);
    spi_write_blocking(dev->config.spi_port, &cmd, 1);
    spi_read_blocking(dev->config.spi_port, 0, id, 3);
    _mx25_deselect(dev);
    dev->manufacturer_id = id[0];
    dev->memory_type = id[1];
    dev->memory_density = id[2];
    /* JEDEC density byte N is log2(capacity_bytes) (Macronix/Winbond-style; 0x19 -> 32MiB). */
    if(id[2] >= 0x14 && id[2] <= 0x1C){
        dev->capacity_bytes = 1u << id[2];
    }else{
        dev->capacity_bytes = 0;
    }
    if(manufacturer) *manufacturer = id[0];
    if(type) *type = id[1];
    if(density) *density = id[2];
    return MX25_ERROR_SUCCESS;
}

/**
 * @brief True if cached JEDEC matches Macronix MX25L25645 (C2 20 19).
 *
 * @param dev  Flash state (IDs from init / read_jedec_id).
 * @return     1 if match, 0 otherwise (including null dev).
 */
bool8 mx25_id_matches_expected(const mx25_state_t *dev){
    if(!dev) return 0;
    return dev->manufacturer_id == MX25_JEDEC_MACRONIX
        && dev->memory_type == MX25_JEDEC_TYPE_SERIAL_NOR
        && dev->memory_density == MX25_JEDEC_DENSITY_256MBIT;
}

/**
 * @brief Initialize CS, optional SPI pins, probe JEDEC ID, enter 4-byte mode.
 *
 * If config.spi_shared is false: inits the SPI peripheral and MOSI/MISO/SCK
 * pinmux. If true: assumes SPI is already up (HT-15 SPI1 with display/SD);
 * only owns pin_cs. Fills manufacturer_id / memory_type / memory_density /
 * capacity_bytes from RDID.
 *
 * @param dev  Flash state; config fields must be filled by caller first.
 * @return     MX25_ERROR_SUCCESS, MX25_ERROR_ID_MISMATCH (still usable if
 *             JEDEC read worked), or param/timeout errors.
 */
mx25_error_t mx25_init(mx25_state_t *dev){
    if(!dev) return MX25_ERROR_INVALID_PARAM;
    if(!dev->config.spi_port) return MX25_ERROR_INVALID_PARAM;

    /* init SPI peripheral if not shared; always mux data pins (display path often skips MISO) */
    if(!dev->config.spi_shared){
        spi_init(dev->config.spi_port, dev->config.spi_baudrate ? dev->config.spi_baudrate : (8 * MHZ));
        spi_set_format(dev->config.spi_port, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
    }else if(dev->config.spi_baudrate){
        /* shared bus: only adjust baud if caller asked for a specific rate */
        if(spi_get_baudrate(dev->config.spi_port) != dev->config.spi_baudrate){
            spi_set_baudrate(dev->config.spi_port, dev->config.spi_baudrate);
        }
        spi_set_format(dev->config.spi_port, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
    }
    /* MOSI/MISO/SCK: required even when spi_shared. HT-15 display init only sets MOSI+SCK. */
    gpio_set_function(dev->config.spi_pin_mosi, GPIO_FUNC_SPI);
    gpio_set_function(dev->config.spi_pin_miso, GPIO_FUNC_SPI);
    gpio_set_function(dev->config.spi_pin_sck,  GPIO_FUNC_SPI);

    gpio_init(dev->config.spi_pin_cs);
    gpio_set_dir(dev->config.spi_pin_cs, GPIO_OUT);
    gpio_put(dev->config.spi_pin_cs, 1); /* deselect */

    dev->initialized = 1;
    dev->addr_4byte = 0;
    dev->manufacturer_id = 0;
    dev->memory_type = 0;
    dev->memory_density = 0;
    dev->capacity_bytes = 0;

    /* release any stuck WIP from a previous incomplete cycle before ID */
    (void)mx25_wait_ready(dev, 500);

    mx25_error_t err = mx25_read_jedec_id(dev, 0, 0, 0);
    if(err != MX25_ERROR_SUCCESS){
        dev->initialized = 0;
        return err;
    }

    /* 32 MiB needs 4-byte addressing */
    _mx25_cmd_only(dev, (u8)MX25_CMD_EN4B);
    dev->addr_4byte = 1;

    if(!mx25_id_matches_expected(dev)){
        /* still usable if JEDEC is readable, but flag mismatch for caller */
        return MX25_ERROR_ID_MISMATCH;
    }
    return MX25_ERROR_SUCCESS;
}

/**
 * @brief Deselect CS, exit 4-byte mode, optionally deinit non-shared SPI.
 *
 * Safe no-op if dev is null or not initialized.
 *
 * @param dev  Flash state from mx25_init.
 */
void mx25_deinit(mx25_state_t *dev){
    if(!dev || !dev->initialized) return;
    if(dev->addr_4byte){
        _mx25_cmd_only(dev, (u8)MX25_CMD_EX4B);
        dev->addr_4byte = 0;
    }
    _mx25_deselect(dev);
    if(!dev->config.spi_shared){
        spi_deinit(dev->config.spi_port);
    }
    dev->initialized = 0;
}

/**
 * @brief Fast-read len bytes starting at address into buf.
 *
 * Waits for ready first. Uses 4-byte address after init. Does not erase
 * or program. address+len must not exceed capacity when known.
 *
 * @param dev      Initialized flash state.
 * @param address  Byte offset in flash.
 * @param buf      Destination buffer (len bytes).
 * @param len      Byte count (must be > 0).
 * @return         MX25_ERROR_SUCCESS or param / not-init / timeout.
 */
mx25_error_t mx25_read(mx25_state_t *dev, u32 address, u8 *buf, u32 len){
    if(!dev || !buf || len == 0) return MX25_ERROR_INVALID_PARAM;
    if(!dev->initialized) return MX25_ERROR_NOT_INIT;
    if(dev->capacity_bytes && (address + len) > dev->capacity_bytes) return MX25_ERROR_INVALID_PARAM;

    mx25_error_t err = mx25_wait_ready(dev, 1000);
    if(err != MX25_ERROR_SUCCESS) return err;

    u8 cmd = (u8)MX25_CMD_FAST_READ;
    _mx25_select(dev);
    spi_write_blocking(dev->config.spi_port, &cmd, 1);
    _mx25_tx_addr(dev, address);
    u8 dummy = 0xFF;
    spi_write_blocking(dev->config.spi_port, &dummy, 1); /* FAST_READ dummy clock */
    spi_read_blocking(dev->config.spi_port, 0, buf, len);
    _mx25_deselect(dev);
    return MX25_ERROR_SUCCESS;
}

/**
 * @brief Program up to one page (256 B). Does NOT erase first.
 *
 * NOR flash only clears bits 1->0 on program; erase (1s) required first.
 * address+len must stay inside a single 256-byte page or returns ALIGN.
 *
 * @param dev      Initialized flash state.
 * @param address  Start offset (any byte within a page).
 * @param buf      Source data.
 * @param len      1..256, no page wrap.
 * @return         MX25_ERROR_SUCCESS, ALIGN, or other errors.
 */
mx25_error_t mx25_page_program(mx25_state_t *dev, u32 address, const u8 *buf, u32 len){
    if(!dev || !buf || len == 0) return MX25_ERROR_INVALID_PARAM;
    if(!dev->initialized) return MX25_ERROR_NOT_INIT;
    if(len > MX25_PAGE_SIZE) return MX25_ERROR_INVALID_PARAM;
    /* must not wrap within the 256-byte page */
    if( ((address & (MX25_PAGE_SIZE - 1)) + len) > MX25_PAGE_SIZE ) return MX25_ERROR_ALIGN;
    if(dev->capacity_bytes && (address + len) > dev->capacity_bytes) return MX25_ERROR_INVALID_PARAM;

    mx25_error_t err = mx25_wait_ready(dev, 1000);
    if(err != MX25_ERROR_SUCCESS) return err;

    _mx25_write_enable(dev);

    u8 cmd = (u8)MX25_CMD_PP;
    _mx25_select(dev);
    spi_write_blocking(dev->config.spi_port, &cmd, 1);
    _mx25_tx_addr(dev, address);
    spi_write_blocking(dev->config.spi_port, buf, len);
    _mx25_deselect(dev);

    /* page program typical < 1 ms; allow headroom */
    return mx25_wait_ready(dev, 50);
}

/**
 * @brief Program an arbitrary length by splitting into page programs.
 *
 * Does NOT erase. Region must already be 0xFF (erased) where bits need to
 * go 0. Prefer mx25_write_erase when the range needs a fresh erase.
 *
 * @param dev      Initialized flash state.
 * @param address  Start offset.
 * @param buf      Source data.
 * @param len      Byte count (must be > 0).
 * @return         First error from page_program, or SUCCESS.
 */
mx25_error_t mx25_write(mx25_state_t *dev, u32 address, const u8 *buf, u32 len){
    if(!dev || !buf || len == 0) return MX25_ERROR_INVALID_PARAM;
    if(!dev->initialized) return MX25_ERROR_NOT_INIT;

    u32 offset = 0;
    while(offset < len){
        u32 page_off = (address + offset) & (MX25_PAGE_SIZE - 1);
        u32 chunk = MX25_PAGE_SIZE - page_off;
        if(chunk > (len - offset)) chunk = len - offset;
        mx25_error_t err = mx25_page_program(dev, address + offset, buf + offset, chunk);
        if(err != MX25_ERROR_SUCCESS) return err;
        offset += chunk;
    }
    return MX25_ERROR_SUCCESS;
}

/**
 * @brief Erase the 4 KiB sector containing address (aligns down).
 *
 * Blocks until done or timeout (~2 s budget). Destroys the whole sector.
 *
 * @param dev      Initialized flash state.
 * @param address  Any byte inside the target sector.
 * @return         MX25_ERROR_SUCCESS or param / not-init / timeout.
 */
mx25_error_t mx25_sector_erase(mx25_state_t *dev, u32 address){
    if(!dev) return MX25_ERROR_INVALID_PARAM;
    if(!dev->initialized) return MX25_ERROR_NOT_INIT;
    if(dev->capacity_bytes && address >= dev->capacity_bytes) return MX25_ERROR_INVALID_PARAM;

    address &= ~(MX25_SECTOR_SIZE - 1);

    mx25_error_t err = mx25_wait_ready(dev, 1000);
    if(err != MX25_ERROR_SUCCESS) return err;

    _mx25_write_enable(dev);
    u8 cmd = (u8)MX25_CMD_SE;
    _mx25_select(dev);
    spi_write_blocking(dev->config.spi_port, &cmd, 1);
    _mx25_tx_addr(dev, address);
    _mx25_deselect(dev);

    /* 4 KiB sector erase can be tens-hundreds of ms */
    return mx25_wait_ready(dev, 2000);
}

/**
 * @brief Erase the 64 KiB block containing address (aligns down).
 *
 * Larger/faster than many sector erases when the range is block-aligned.
 *
 * @param dev      Initialized flash state.
 * @param address  Any byte inside the target block.
 * @return         MX25_ERROR_SUCCESS or param / not-init / timeout.
 */
mx25_error_t mx25_block_erase(mx25_state_t *dev, u32 address){
    if(!dev) return MX25_ERROR_INVALID_PARAM;
    if(!dev->initialized) return MX25_ERROR_NOT_INIT;
    if(dev->capacity_bytes && address >= dev->capacity_bytes) return MX25_ERROR_INVALID_PARAM;

    address &= ~(MX25_BLOCK_SIZE - 1);

    mx25_error_t err = mx25_wait_ready(dev, 1000);
    if(err != MX25_ERROR_SUCCESS) return err;

    _mx25_write_enable(dev);
    u8 cmd = (u8)MX25_CMD_BE_64K;
    _mx25_select(dev);
    spi_write_blocking(dev->config.spi_port, &cmd, 1);
    _mx25_tx_addr(dev, address);
    _mx25_deselect(dev);

    return mx25_wait_ready(dev, 5000);
}

/**
 * @brief Erase the entire chip. Slow; can take minutes.
 *
 * Prefer sector/block/range erase for normal use. 180 s wait budget.
 *
 * @param dev  Initialized flash state.
 * @return     MX25_ERROR_SUCCESS or param / not-init / timeout.
 */
mx25_error_t mx25_chip_erase(mx25_state_t *dev){
    if(!dev) return MX25_ERROR_INVALID_PARAM;
    if(!dev->initialized) return MX25_ERROR_NOT_INIT;

    mx25_error_t err = mx25_wait_ready(dev, 1000);
    if(err != MX25_ERROR_SUCCESS) return err;

    _mx25_write_enable(dev);
    _mx25_cmd_only(dev, (u8)MX25_CMD_CE);

    /* full-chip erase is long - minutes possible on large NOR; 180s budget */
    return mx25_wait_ready(dev, 180000);
}

/**
 * @brief Erase every sector/block covering [address, address+len).
 *
 * Aligns start down to a 4 KiB sector. Uses 64 KiB block erase when the
 * remaining range is block-aligned and at least one full block long.
 *
 * @param dev      Initialized flash state.
 * @param address  First byte of the logical range.
 * @param len      Length in bytes (must be > 0).
 * @return         MX25_ERROR_SUCCESS or first erase error / overflow.
 */
mx25_error_t mx25_erase_range(mx25_state_t *dev, u32 address, u32 len){
    if(!dev || len == 0) return MX25_ERROR_INVALID_PARAM;
    if(!dev->initialized) return MX25_ERROR_NOT_INIT;

    u32 start = address & ~(MX25_SECTOR_SIZE - 1);
    u32 end = address + len;
    if(end < address) return MX25_ERROR_INVALID_PARAM; /* overflow */

    while(start < end){
        /* prefer 64K block when aligned and range covers a full block */
        if( ((start & (MX25_BLOCK_SIZE - 1)) == 0) && ((end - start) >= MX25_BLOCK_SIZE) ){
            mx25_error_t err = mx25_block_erase(dev, start);
            if(err != MX25_ERROR_SUCCESS) return err;
            start += MX25_BLOCK_SIZE;
        }else{
            mx25_error_t err = mx25_sector_erase(dev, start);
            if(err != MX25_ERROR_SUCCESS) return err;
            start += MX25_SECTOR_SIZE;
        }
    }
    return MX25_ERROR_SUCCESS;
}

/**
 * @brief Erase the range covering [address, address+len), then program buf.
 *
 * Convenience for whole-record rewrites. Erase granularity is still
 * sector/block - neighboring data in those units is wiped too.
 *
 * @param dev      Initialized flash state.
 * @param address  Start offset to write.
 * @param buf      Source data (len bytes).
 * @param len      Byte count.
 * @return         Erase or write error, or SUCCESS.
 */
mx25_error_t mx25_write_erase(mx25_state_t *dev, u32 address, const u8 *buf, u32 len){
    mx25_error_t err = mx25_erase_range(dev, address, len);
    if(err != MX25_ERROR_SUCCESS) return err;
    return mx25_write(dev, address, buf, len);
}

#endif /* PICO_MX25L25645_IMPLEMENTATION */

#endif /* PICO_MX25L25645_H */
