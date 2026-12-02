from pathlib import Path

p = Path(r"C:\Users\ben\Documents\Arkos\HT-15_firmware\ht15.h")
text = p.read_text(encoding="utf-8")
# normalize newlines for matching
text_n = text.replace("\r\n", "\n")

old = '''static void flash_test(void){
    u8 rnd = (u8)get_rand_32();
    if(rnd == 0) rnd = 0xA5; /* avoid wrote-0/read-0 false pass */

    spi1_ensure_pins(); /* MISO can be lost if something remuxes pins */

    mx25_error_t err = mx25_write_erase(&extflash_state, 0, &rnd, 1);
    if(err != MX25_ERROR_SUCCESS){
        printf("flash write_erase failed: %d (rnd=%u)\n", (int)err, (unsigned)rnd);
        return;
    }

    u8 data_read = 0xFF;
    err = mx25_read(&extflash_state, 0, &data_read, 1);
    if(err != MX25_ERROR_SUCCESS){
        printf("flash read failed: %d\n", (int)err);
        return;
    }
    printf("flash test rnd=%u read=%u %s\n",
           (unsigned)rnd, (unsigned)data_read,
           (data_read == rnd) ? "OK" : "MISMATCH");
}
'''

new = r'''/* One-shot bring-up suite for MX25 — not a forever main-loop burn-in. */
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
'''

if old not in text_n:
    raise SystemExit("old flash_test block not found")

text_n = text_n.replace(old, new, 1)

# Run once after flash_init as well as loop (loop is no-op after first)
marker = 'printf("initalize onboard flash\n");\n    flash_init();'
hook = marker + '\n    flash_test(); /* one-shot MX25 suite */'
if marker in text_n and 'flash_test(); /* one-shot' not in text_n:
    text_n = text_n.replace(marker, hook, 1)
    print("hooked after flash_init")
else:
    print("hook skip or already present")

p.write_text(text_n.replace("\n", "\r\n"), encoding="utf-8")
print("ok", p.stat().st_size)
