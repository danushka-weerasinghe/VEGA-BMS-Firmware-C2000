/*
 * bms_boot.c - master-side driver for the ATtiny824 BMS board over RS485.
 * See bms_boot.h and BMS_BOOT_README.md.
 *
 * Not re-entrant (static buffers, ~200 words): call from one task/loop only,
 * never from an interrupt.
 *
 * Bootloader protocol (STK500v1 subset, byte addresses, 115200 8N1):
 *   every command ends with 0x20, every reply is 0x14 <data...> 0x10
 *     '0' (0x30)                    GET_SYNC      -> 14 10
 *     'u' (0x75)                    READ_SIGN     -> 14 1E 93 29 10
 *     'U' (0x55) addrLo addrHi      LOAD_ADDRESS  -> 14 10
 *     'd' (0x64) 00 40 'F' 64 bytes PROG_PAGE     -> 14 10   (erase + write)
 *     't' (0x74) 00 40 'F'          READ_PAGE     -> 14 <64 bytes> 10
 *     'Q' (0x51)                    LEAVE         -> 14 10, app starts ~16 ms later
 */
#include "DSP28x_Project.h"
#include "main_data.h"
#if (SHUNT_FLASH_EN == 1)
#include "bms_boot.h"

#define STK_INSYNC   0x14u
#define STK_OK       0x10u
#define CRC_EOP      0x20u

#define T_SYNC_MS    100u     /* reply timeout for GET_SYNC                  */
#define T_CMD_MS     500u     /* reply timeout for other commands            */
#define RETRIES      3u

static const BMSB_Hal *hal;

/* ------------------------------------------------------------------ helpers */
void BMSB_init(const BMSB_Hal *h)
{
    hal = h;
}

uint16_t BMSB_crc16(const uint16_t *buf, uint16_t len)
{
    uint16_t crc = 0xFFFFu;
    uint16_t i, b;
    for (i = 0; i < len; i++) {
        crc ^= (buf[i] & 0xFFu);
        for (b = 0; b < 8u; b++)
            crc = (crc & 1u) ? (uint16_t)((crc >> 1) ^ 0xA001u) : (uint16_t)(crc >> 1);
    }
    return crc;
}

int16_t BMSB_decodeFrame(const uint16_t frame[BMSB_FRAME_LEN], BMSB_Frame *out)
{
    uint16_t crc = BMSB_crc16(frame, 6);
    /* The BMS sends the CRC high byte first (bytes 6, 7) */
    if ((frame[6] & 0xFFu) != (crc >> 8) || (frame[7] & 0xFFu) != (crc & 0xFFu))
        return 0;

    out->func = (uint16_t)(((frame[0] & 0xFFu) << 8) | (frame[1] & 0xFFu));
    out->value = 0.0f;
    out->boot_version = 0;

    if (out->func == BMSB_FC_BOOTLOADER) {
        /* B0 07 42 4C <version> 00 <crc> */
        if ((frame[2] & 0xFFu) != 0x42u || (frame[3] & 0xFFu) != 0x4Cu)
            return 0;
        out->boot_version = frame[4] & 0xFFu;
    } else {
        /* bytes 2..5 = IEEE-754 float, least significant byte first */
        union { uint32_t u; float f; } v;
        v.u = (uint32_t)(frame[2] & 0xFFu)
            | ((uint32_t)(frame[3] & 0xFFu) << 8)
            | ((uint32_t)(frame[4] & 0xFFu) << 16)
            | ((uint32_t)(frame[5] & 0xFFu) << 24);
        out->value = v.f;
    }
    return 1;
}

static void kick(void)
{
    if (hal->kick)
        hal->kick();
}

static void wait_ms(uint32_t ms)
{
    uint32_t t0 = hal->millis();
    while ((uint32_t)(hal->millis() - t0) < ms)
        kick();
}

/* Send cmd[0..n-1] + CRC_EOP; expect 14 <nreply bytes> 10. Returns 1 if OK. */
static int16_t command(const uint16_t *cmd, uint16_t n, uint16_t *reply,
                       uint16_t nreply, uint32_t timeout_ms)
{
    static uint16_t buf[4 + BMSB_PAGE_SIZE + 1];   /* static: keep C28x stack small */
    uint16_t i;
    int16_t c;

    if (n > 4u + BMSB_PAGE_SIZE)
        return 0;
    for (i = 0; i < n; i++)
        buf[i] = cmd[i] & 0xFFu;
    buf[n] = CRC_EOP;

    hal->rx_flush();                    /* drop stray bytes / old frames     */
    hal->send(buf, (uint16_t)(n + 1u)); /* HAL: no echo of our own bytes may
                                           remain in the receiver (see README) */

    /* Skip up to 3 stray bytes (our own RS485 release on an unbiased bus
     * produces one) before the INSYNC byte. */
    i = 0;
    do {
        c = hal->recv(timeout_ms);
    } while (c >= 0 && c != (int16_t)STK_INSYNC && ++i < 4u);
    if (c != (int16_t)STK_INSYNC)
        return 0;
    for (i = 0; i < nreply; i++) {
        c = hal->recv(timeout_ms);
        if (c < 0)
            return 0;
        reply[i] = (uint16_t)c;
    }
    c = hal->recv(timeout_ms);
    return (c == (int16_t)STK_OK) ? 1 : 0;
}

static int16_t sync_once(void)
{
    static const uint16_t cmd[1] = { 0x30u };
    return command(cmd, 1, 0, 0, T_SYNC_MS);
}

/* Keep sending GET_SYNC until it answers or timeout_ms passes. */
static int16_t sync_until(uint32_t timeout_ms)
{
    uint32_t t0 = hal->millis();
    do {
        if (sync_once())
            return 1;
        kick();
    } while ((uint32_t)(hal->millis() - t0) < timeout_ms);
    return 0;
}

static int16_t load_address(uint16_t addr)
{
    uint16_t cmd[3];
    cmd[0] = 0x55u;
    cmd[1] = addr & 0xFFu;
    cmd[2] = (addr >> 8) & 0xFFu;
    return command(cmd, 3, 0, 0, T_CMD_MS);
}

static int16_t write_page(uint16_t addr, const uint16_t *data)
{
    static uint16_t cmd[4 + BMSB_PAGE_SIZE];
    uint16_t i;
    if (!load_address(addr))
        return 0;
    cmd[0] = 0x64u;
    cmd[1] = 0x00u;
    cmd[2] = BMSB_PAGE_SIZE;
    cmd[3] = 'F';
    for (i = 0; i < BMSB_PAGE_SIZE; i++)
        cmd[4 + i] = data ? (data[i] & 0xFFu) : 0xFFu;   /* NULL = erase */
    return command(cmd, (uint16_t)(4u + BMSB_PAGE_SIZE), 0, 0, T_CMD_MS);
}

static int16_t read_page(uint16_t addr, uint16_t *data)
{
    uint16_t cmd[4];
    if (!load_address(addr))
        return 0;
    cmd[0] = 0x74u;
    cmd[1] = 0x00u;
    cmd[2] = BMSB_PAGE_SIZE;
    cmd[3] = 'F';
    return command(cmd, 4, data, BMSB_PAGE_SIZE, T_CMD_MS);
}

/* write with retries; after a failure re-sync (the bootloader may have reset) */
static int16_t write_page_retry(uint16_t addr, const uint16_t *data)
{
    uint16_t t;
    for (t = 0; t < RETRIES; t++) {
        if (write_page(addr, data))
            return 1;
        (void)sync_until(1000u);
    }
    return 0;
}

/* 1 = page matches, 0 = mismatch, -1 = link error */
static int16_t verify_page(uint16_t addr, const uint16_t *data)
{
    static uint16_t got[BMSB_PAGE_SIZE];
    uint16_t t, i;
    for (t = 0; t < RETRIES; t++) {
        if (read_page(addr, got)) {
            for (i = 0; i < BMSB_PAGE_SIZE; i++)
                if ((got[i] & 0xFFu) != (data[i] & 0xFFu))
                    return 0;
            return 1;
        }
        (void)sync_until(1000u);
    }
    return -1;
}

/* ------------------------------------------------------------------ API */
int16_t BMSB_isInBootloader(void)
{
    return (sync_once() || sync_once()) ? 1 : 0;
}

BMSB_Result BMSB_enterBootloader(uint32_t timeout_ms)
{
    /* All 4 bytes are outside 0x30..0x7F, so the bootloader ignores any
     * repeats that reach it after the application has reset. */
    static const uint16_t magic[4] = { 0xAAu, 0xC5u, 0xB0u, 0x07u };
    uint16_t i;

    for (i = 0; i < 6u; i++) {
        hal->send(magic, 4);
        wait_ms(60u);
    }
    return sync_until(timeout_ms) ? BMSB_OK : BMSB_ERR_NO_BOOTLOADER;
}

BMSB_Result BMSB_flash(const BMSB_Image *img, BMSB_Progress progress)
{
    static const uint16_t sig_cmd[1] = { 0x75u };
    uint16_t sig[3];
    uint16_t pages, p, ok;
    int16_t v;

    /* ---- image checks */
    if (!img || !img->data || img->start != BMSB_APP_START || img->size == 0u ||
        (img->size % BMSB_PAGE_SIZE) != 0u ||
        img->size > (uint16_t)(BMSB_FLASH_END - BMSB_APP_START))
        return BMSB_ERR_IMAGE;
    if (BMSB_crc16(img->data, img->size) != img->crc16)
        return BMSB_ERR_IMAGE;                 /* image in master flash corrupted */
    pages = (uint16_t)(img->size / BMSB_PAGE_SIZE);

    /* ---- talk to the bootloader */
    if (!sync_until(1000u))
        return BMSB_ERR_NO_BOOTLOADER;
    ok = 0;
    for (p = 0; p < RETRIES && !ok; p++)
        ok = (uint16_t)command(sig_cmd, 1, sig, 3, T_CMD_MS);
    if (!ok)
        return BMSB_ERR_LINK;
    if ((sig[0] & 0xFFu) != 0x1Eu || (sig[1] & 0xFFu) != 0x93u || (sig[2] & 0xFFu) != 0x29u)
        return BMSB_ERR_SIGNATURE;

    /* ---- 1. erase the first page: from now on the BMS has "no application"
     *         and stays in the bootloader until step 3 is complete         */
    if (!write_page_retry(BMSB_APP_START, 0))
        return BMSB_ERR_LINK;

    /* ---- 2. write, then verify, every other page */
    for (p = 1; p < pages; p++) {
        if (!write_page_retry((uint16_t)(BMSB_APP_START + p * BMSB_PAGE_SIZE),
                              &img->data[p * BMSB_PAGE_SIZE]))
            return BMSB_ERR_LINK;
        if (progress)
            progress(1, p, (uint16_t)(pages - 1u));
        kick();
    }
    for (p = 1; p < pages; p++) {
        v = verify_page((uint16_t)(BMSB_APP_START + p * BMSB_PAGE_SIZE),
                        &img->data[p * BMSB_PAGE_SIZE]);
        if (v < 0)
            return BMSB_ERR_LINK;
        if (v == 0)
            return BMSB_ERR_VERIFY;
        if (progress)
            progress(2, p, (uint16_t)(pages - 1u));
        kick();
    }

    /* ---- 3. first page last: only now the application becomes valid */
    if (!write_page_retry(BMSB_APP_START, &img->data[0]))
        return BMSB_ERR_LINK;
    v = verify_page(BMSB_APP_START, &img->data[0]);
    if (v < 0)
        return BMSB_ERR_LINK;
    if (v == 0)
        return BMSB_ERR_VERIFY;
    if (progress)
        progress(3, 1, 1);

    /* ---- 4. leave the bootloader -> application starts (~16 ms) */
    {
        static const uint16_t q[1] = { 0x51u };
        (void)command(q, 1, 0, 0, T_CMD_MS);
    }
    return BMSB_OK;
}

BMSB_Result BMSB_update(const BMSB_Image *img, uint32_t timeout_ms, BMSB_Progress progress)
{
    BMSB_Result r = BMSB_enterBootloader(timeout_ms);
    if (r != BMSB_OK)
        return r;
    return BMSB_flash(img, progress);
}

#endif /* SHUNT_FLASH_EN */
