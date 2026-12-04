/*
 * ssu_can_update.c - CAN -> RAM -> RS485 update of the shunt. See ssu_can_update.h.
 */
#include "DSP28x_Project.h"
#include "main_data.h"
#if (SHUNT_FLASH_EN == 1)
#include "ssu_can_update.h"

/* Image buffer: one byte per word (C28x has no 8-bit type), 7680 words.
 * VEGA BMS: the linker file ETX_BMS.cmd already has an EMPTY section
 * "DMARAML5" in RAML5 (8K words, 0xC000) - the image goes there, so the
 * BMS linker file does not need to change. To use another RAM block, change
 * the section name here (and give it a free RAM block in the .cmd file). */
#ifdef __TI_COMPILER_VERSION__
#pragma DATA_SECTION(ssu_image, "DMARAML5")
#endif
static uint16_t ssu_image[SSU_MAX_IMAGE];

static const SSU_Config *cfg;
static uint16_t state;
static uint16_t img_size, img_crc, next_off;
static uint16_t nack_sent;          /* one OFFSET NACK per wrong-offset streak */
static uint16_t last_result;        /* last APPLY result code                  */

/* RX queue: written by SSU_onCanRx (ISR), read by SSU_task (main loop) */
static volatile uint16_t q_head, q_tail;
static uint16_t q_type[SSU_RX_QUEUE];
static uint16_t q_dlc[SSU_RX_QUEUE];
static uint16_t q_data[SSU_RX_QUEUE][8];

/* ------------------------------------------------------------------ helpers */
static uint16_t le16(const uint16_t *p)
{
    return (uint16_t)((p[0] & 0xFFu) | ((p[1] & 0xFFu) << 8));
}

static void ack(uint16_t code, uint16_t type, uint16_t i0, uint16_t i1,
                uint16_t i2, uint16_t i3, uint16_t i4)
{
    uint16_t d[8];
    d[0] = 0xFFu;
    d[1] = code & 0xFFu;
    d[2] = type & 0xFFu;
    d[3] = i0 & 0xFFu;
    d[4] = i1 & 0xFFu;
    d[5] = i2 & 0xFFu;
    d[6] = i3 & 0xFFu;
    d[7] = i4 & 0xFFu;
    cfg->can_send(SSU_ID_ACK, d, 8);
}

static void ack_next(uint16_t code)            /* DATA answer: next offset */
{
    ack(code, SSU_T_DATA, next_off & 0xFFu, next_off >> 8, 0, 0, 0);
}

static void progress(uint16_t phase, uint16_t done, uint16_t total)
{
    uint16_t d[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };
    uint16_t pct;
    if (total == 0u)
        total = 1u;
    if (phase == 1u)
        pct = (uint16_t)(((uint32_t)done * 50u) / total);          /*  0..50 % */
    else if (phase == 2u)
        pct = (uint16_t)(50u + ((uint32_t)done * 45u) / total);    /* 50..95 % */
    else
        pct = 100u;
    d[0] = phase & 0xFFu;
    d[1] = pct;
    d[2] = done & 0xFFu;
    d[3] = total & 0xFFu;
    cfg->can_send(SSU_ID_PROGRESS, d, 8);
}

/* A valid ATtiny application starts with its reset vector: RJMP (1100 kkkk ...)
 * or JMP (1001 010k kkkk 110k). Catches a wrong file / wrong start address. */
static int16_t looks_like_avr_app(void)
{
    uint16_t w = (uint16_t)((ssu_image[0] & 0xFFu) | ((ssu_image[1] & 0xFFu) << 8));
    return ((w & 0xF000u) == 0xC000u) || ((w & 0xFE0Eu) == 0x940Cu);
}

/* ------------------------------------------------------------------ requests */
static void on_handshake(void)
{
    ack(SSU_OK, SSU_T_HANDSHAKE, state, next_off & 0xFFu, next_off >> 8,
        SSU_PROTOCOL_VERSION, last_result);
    nack_sent = 0;
}

static void on_start(const uint16_t *f, uint16_t dlc)
{
    uint16_t v, i;
    if (dlc < 4u) { ack(SSU_E_LENGTH, SSU_T_START, 0, 0, 0, 0, 0); return; }
    v = le16(&f[0]);
    if (v == 0u || (v % BMSB_PAGE_SIZE) != 0u || v > SSU_MAX_IMAGE) {
        state = SSU_S_IDLE;
        ack(SSU_E_SIZE, SSU_T_START, SSU_MAX_IMAGE & 0xFFu, SSU_MAX_IMAGE >> 8, 0, 0, 0);
        return;
    }
    img_size = v;
    img_crc  = le16(&f[2]);
    next_off = 0;
    nack_sent = 0;
    for (i = 0; i < SSU_MAX_IMAGE; i++)
        ssu_image[i] = 0xFFu;
    state = SSU_S_RECEIVING;
    ack(SSU_OK, SSU_T_START, SSU_MAX_IMAGE & 0xFFu, SSU_MAX_IMAGE >> 8, 0, 0, 0);
}

static void on_data(const uint16_t *f, uint16_t dlc)
{
    uint16_t off, n, i;
    if (state != SSU_S_RECEIVING) { ack_next(SSU_E_STATE); return; }
    if (dlc < 3u)                 { ack_next(SSU_E_LENGTH); return; }
    off = le16(&f[0]);
    if (off != next_off) {
        /* lost or repeated frame: tell the sender ONCE where to continue
         * (the frames of the same burst that follow would only repeat it) */
        if (!nack_sent) {
            nack_sent = 1;
            ack_next(SSU_E_OFFSET);
        }
        return;
    }
    nack_sent = 0;
    /* bytes used from this frame: at most 6, never past the next 64-byte page
     * boundary or the image end (the rest of the 8-byte frame is padding) */
    n = (uint16_t)(dlc - 2u);
    if (n > SSU_DATA_PER_FRAME)
        n = SSU_DATA_PER_FRAME;
    i = (uint16_t)(BMSB_PAGE_SIZE - (off % BMSB_PAGE_SIZE));
    if (n > i)
        n = i;
    if (n > (uint16_t)(img_size - off))
        n = (uint16_t)(img_size - off);
    for (i = 0; i < n; i++)
        ssu_image[off + i] = f[2 + i] & 0xFFu;
    next_off = (uint16_t)(off + n);
    if ((next_off % BMSB_PAGE_SIZE) == 0u || next_off == img_size)
        ack_next(SSU_OK);                               /* one ACK per 64-byte page */
}

static void on_end(void)
{
    uint16_t c;
    if (state != SSU_S_RECEIVING || next_off != img_size) {
        ack(SSU_E_STATE, SSU_T_END, 0, 0, 0, 0, 0);
        return;
    }
    c = BMSB_crc16(ssu_image, img_size);
    if (c != img_crc) {
        state = SSU_S_IDLE;
        ack(SSU_E_CRC, SSU_T_END, c & 0xFFu, c >> 8, 0, 0, 0);
        return;
    }
    if (!looks_like_avr_app()) {
        state = SSU_S_IDLE;
        ack(SSU_E_IMAGE, SSU_T_END, c & 0xFFu, c >> 8, 0, 0, 0);
        return;
    }
    state = SSU_S_READY;
    ack(SSU_OK, SSU_T_END, c & 0xFFu, c >> 8, 0, 0, 0);
}

static void on_apply(const uint16_t *f, uint16_t dlc)
{
    BMSB_Image img;
    BMSB_Result r;

    if (state != SSU_S_READY && state != SSU_S_FAILED && state != SSU_S_DONE) {
        ack(SSU_E_STATE, SSU_T_APPLY, 0, 0, 0, 0, 0);
        return;
    }
    if (dlc < 2u) { ack(SSU_E_LENGTH, SSU_T_APPLY, 0, 0, 0, 0, 0); return; }
    if (le16(&f[0]) != img_crc) {                       /* "flash THIS image" */
        ack(SSU_E_CRC, SSU_T_APPLY, img_crc & 0xFFu, img_crc >> 8, 0, 0, 0);
        return;
    }
    if (cfg->safe_to_flash && !cfg->safe_to_flash()) {
        ack(SSU_E_NOT_SAFE, SSU_T_APPLY, 0, 0, 0, 0, 0);
        return;
    }
    ack(SSU_OK, SSU_T_APPLY, 0, 0, 0, 0, 0);            /* accepted */

    state = SSU_S_FLASHING;
    if (cfg->before_flash)
        cfg->before_flash();
    img.data  = ssu_image;
    img.start = BMSB_APP_START;
    img.size  = img_size;
    img.crc16 = img_crc;                                /* checked again inside */
    r = BMSB_update(&img, SSU_BOOT_TIMEOUT_MS, progress);
    if (cfg->after_flash)
        cfg->after_flash();

    last_result = (r == BMSB_OK) ? (uint16_t)SSU_OK : (uint16_t)(0x10u + (uint16_t)r);
    state = (r == BMSB_OK) ? SSU_S_DONE : SSU_S_FAILED;
    ack(last_result, SSU_T_APPLY, 1, 0, 0, 0, 0);       /* final result */
}

static void handle(uint16_t type, const uint16_t *f, uint16_t dlc)
{
    switch (type) {
    case SSU_T_HANDSHAKE: on_handshake();   break;
    case SSU_T_START:     on_start(f, dlc); break;
    case SSU_T_DATA:      on_data(f, dlc);  break;
    case SSU_T_END:       on_end();         break;
    case SSU_T_APPLY:     on_apply(f, dlc); break;
    default:              ack(SSU_E_TYPE, type, 0, 0, 0, 0, 0); break;
    }
}

/* ------------------------------------------------------------------ API */
void SSU_init(const SSU_Config *c)
{
    cfg = c;
    state = SSU_S_IDLE;
    img_size = img_crc = next_off = 0;
    nack_sent = 0;
    last_result = 0;
    q_head = q_tail = 0;
}

void SSU_onCanRx(uint32_t id, const uint16_t *data, uint16_t dlc)
{
    uint16_t h = q_head, i, type;
    uint16_t nh = (uint16_t)((h + 1u) % SSU_RX_QUEUE);

    if ((id & 0x1F00FFFFUL) != (((uint32_t)SSU_CAN_DEST << 8) | SSU_CAN_SRC))
        return;                                         /* not for us */
    type = (uint16_t)((id >> 16) & 0xFFu);
    if (type < SSU_T_HANDSHAKE || type > SSU_T_END)
        return;                                         /* our own 06/07, others */
    if (nh == q_tail || dlc > 8u)
        return;                                         /* queue full: drop (the
                                                           sender resends)      */
    for (i = 0; i < 8u; i++)
        q_data[h][i] = (i < dlc) ? (data[i] & 0xFFu) : 0u;
    q_type[h] = type;
    q_dlc[h]  = dlc;
    q_head = nh;
}

void SSU_task(void)
{
    if (!cfg)
        return;
    while (q_tail != q_head) {
        uint16_t t = q_tail;
        handle(q_type[t], q_data[t], q_dlc[t]);
        q_tail = (uint16_t)((t + 1u) % SSU_RX_QUEUE);
    }
}

uint16_t SSU_state(void)
{
    return state;
}

uint16_t SSU_isBusy(void)
{
    return (state == SSU_S_FLASHING) ? 1u : 0u;
}

#endif /* SHUNT_FLASH_EN */
