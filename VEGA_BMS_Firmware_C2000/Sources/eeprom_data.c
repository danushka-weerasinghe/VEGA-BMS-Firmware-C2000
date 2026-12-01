/**
 * @file    eeprom_data.c
 * @brief   EEPROM data records: config record, SOC log, energy log, health bytes.
 * @details Parts (same order in eeprom_data.h and eeprom_data.c):
 *            1. Config record (A/B copies) (was eeprom_config_rec.c/.h)
 *            2. SOC log (was eeprom_soc.c/.h)
 *            3. Charged energy log (was eeprom_energy.c/.h)
 *            4. EEPROM health bytes (0x35 page 6) (was eeprom_health.c/.h)
 *          Descriptions: see eeprom_data.h.
 * @author  Danushka Weerasinghe
 * @date    2026-11-18
 */

/* System includes -----------------------------------------------------------*/
#include <stdint.h>

/* Hardware includes ---------------------------------------------------------*/
#include "DSP28x_Project.h"         /* Uint8, Uint16, Uint32, int16, CpuTimer0, DELAY_US */

/* Own includes --------------------------------------------------------------*/
#include "eeprom_data.h"
#include "eeprom_core.h"            /* access layer, bad-page map, rings, wear-level logs */

/* Private defines -----------------------------------------------------------*/
/* -- Config record (A/B copies) -- */
#define CFG_ADDR_A                  EEP_ADDR(0x54U, 0x03U, 0x00U)   /**< Copy A: block 0x54 page 3 */
#define CFG_ADDR_B                  EEP_ADDR(0x54U, 0x04U, 0x00U)   /**< Copy B: block 0x54 page 4 */
#define CFG_REC_ID                  0x01C5U /**< Record id 0xC5 + version 0x01 (bytes C5 01) */
#define CFG_REC_LEN                 30U     /**< Record length, bytes */
#define CFG_CRC_POS                 28U     /**< CRC position = bytes covered by the CRC */
#define CFG_READ_TRIES              3U      /**< Read attempts per copy */

/* -- SOC log -- */
#define SOC_SCALE                   100.0f  /**< Stored value = SOC % x 100 */
#define SOC_RAW_MAX                 10000U  /**< 100.00 % */

/* Private function prototypes -----------------------------------------------*/
/* -- Config record (A/B copies) -- */
static Uint16 crc16(const Uint8 *d, Uint16 n);
static void   put16(Uint8 *b, Uint16 pos, Uint16 v);
static void   put32(Uint8 *b, Uint16 pos, Uint32 v);
static Uint16 get16(const Uint8 *b, Uint16 pos);
static Uint32 get32(const Uint8 *b, Uint16 pos);
static void   build(Uint8 *b, const cfg_values_t *v, Uint16 seq);
static void   parse(const Uint8 *b, cfg_values_t *v);
static Uint16 read_copy(Uint32 addr, Uint8 *b);
static Uint16 newer(Uint16 a, Uint16 b);

/* -- SOC log -- */
static void soc_to_bytes(float soc, Uint8 *d);

/* -- Charged energy log -- */
static void energy_to_bytes(Uint32 wh, Uint8 *d);

/* Global variables ----------------------------------------------------------*/
/* -- Config record (A/B copies) -- */
cfg_result_t cfg_rec_status = CFG_EMPTY;    /**< See eeprom_data.h */
Uint16 cfg_rec_seq = 0U;                    /**< See eeprom_data.h */

/* Private variables ---------------------------------------------------------*/
/* -- Config record (A/B copies) -- */
static Uint8  rec_a[CFG_REC_LEN];           /**< Copy A read at start-up */
static Uint8  rec_b[CFG_REC_LEN];           /**< Copy B read at start-up */
static Uint8  rec_tx[CFG_REC_LEN];          /**< Record to write */
static Uint16 b_first = 0U;                 /**< 1 = copy B is older: write B first on the next save */

/* -- SOC log -- */
static eep_wl_log_t soc_log = EEP_WL_LOG(EEP_WL_SOC_FIRST, EEP_WL_SOC_PAGES, EEP_WL_SOC_TAG, 2U);  /**< SOC log */

/* -- Charged energy log -- */
static eep_wl_log_t energy_log = EEP_WL_LOG(EEP_WL_ENERGY_FIRST, EEP_WL_ENERGY_PAGES, EEP_WL_ENERGY_TAG, 4U);  /**< Energy log */

/* Public functions ----------------------------------------------------------*/
/* -- Config record (A/B copies) -- */
/**
 * @brief   Load the config record at start-up.
 * @see     eeprom_data.h
 */
cfg_result_t cfg_load(cfg_values_t *out)
{
    Uint16 a_ok = read_copy(CFG_ADDR_A, rec_a);
    Uint16 b_ok = read_copy(CFG_ADDR_B, rec_b);
    Uint16 seq_a = get16(rec_a, 2U);
    Uint16 seq_b = get16(rec_b, 2U);
    const Uint8 *use;
    Uint32 fix_addr = 0UL;                  /* copy to rewrite, 0 = none */
    Uint16 i;

    if (!a_ok && !b_ok)
    {
        cfg_rec_status = CFG_EMPTY;
        return CFG_EMPTY;
    }

    if (a_ok && b_ok)
    {
        if (seq_a == seq_b)
        {
            use = rec_a;                    /* same counter: same data (CRC checked) */
        }
        else if (newer(seq_a, seq_b))
        {
            use = rec_a;
            fix_addr = CFG_ADDR_B;
        }
        else
        {
            use = rec_b;
            fix_addr = CFG_ADDR_A;
        }
    }
    else if (a_ok)
    {
        use = rec_a;
        fix_addr = CFG_ADDR_B;
    }
    else
    {
        use = rec_b;
        fix_addr = CFG_ADDR_A;
    }

    parse(use, out);
    cfg_rec_seq = get16(use, 2U);
    cfg_rec_status = CFG_OK;

    if (fix_addr != 0UL)
    {
        for (i = 0U; i < CFG_REC_LEN; i++)
        {
            rec_tx[i] = use[i];
        }
        cfg_rec_status = (eep_write_now(fix_addr, rec_tx, CFG_REC_LEN) == EEP_OK) ? CFG_REPAIRED
                                                                               : CFG_ERR_WRITE;
        b_first = (fix_addr == CFG_ADDR_B) ? 1U : 0U;   /* if the repair failed, that copy is still the older one */
    }
    return cfg_rec_status;
}

/**
 * @brief   Save the config record (non-blocking).
 * @see     eeprom_data.h
 */
cfg_result_t cfg_save(const cfg_values_t *v)
{
    Uint32 first;
    Uint32 second;

    if (!eep_idle())
    {
        return CFG_ERR_BUSY;                /* both writes must fit in the queue */
    }
    cfg_rec_seq++;
    build(rec_tx, v, cfg_rec_seq);

    first  = b_first ? CFG_ADDR_B : CFG_ADDR_A;
    second = b_first ? CFG_ADDR_A : CFG_ADDR_B;
    (void)eep_write(first, rec_tx, CFG_REC_LEN, 0);     /* eep_write copies the data */
    (void)eep_write(second, rec_tx, CFG_REC_LEN, 0);
    b_first = 0U;                           /* after this both copies are equal */
    return CFG_OK;
}

/**
 * @brief   Save the config record now, both copies (blocking).
 * @see     eeprom_data.h
 */
cfg_result_t cfg_save_now(const cfg_values_t *v)
{
    Uint16 ok_a;
    Uint16 ok_b;

    cfg_rec_seq++;
    build(rec_tx, v, cfg_rec_seq);
    ok_a = (eep_write_now(CFG_ADDR_A, rec_tx, CFG_REC_LEN) == EEP_OK) ? 1U : 0U;
    ok_b = (eep_write_now(CFG_ADDR_B, rec_tx, CFG_REC_LEN) == EEP_OK) ? 1U : 0U;
    b_first = (ok_a && !ok_b) ? 1U : 0U;
    return (ok_a && ok_b) ? CFG_OK : CFG_ERR_WRITE;
}

/* -- SOC log -- */
/**
 * @brief   Find the newest SOC record.
 * @see     eeprom_data.h
 */
Uint16 soc_eep_load(float *soc)
{
    Uint8  d[2];
    Uint16 raw;

    eep_wl_init(&soc_log);
    if (!eep_wl_read(&soc_log, d))
    {
        return 0U;
    }
    raw = (Uint16)((d[0] & 0xFFU) | ((d[1] & 0xFFU) << 8));
    if (raw > SOC_RAW_MAX)
    {
        raw = SOC_RAW_MAX;                      /* CRC was OK, but never trust more than 100 % */
    }
    *soc = (float)raw / SOC_SCALE;
    return 1U;
}

/**
 * @brief   Store the SOC read from the old address (blocking).
 * @see     eeprom_data.h
 */
eep_wl_result_t soc_eep_migrate(float soc)
{
    Uint8 d[2];

    soc_to_bytes(soc, d);
    return eep_wl_write_now(&soc_log, d);
}

/**
 * @brief   Start an SOC save.
 * @see     eeprom_data.h
 */
eep_wl_result_t soc_eep_save(float soc)
{
    Uint8 d[2];

    soc_to_bytes(soc, d);
    return eep_wl_save(&soc_log, d);
}

/**
 * @brief   Result of the last SOC save.
 * @see     eeprom_data.h
 */
eep_wl_result_t soc_eep_poll(void)
{
    return eep_wl_poll(&soc_log);
}

/**
 * @brief   Failed SOC saves since power-up.
 * @see     eeprom_data.h
 */
Uint16 soc_eep_fail_count(void)
{
    return soc_log.fail_count;
}

/* -- Charged energy log -- */
/**
 * @brief   Find the newest energy record.
 * @see     eeprom_data.h
 */
Uint16 energy_eep_load(Uint32 *wh)
{
    Uint8 d[4];

    eep_wl_init(&energy_log);
    if (!eep_wl_read(&energy_log, d))
    {
        return 0U;
    }
    *wh = (Uint32)(d[0] & 0xFFU) | ((Uint32)(d[1] & 0xFFU) << 8) |
          ((Uint32)(d[2] & 0xFFU) << 16) | ((Uint32)(d[3] & 0xFFU) << 24);
    return 1U;
}

/**
 * @brief   Store the energy read from the old addresses (blocking).
 * @see     eeprom_data.h
 */
eep_wl_result_t energy_eep_migrate(Uint32 wh)
{
    Uint8 d[4];

    energy_to_bytes(wh, d);
    return eep_wl_write_now(&energy_log, d);
}

/**
 * @brief   Start an energy save.
 * @see     eeprom_data.h
 */
eep_wl_result_t energy_eep_save(Uint32 wh)
{
    Uint8 d[4];

    energy_to_bytes(wh, d);
    return eep_wl_save(&energy_log, d);
}

/**
 * @brief   Result of the last energy save.
 * @see     eeprom_data.h
 */
eep_wl_result_t energy_eep_poll(void)
{
    return eep_wl_poll(&energy_log);
}

/**
 * @brief   Failed energy saves since power-up.
 * @see     eeprom_data.h
 */
Uint16 energy_eep_fail_count(void)
{
    return energy_log.fail_count;
}

/* -- EEPROM health bytes (0x35 page 6) -- */
/**
 * @brief   Build the health flags byte (byte 3).
 * @see     eeprom_data.h
 */
Uint8 eep_health_flags(void)
{
    Uint16 f = ((Uint16)eep_scan_status & 0x03U) | (((Uint16)cfg_rec_status & 0x07U) << 2);

    if (eep_stats.writes_failed != 0U)
    {
        f |= EEP_HF_WRITE_FAILED;
    }
    if (eep_stats.queue_full != 0U)
    {
        f |= EEP_HF_QUEUE_FULL;
    }
    if (eep_stats.retries != 0U)
    {
        f |= EEP_HF_RETRY;
    }
    return (Uint8)f;
}

/**
 * @brief   Fill the 5 health bytes of 0x35 page 6.
 * @see     eeprom_data.h
 */
void eep_health_fill(Uint16 *out)
{
    out[0] = eep_health_flags();
    out[1] = eep_bad_page_count & 0xFFU;
    out[2] = (eep_bad_page_count >> 8) & 0xFFU;
    out[3] = eep_stats.writes_failed & 0xFFU;
    out[4] = (eep_stats.writes_failed >> 8) & 0xFFU;
}

/* Private functions ---------------------------------------------------------*/
/* -- Config record (A/B copies) -- */
/**
 * @brief   CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF).
 * @param   d  Data bytes (masked to 8 bits: on C28x a Uint8 is 16 bits wide).
 * @param   n  Number of bytes.
 * @return  CRC.
 */
static Uint16 crc16(const Uint8 *d, Uint16 n)
{
    Uint16 crc = 0xFFFFU;
    Uint16 i;
    Uint16 k;

    for (i = 0U; i < n; i++)
    {
        crc ^= (Uint16)((d[i] & 0xFFU) << 8);
        for (k = 0U; k < 8U; k++)
        {
            crc = (crc & 0x8000U) ? (Uint16)((crc << 1) ^ 0x1021U) : (Uint16)(crc << 1);
        }
    }
    return crc;
}

/**
 * @brief   Store a 16-bit value, low byte first.
 * @param   b    Buffer.
 * @param   pos  Byte position.
 * @param   v    Value.
 */
static void put16(Uint8 *b, Uint16 pos, Uint16 v)
{
    b[pos]      = v & 0xFFU;
    b[pos + 1U] = (v >> 8) & 0xFFU;
}

/**
 * @brief   Store a 32-bit value, low byte first.
 * @param   b    Buffer.
 * @param   pos  Byte position.
 * @param   v    Value.
 */
static void put32(Uint8 *b, Uint16 pos, Uint32 v)
{
    put16(b, pos, (Uint16)(v & 0xFFFFUL));
    put16(b, (Uint16)(pos + 2U), (Uint16)(v >> 16));
}

/**
 * @brief   Read a 16-bit value, low byte first.
 * @param   b    Buffer.
 * @param   pos  Byte position.
 * @return  Value.
 */
static Uint16 get16(const Uint8 *b, Uint16 pos)
{
    return (Uint16)((b[pos] & 0xFFU) | ((b[pos + 1U] & 0xFFU) << 8));
}

/**
 * @brief   Read a 32-bit value, low byte first.
 * @param   b    Buffer.
 * @param   pos  Byte position.
 * @return  Value.
 */
static Uint32 get32(const Uint8 *b, Uint16 pos)
{
    return (Uint32)get16(b, pos) | ((Uint32)get16(b, (Uint16)(pos + 2U)) << 16);
}

/**
 * @brief   Build a record from the values.
 * @param   b    Record buffer, CFG_REC_LEN bytes.
 * @param   v    Values.
 * @param   seq  Save counter.
 */
static void build(Uint8 *b, const cfg_values_t *v, Uint16 seq)
{
    put16(b, 0U, CFG_REC_ID);
    put16(b, 2U, seq);
    put32(b, 4U, v->nominal_capacity);
    put32(b, 8U, (Uint32)v->charge_limit);
    put32(b, 12U, (Uint32)v->discharge_limit);
    put32(b, 16U, (Uint32)v->sc_limit);
    b[20] = v->pack_year & 0xFFU;
    b[21] = v->pack_month & 0xFFU;
    put16(b, 22U, v->pack_serial);
    b[24] = v->fw_year & 0xFFU;
    b[25] = v->fw_month & 0xFFU;
    b[26] = v->fw_day & 0xFFU;
    b[27] = 0x00U;
    put16(b, CFG_CRC_POS, crc16(b, CFG_CRC_POS));
}

/**
 * @brief   Take the values out of a valid record.
 * @param   b  Record buffer.
 * @param   v  Values out.
 */
static void parse(const Uint8 *b, cfg_values_t *v)
{
    v->nominal_capacity = get32(b, 4U);
    v->charge_limit     = (int32_t)get32(b, 8U);
    v->discharge_limit  = (int32_t)get32(b, 12U);
    v->sc_limit         = (int32_t)get32(b, 16U);
    v->pack_year        = b[20] & 0xFFU;
    v->pack_month       = b[21] & 0xFFU;
    v->pack_serial      = get16(b, 22U);
    v->fw_year          = b[24] & 0xFFU;
    v->fw_month         = b[25] & 0xFFU;
    v->fw_day           = b[26] & 0xFFU;
}

/**
 * @brief   Read one copy and check id and CRC.
 * @param   addr  CFG_ADDR_A or CFG_ADDR_B.
 * @param   b     Record buffer out.
 * @return  1 = valid record, 0 = read failed, blank, other data or corrupt.
 */
static Uint16 read_copy(Uint32 addr, Uint8 *b)
{
    Uint16 t;

    for (t = 0U; t < CFG_READ_TRIES; t++)
    {
        if (eep_read(addr, b, CFG_REC_LEN) == EEP_OK)
        {
            return ((get16(b, 0U) == CFG_REC_ID) &&
                    (get16(b, CFG_CRC_POS) == crc16(b, CFG_CRC_POS))) ? 1U : 0U;
        }
    }
    return 0U;
}

/**
 * @brief   Compare two save counters (wraps after 65535).
 * @param   a  Counter of copy A.
 * @param   b  Counter of copy B.
 * @return  1 = a is newer than b.
 */
static Uint16 newer(Uint16 a, Uint16 b)
{
    return ((a != b) && ((Uint16)(a - b) < 0x8000U)) ? 1U : 0U;
}

/* -- SOC log -- */
/**
 * @brief   SOC % to the stored 2 bytes (x 100, limited to 0..100 %, little-endian).
 * @param   soc  SOC in %.
 * @param   d    Out: 2 bytes.
 */
static void soc_to_bytes(float soc, Uint8 *d)
{
    Uint16 raw;

    if (!(soc > 0.0f))                          /* also catches NaN */
    {
        raw = 0U;
    }
    else if (soc >= 100.0f)
    {
        raw = SOC_RAW_MAX;
    }
    else
    {
        raw = (Uint16)(soc * SOC_SCALE);        /* same rounding as the old code (truncate) */
    }
    d[0] = raw & 0xFFU;
    d[1] = (raw >> 8) & 0xFFU;
}

/* -- Charged energy log -- */
/**
 * @brief   Wh to the stored 4 bytes, little-endian.
 * @param   wh  Charged energy in Wh.
 * @param   d   Out: 4 bytes.
 */
static void energy_to_bytes(Uint32 wh, Uint8 *d)
{
    d[0] = (Uint8)(wh & 0xFFUL);
    d[1] = (Uint8)((wh >> 8) & 0xFFUL);
    d[2] = (Uint8)((wh >> 16) & 0xFFUL);
    d[3] = (Uint8)((wh >> 24) & 0xFFUL);
}

/* end of file */
