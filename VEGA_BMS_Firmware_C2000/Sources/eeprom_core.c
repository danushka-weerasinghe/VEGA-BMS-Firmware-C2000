/**
 * @file    eeprom_core.c
 * @brief   EEPROM core: access layer, bad-page map, ring logs, wear-level logs.
 * @details Parts (same order in eeprom_core.h and eeprom_core.c):
 *            1. Access layer (was eeprom_access.c/.h)
 *            2. First-boot scan + bad-page map (was eeprom_scan.c/.h)
 *            3. Ring logs (32/64-byte records) (was eeprom_ring.c/.h)
 *            4. Wear-level logs (16-byte records) (was eeprom_wl.c/.h)
 *          Descriptions: see eeprom_core.h.
 * @author  Danushka Weerasinghe
 * @date    2026-11-18
 */

/* Hardware includes ---------------------------------------------------------*/
#include "DSP28x_Project.h"         /* Uint8, Uint16, Uint32, int16, CpuTimer0, DELAY_US */
#include "BMS_I2C.h"                /* I2CA_WriteToManyRegs, I2CA_ReadFromManyRegs */

/* Own includes --------------------------------------------------------------*/
#include "eeprom_core.h"

/* Private defines -----------------------------------------------------------*/
/* -- Access layer -- */
#define EEP_I2C_BASE                0x54U   /**< I2C address of block 0 (E2 pin high) */
#define EEP_ADDR_BYTES              2U      /**< Memory address bytes: A15..A8, A7..A0 */
#define EEP_I2C_OK                  0U      /**< I2C driver status: success */
#define EEP_WRITE_TIME_US           10000U  /**< Write cycle time tW max (datasheet), us */
#define EEP_WAIT_TICKS              2U      /**< CpuTimer0 ticks (50 ms) to wait after a write: 50..100 ms */
#define EEP_RETRIES                 3U      /**< Extra attempts after a failed write */

/* -- First-boot scan + bad-page map -- */
#define MAP_LAST_PAGE               (EEP_MAP_FIRST_PAGE + EEP_MAP_PAGES - 1U)  /**< 1023: first choice */
#define MAP_MAGIC                  0x5CA1U /**< "Scan done" mark in the map record */
#define MAP_BYTES                   (EEP_PAGE_COUNT / 8U)   /**< Bad-page map, 1 bit per page, bytes */
#define SCAN_READ_TRIES             3U      /**< Read attempts before giving up */

/* Map record layout in its page (little-endian) */
#define MAP_REC_MAGIC               0U      /**< Offset: MAP_MAGIC, 2 bytes */
#define MAP_REC_COUNT               2U      /**< Offset: bad page count, 2 bytes */
#define MAP_REC_MAP                 4U      /**< Offset: bad-page map, MAP_BYTES bytes */
#define MAP_REC_CRC                 (MAP_REC_MAP + MAP_BYTES)   /**< Offset: CRC-16 of bytes 0..REC_CRC-1 */
#define MAP_REC_LEN                 (MAP_REC_CRC + 2U)          /**< Record length, bytes (134) */

/** 18-bit chip address of the first byte of a chip page */
#define PAGE_ADDR(chip_page)        ((Uint32)(chip_page) << 8)

/* -- Ring logs (32/64-byte records) -- */
#define CANDIDATES                  3U      /**< Highest sequence numbers checked completely at start-up */

/* -- Wear-level logs (16-byte records) -- */
#define WL_REC_SEQ                  0U      /**< Offset: sequence number, 4 bytes */
#define WL_REC_TAG                  4U      /**< Offset: log tag */
#define WL_REC_LEN                  5U      /**< Offset: payload length */
#define WL_REC_DATA                 6U      /**< Offset: payload, EEP_WL_PAYLOAD_MAX bytes */
#define WL_REC_CRC                  14U     /**< Offset: CRC-16 of bytes 0..13 */
#define WL_READ_TRIES               3U      /**< Read attempts per page at start-up */

/* Private enums -------------------------------------------------------------*/
/* -- Access layer -- */
/**
 * @brief   State of the write in progress.
 */
typedef enum
{
    ST_IDLE = 0,                    /**< No write in progress */
    ST_WAIT                         /**< Written, waiting for the write cycle before the read-back */
} eep_state_t;

/* Private structs -----------------------------------------------------------*/
/* -- Access layer -- */
/**
 * @brief   One queued write.
 */
typedef struct
{
    Uint32 addr;                                /**< 18-bit chip address */
    Uint16 len;                                 /**< Bytes */
    Uint8  data[EEP_WRITE_MAX];                 /**< Bytes to write */
    volatile eep_result_t *result;              /**< Caller's result flag, or NULL */
} eep_job_t;

/* Private function prototypes -----------------------------------------------*/
/* -- Access layer -- */
static Uint16 i2c_write(Uint32 addr, Uint8 *data, Uint16 n);
static Uint16 i2c_read(Uint32 addr, Uint8 *buf, Uint16 n);
static Uint16 addr_ok(Uint32 addr, Uint16 n, Uint16 max);
static Uint16 verify(Uint32 addr, const Uint8 *data, Uint16 n);
static void   job_done(eep_result_t res);

/* -- First-boot scan + bad-page map -- */
static Uint16 page_read(Uint16 page, Uint8 *buf, Uint16 n);
static Uint16 page_is_blank(Uint16 page);
static Uint16 page_test(Uint16 page, Uint8 even, Uint8 odd);
static Uint16 map_bit(Uint16 page);
static void   mark_bad(Uint16 page);
static void   mark_bad_in_use(Uint16 page);
static void   scan_all(void);
static Uint16 map_load(Uint16 page, Uint16 *bits);
static Uint16 map_save(Uint16 page);
static Uint16 map_count(void);
static Uint16 map_copies_ok(Uint16 found, const Uint16 *bits);

/* -- Ring logs (32/64-byte records) -- */
static Uint16 ring_total_slots(const eep_ring_t *r);
static Uint16 slot_page(const eep_ring_t *r, Uint16 slot);
static Uint32 ring_slot_addr(const eep_ring_t *r, Uint16 slot);
static Uint16 step(const eep_ring_t *r, Uint16 slot, Uint16 forward);
static Uint32 get32(const Uint8 *b);
static Uint16 rec_valid(const eep_ring_t *r, const Uint8 *b);

/* -- Wear-level logs (16-byte records) -- */
static Uint16 wl_total_slots(const eep_wl_log_t *log);
static Uint32 wl_slot_addr(const eep_wl_log_t *log, Uint16 slot);
static Uint16 pick_slot(eep_wl_log_t *log);
static void   build(eep_wl_log_t *log, const Uint8 *data, Uint32 seq);
static Uint16 rec_parse(const eep_wl_log_t *log, const Uint8 *r, Uint32 *seq);
static void   save_ok(eep_wl_log_t *log, Uint16 slot);

/* Global variables ----------------------------------------------------------*/
/* -- Access layer -- */
eep_stats_t eep_stats = {0U, 0U, 0U, 0U, 0U, 0U};  /**< See eeprom_core.h */

/* -- First-boot scan + bad-page map -- */
eep_scan_status_t eep_scan_status = EEP_SCAN_LOADED;    /**< See eeprom_core.h */
Uint16 eep_bad_page_count = 0U;             /**< See eeprom_core.h */
Uint16 eep_scan_skipped = 0U;               /**< See eeprom_core.h */
Uint16 eep_bad_in_use = 0U;                 /**< See eeprom_core.h */

/* Private variables ---------------------------------------------------------*/
/* -- Access layer -- */
static eep_job_t   queue[EEP_QUEUE_LEN];    /**< Ring of queued writes */
static Uint16      q_head = 0U;             /**< Next job to run */
static Uint16      q_count = 0U;            /**< Jobs in the queue (including the one in progress) */
static eep_state_t state = ST_IDLE;         /**< State of queue[q_head] */
static Uint32      t_write = 0U;            /**< CpuTimer0 tick of the last I2C write */
static Uint16      job_tries = 0U;          /**< Failed attempts of the job in progress */
static Uint8       rb[EEP_WRITE_MAX];       /**< Read-back buffer */

/* -- First-boot scan + bad-page map -- */
static Uint8 bad_map[MAP_BYTES];            /**< Bit = 1: page is bad. Bit (p & 7) of byte (p >> 3) */
static Uint8 buf_tx[EEP_PAGE_SIZE];         /**< Test pattern / map record to write */
static Uint8 buf_rx[EEP_PAGE_SIZE];         /**< Data read */
static Uint16 lock_page = EEP_PAGE_NONE;    /**< Page under test (field check), reported as bad */
static Uint16 map_dirty = 0U;               /**< 1 = RAM map changed since the last save */

/* -- Ring logs (32/64-byte records) -- */
static Uint8 rd[RING_SLOT_MAX];             /**< Slot read buffer */

/* -- Wear-level logs (16-byte records) -- */
static Uint8 page_buf[EEP_PAGE_SIZE];       /**< One page read by eep_wl_init() */

/* Public functions ----------------------------------------------------------*/
/* -- Access layer -- */
/**
 * @brief   Queue a write.
 * @see     eeprom_core.h
 */
eep_result_t eep_write(Uint32 addr, const Uint8 *data, Uint16 n, volatile eep_result_t *result)
{
    eep_job_t *job;
    Uint16 i;

    if (!addr_ok(addr, n, EEP_WRITE_MAX))
    {
        return EEP_ERR_PARAM;
    }
    if (q_count >= EEP_QUEUE_LEN)
    {
        eep_stats.queue_full++;
        return EEP_ERR_QUEUE_FULL;
    }

    job = &queue[(q_head + q_count) % EEP_QUEUE_LEN];
    job->addr = addr;
    job->len = n;
    for (i = 0U; i < n; i++)
    {
        job->data[i] = data[i] & 0xFFU;
    }
    job->result = result;
    if (result != 0)
    {
        *result = EEP_PENDING;
    }

    q_count++;
    if (q_count > eep_stats.queue_max)
    {
        eep_stats.queue_max = q_count;
    }
    return EEP_PENDING;
}

/**
 * @brief   Read bytes now.
 * @see     eeprom_core.h
 */
eep_result_t eep_read(Uint32 addr, Uint8 *buf, Uint16 n)
{
    if ((n == 0U) || (n > EEP_PAGE_BYTES) || (addr >= EEP_SIZE) ||
        ((addr >> 16) != ((addr + n - 1U) >> 16)))
    {
        return EEP_ERR_PARAM;                   /* must stay in one block (one I2C address) */
    }
    if (state == ST_WAIT)
    {
        return EEP_ERR_BUSY;                    /* chip may still be in its write cycle */
    }
    return (i2c_read(addr, buf, n) == EEP_I2C_OK) ? EEP_OK : EEP_ERR_I2C;
}

/**
 * @brief   Write now and verify (blocking, start-up only).
 * @see     eeprom_core.h
 */
eep_result_t eep_write_now(Uint32 addr, const Uint8 *data, Uint16 n)
{
    Uint16 attempt;

    if (!addr_ok(addr, n, EEP_PAGE_BYTES))
    {
        return EEP_ERR_PARAM;
    }
    if (!eep_idle())
    {
        return EEP_ERR_BUSY;
    }

    for (attempt = 0U; attempt <= EEP_RETRIES; attempt++)
    {
        if (attempt > 0U)
        {
            eep_stats.retries++;
        }
        if (i2c_write(addr, (Uint8 *)data, n) == EEP_I2C_OK)    /* the driver only reads data[] */
        {
            DELAY_US(EEP_WRITE_TIME_US);
            if (verify(addr, data, n))
            {
                eep_stats.writes_ok++;
                return EEP_OK;
            }
        }
        else
        {
            DELAY_US(EEP_WRITE_TIME_US);        /* maybe still busy: wait before the next try */
        }
    }
    eep_stats.writes_failed++;
    return EEP_ERR_VERIFY;
}

/**
 * @brief   Run the write queue.
 * @see     eeprom_core.h
 */
void eep_task(void)
{
    eep_job_t *job;

    if (q_count == 0U)
    {
        return;
    }
    job = &queue[q_head];

    if (state == ST_IDLE)
    {
        if (i2c_write(job->addr, job->data, job->len) == EEP_I2C_OK)
        {
            t_write = CpuTimer0.InterruptCount;
            state = ST_WAIT;
        }
        else if (++job_tries > EEP_RETRIES)         /* no ACK (busy) or bus error */
        {
            job_done(EEP_ERR_VERIFY);
        }
        else
        {
            eep_stats.retries++;
            t_write = CpuTimer0.InterruptCount;
            state = ST_WAIT;                    /* wait one write time, then try again */
            job->len |= 0x8000U;                /* mark: nothing written, no read-back */
        }
        return;
    }

    /* ST_WAIT */
    if ((CpuTimer0.InterruptCount - t_write) < EEP_WAIT_TICKS)
    {
        return;
    }
    state = ST_IDLE;

    if (job->len & 0x8000U)                     /* the I2C write had failed: just write again */
    {
        job->len &= 0x7FFFU;
        return;
    }
    if (verify(job->addr, job->data, (Uint16)(job->len & 0x7FFFU)))
    {
        eep_stats.writes_ok++;
        job_done(EEP_OK);
    }
    else if (++job_tries > EEP_RETRIES)
    {
        job_done(EEP_ERR_VERIFY);
    }
    else
    {
        eep_stats.retries++;                    /* write again on the next call */
    }
}

/**
 * @brief   Free places in the write queue.
 * @see     eeprom_core.h
 */
Uint16 eep_queue_free(void)
{
    return (Uint16)(EEP_QUEUE_LEN - q_count);
}

/**
 * @brief   Check if all queued writes are finished.
 * @see     eeprom_core.h
 */
Uint16 eep_idle(void)
{
    return ((q_count == 0U) && (state == ST_IDLE)) ? 1U : 0U;
}

/* -- First-boot scan + bad-page map -- */
/**
 * @brief   Load the bad-page map, or scan the whole EEPROM once.
 * @see     eeprom_core.h
 */
void eep_scan_init(void)
{
    Uint16 bits[EEP_MAP_PAGES];                 /* bad pages in each valid copy */
    Uint16 found = 0U;                          /* bit i = page MAP_LAST_PAGE - i holds a valid copy */
    Uint16 i;

    for (i = 0U; i < MAP_BYTES; i++)
    {
        bad_map[i] = 0U;
    }
    for (i = 0U; i < EEP_MAP_PAGES; i++)        /* combine all valid copies (bad stays bad) */
    {
        if (map_load(MAP_LAST_PAGE - i, &bits[i]))
        {
            found |= (Uint16)(1U << i);
        }
    }

    if (found != 0U)
    {
        eep_bad_page_count = map_count();
        if (!map_copies_ok(found, bits))
        {
            (void)eep_map_save();               /* a copy is missing, torn or older: write the 3 again */
        }
        eep_scan_status = EEP_SCAN_LOADED;
        return;
    }

    scan_all();                                 /* first boot: no valid map copy */
    eep_scan_status = eep_map_save() ? EEP_SCAN_DONE_NOW : EEP_SCAN_SAVE_FAILED;
}

/**
 * @brief   Check one page in the bad-page map.
 * @see     eeprom_core.h
 */
Uint16 eep_page_is_bad(Uint16 chip_page)
{
    if ((chip_page >= EEP_PAGE_COUNT) || (chip_page == lock_page))
    {
        return 1U;                              /* locked page: the logs skip it while it is tested */
    }
    return map_bit(chip_page);
}

/**
 * @brief   Lock one page for a test.
 * @see     eeprom_core.h
 */
void eep_page_lock(Uint16 chip_page)
{
    lock_page = chip_page;
}

/**
 * @brief   Mark one page bad in the map (RAM).
 * @see     eeprom_core.h
 */
Uint16 eep_page_mark_bad(Uint16 chip_page)
{
    if ((chip_page >= EEP_PAGE_COUNT) || map_bit(chip_page))
    {
        return 0U;
    }
    mark_bad(chip_page);
    map_dirty = 1U;
    return 1U;
}

/**
 * @brief   Clear the bad bit of one page (re-test passed).
 * @see     eeprom_core.h
 */
Uint16 eep_page_mark_good(Uint16 chip_page)
{
    if ((chip_page >= EEP_PAGE_COUNT) || !map_bit(chip_page))
    {
        return 0U;
    }
    bad_map[chip_page >> 3] &= (Uint8)~(1U << (chip_page & 7U));
    eep_bad_page_count--;
    map_dirty = 1U;
    return 1U;
}

/**
 * @brief   Check if the RAM map has changes that are not saved yet.
 * @see     eeprom_core.h
 */
Uint16 eep_map_save_pending(void)
{
    return map_dirty;
}

/**
 * @brief   Save the map (3 copies).
 * @see     eeprom_core.h
 */
Uint16 eep_map_save(void)
{
    Uint16 saved = 0U;
    Uint16 again = 1U;
    Uint16 page;
    Uint16 i;

    if (!eep_idle())
    {
        return 0U;                              /* a queued write is running: do not mark pages bad */
    }
    while (again)
    {
        again = 0U;
        saved = 0U;
        for (i = 0U; (i < EEP_MAP_PAGES) && (saved < EEP_MAP_COPIES); i++)
        {
            page = MAP_LAST_PAGE - i;           /* 1023, 1022 ... 1016 */
            if (map_bit(page))
            {
                continue;                       /* bad: next page down */
            }
            if (map_save(page))
            {
                saved++;
            }
            else
            {
                mark_bad(page);                 /* the map changed: write all copies again */
                again = 1U;
                break;
            }
        }
    }
    if (saved != 0U)
    {
        map_dirty = 0U;
    }
    return (saved != 0U) ? 1U : 0U;
}

/**
 * @brief   Choose the first good page from a list.
 * @see     eeprom_core.h
 */
Uint16 eep_pick_page(const Uint16 *list, Uint16 n)
{
    Uint16 i;

    for (i = 0U; i < n; i++)
    {
        if (!eep_page_is_bad(list[i]))
        {
            return list[i];
        }
    }
    return EEP_PAGE_NONE;
}

/**
 * @brief   CRC-16/CCITT-FALSE.
 * @see     eeprom_core.h
 */
Uint16 eep_crc16(const Uint8 *d, Uint16 n)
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

/* -- Ring logs (32/64-byte records) -- */
/**
 * @brief   Find the newest valid record.
 * @see     eeprom_core.h
 */
void ring_init(eep_ring_t *r)
{
    Uint32 cand_seq[CANDIDATES] = {0UL, 0UL, 0UL};
    Uint16 cand_slot[CANDIDATES] = {RING_NONE, RING_NONE, RING_NONE};
    Uint16 total = ring_total_slots(r);
    Uint16 s;
    Uint16 i;
    Uint16 k;
    Uint32 seq;

    r->seq = 0UL;
    r->newest = RING_NONE;
    r->pending = RING_NONE;
    r->wr = EEP_OK;
    r->fails = 0U;

    for (s = 0U; s < total; s++)                /* pass 1: sequence numbers only */
    {
        if (eep_page_is_bad(slot_page(r, s)) || (eep_read(ring_slot_addr(r, s), rd, 4U) != EEP_OK))
        {
            continue;
        }
        seq = get32(rd);
        if ((seq == 0UL) || (seq == 0xFFFFFFFFUL))
        {
            continue;                           /* empty */
        }
        for (i = 0U; i < CANDIDATES; i++)       /* keep the CANDIDATES highest */
        {
            if ((cand_slot[i] == RING_NONE) || (seq > cand_seq[i]))
            {
                for (k = (Uint16)(CANDIDATES - 1U); k > i; k--)
                {
                    cand_seq[k] = cand_seq[k - 1U];
                    cand_slot[k] = cand_slot[k - 1U];
                }
                cand_seq[i] = seq;
                cand_slot[i] = s;
                break;
            }
        }
    }

    for (i = 0U; i < CANDIDATES; i++)           /* pass 2: check the highest completely */
    {
        if ((cand_slot[i] != RING_NONE) &&
            (eep_read(ring_slot_addr(r, cand_slot[i]), rd, r->slot_size) == EEP_OK) && rec_valid(r, rd))
        {
            r->newest = cand_slot[i];
            r->seq = cand_seq[0];               /* never reuse a number that is on the chip */
            break;
        }
    }
    r->next = (r->newest == RING_NONE) ? 0U : step(r, r->newest, 1U);
}

/**
 * @brief   Save a record.
 * @see     eeprom_core.h
 */
ring_result_t ring_save(eep_ring_t *r, const Uint8 *payload, Uint16 len)
{
    Uint16 slot;
    Uint16 crc_pos = (Uint16)(r->slot_size - 2U);
    Uint16 crc;
    Uint16 i;
    Uint16 tries;
    Uint16 total = ring_total_slots(r);

    if (ring_poll(r) == RING_PENDING)
    {
        return RING_BUSY;
    }
    if ((len == 0U) || (len > (Uint16)(r->slot_size - 8U)))
    {
        return RING_ERR;
    }
    slot = r->next;
    for (tries = 0U; (tries < total) && eep_page_is_bad(slot_page(r, slot)); tries++)
    {
        slot = (Uint16)((slot + 1U) % total);
    }
    if (tries >= total)
    {
        r->fails++;
        return RING_ERR;                        /* all pages bad */
    }

    r->seq++;
    r->rec[0] = (Uint8)(r->seq & 0xFFUL);
    r->rec[1] = (Uint8)((r->seq >> 8) & 0xFFUL);
    r->rec[2] = (Uint8)((r->seq >> 16) & 0xFFUL);
    r->rec[3] = (Uint8)((r->seq >> 24) & 0xFFUL);
    r->rec[4] = r->tag & 0xFFU;
    r->rec[5] = (Uint8)len;
    for (i = RING_HEADER; i < crc_pos; i++)
    {
        r->rec[i] = ((Uint16)(i - RING_HEADER) < len) ? (payload[i - RING_HEADER] & 0xFFU) : 0xFFU;
    }
    crc = eep_crc16(r->rec, crc_pos);
    r->rec[crc_pos] = crc & 0xFFU;
    r->rec[crc_pos + 1U] = (crc >> 8) & 0xFFU;

    r->next = (Uint16)((slot + 1U) % total);
    if (eep_write(ring_slot_addr(r, slot), r->rec, r->slot_size, &r->wr) != EEP_PENDING)
    {
        r->fails++;
        return RING_ERR;                        /* queue full: try again later */
    }
    r->pending = slot;
    return RING_OK;
}

/**
 * @brief   Check the save started by ring_save().
 * @see     eeprom_core.h
 */
ring_result_t ring_poll(eep_ring_t *r)
{
    Uint16 slot = r->pending;
    Uint16 total = ring_total_slots(r);
    Uint16 per_page = (Uint16)(EEP_PAGE_SIZE / r->slot_size);

    if (slot == RING_NONE)
    {
        return RING_OK;
    }
    if (r->wr == EEP_PENDING)
    {
        return RING_PENDING;
    }
    r->pending = RING_NONE;
    if (r->wr == EEP_OK)
    {
        r->newest = slot;
        return RING_OK;
    }
    r->fails++;
    mark_bad_in_use(slot_page(r, slot));        /* write failed after all retries: do not use the page again */
    r->next = (Uint16)((((slot / per_page) + 1U) * per_page) % total);     /* next page */
    return RING_ERR;
}

/**
 * @brief   Read a stored record by age.
 * @see     eeprom_core.h
 */
Uint16 ring_read(eep_ring_t *r, Uint16 age, Uint8 *payload, Uint16 max)
{
    Uint16 slot = r->newest;
    Uint16 len;
    Uint16 i;

    if ((slot == RING_NONE) || (age >= ring_capacity(r)))
    {
        return 0U;
    }
    for (i = 0U; i < age; i++)
    {
        slot = step(r, slot, 0U);
    }
    if ((eep_read(ring_slot_addr(r, slot), rd, r->slot_size) != EEP_OK) || !rec_valid(r, rd))
    {
        return 0U;
    }
    len = rd[5] & 0xFFU;
    if (len > max)
    {
        len = max;
    }
    for (i = 0U; i < len; i++)
    {
        payload[i] = rd[RING_HEADER + i];
    }
    return len;
}

/**
 * @brief   Number of slots on good pages.
 * @see     eeprom_core.h
 */
Uint16 ring_capacity(const eep_ring_t *r)
{
    Uint16 per_page = (Uint16)(EEP_PAGE_SIZE / r->slot_size);
    Uint16 n = 0U;
    Uint16 p;

    for (p = 0U; p < r->pages; p++)
    {
        if (!eep_page_is_bad((Uint16)(r->first_page + p)))
        {
            n = (Uint16)(n + per_page);
        }
    }
    return n;
}

/* -- Wear-level logs (16-byte records) -- */
/**
 * @brief   Find the newest valid record of a log.
 * @see     eeprom_core.h
 */
void eep_wl_init(eep_wl_log_t *log)
{
    Uint16 p;
    Uint16 s;
    Uint16 i;
    Uint16 t;
    Uint32 seq;

    log->valid = 0U;
    log->seq = 0UL;
    log->slot = EEP_WL_NONE;
    log->pending = EEP_WL_NONE;
    log->wr_result = EEP_OK;
    log->last = EEP_WL_OK;
    log->fail_count = 0U;

    for (p = 0U; p < log->page_count; p++)
    {
        Uint16 page = (Uint16)(log->first_page + p);
        Uint16 read_ok = 0U;

        if (eep_page_is_bad(page))
        {
            continue;
        }
        for (t = 0U; (t < WL_READ_TRIES) && !read_ok; t++)
        {
            read_ok = (eep_read((Uint32)page << 8, page_buf, EEP_PAGE_SIZE) == EEP_OK) ? 1U : 0U;
        }
        if (!read_ok)
        {
            continue;
        }
        for (s = 0U; s < EEP_WL_SLOTS_PER_PAGE; s++)
        {
            const Uint8 *r = &page_buf[s * EEP_WL_SLOT_SIZE];

            if (rec_parse(log, r, &seq) && (seq > log->seq))
            {
                log->seq = seq;
                log->slot = (Uint16)(p * EEP_WL_SLOTS_PER_PAGE + s);
                for (i = 0U; i < log->len; i++)
                {
                    log->data[i] = r[WL_REC_DATA + i];
                }
                log->valid = 1U;
            }
        }
    }
    log->next = (log->slot == EEP_WL_NONE) ? 0U : (Uint16)((log->slot + 1U) % wl_total_slots(log));
}

/**
 * @brief   Get the newest stored value.
 * @see     eeprom_core.h
 */
Uint16 eep_wl_read(const eep_wl_log_t *log, Uint8 *data)
{
    Uint16 i;

    if (!log->valid)
    {
        return 0U;
    }
    for (i = 0U; i < log->len; i++)
    {
        data[i] = log->data[i];
    }
    return 1U;
}

/**
 * @brief   Save a value: queue the next record.
 * @see     eeprom_core.h
 */
eep_wl_result_t eep_wl_save(eep_wl_log_t *log, const Uint8 *data)
{
    Uint16 slot;

    if (eep_wl_poll(log) == EEP_WL_PENDING)
    {
        return EEP_WL_BUSY;
    }
    slot = pick_slot(log);
    if (slot == EEP_WL_NONE)
    {
        log->fail_count++;
        log->last = EEP_WL_ERR_NO_SLOT;
        return EEP_WL_ERR_NO_SLOT;
    }

    log->seq++;                                 /* number used, even if this save fails */
    build(log, data, log->seq);
    log->next = (Uint16)((slot + 1U) % wl_total_slots(log));
    if (eep_write(wl_slot_addr(log, slot), log->rec, EEP_WL_SLOT_SIZE, &log->wr_result) != EEP_PENDING)
    {
        log->fail_count++;                      /* queue full: not saved, try again later */
        log->last = EEP_WL_ERR_WRITE;
        return EEP_WL_ERR_WRITE;
    }
    log->pending = slot;
    return EEP_WL_OK;
}

/**
 * @brief   Check the save started by eep_wl_save().
 * @see     eeprom_core.h
 */
eep_wl_result_t eep_wl_poll(eep_wl_log_t *log)
{
    Uint16 slot = log->pending;

    if (slot == EEP_WL_NONE)
    {
        return log->last;
    }
    if (log->wr_result == EEP_PENDING)
    {
        return EEP_WL_PENDING;
    }
    log->pending = EEP_WL_NONE;

    if (log->wr_result == EEP_OK)
    {
        save_ok(log, slot);
    }
    else
    {
        log->fail_count++;                      /* page worn: marked bad, next save on the next page */
        mark_bad_in_use((Uint16)(wl_slot_addr(log, slot) >> 8));
        log->next = (Uint16)((((slot / EEP_WL_SLOTS_PER_PAGE) + 1U) * EEP_WL_SLOTS_PER_PAGE) % wl_total_slots(log));
        log->last = EEP_WL_ERR_WRITE;
    }
    return log->last;
}

/**
 * @brief   Save a value now and verify (blocking, start-up only).
 * @see     eeprom_core.h
 */
eep_wl_result_t eep_wl_write_now(eep_wl_log_t *log, const Uint8 *data)
{
    Uint16 slot = pick_slot(log);
    eep_result_t rc;

    if (slot == EEP_WL_NONE)
    {
        log->fail_count++;
        log->last = EEP_WL_ERR_NO_SLOT;
        return EEP_WL_ERR_NO_SLOT;
    }
    log->seq++;
    build(log, data, log->seq);
    log->next = (Uint16)((slot + 1U) % wl_total_slots(log));
    rc = eep_write_now(wl_slot_addr(log, slot), log->rec, EEP_WL_SLOT_SIZE);
    if (rc != EEP_OK)
    {
        if (rc == EEP_ERR_VERIFY)
        {
            mark_bad_in_use((Uint16)(wl_slot_addr(log, slot) >> 8));   /* failed after all retries */
        }
        log->fail_count++;
        log->last = EEP_WL_ERR_WRITE;
        return EEP_WL_ERR_WRITE;
    }
    save_ok(log, slot);
    return EEP_WL_OK;
}

/* Private functions ---------------------------------------------------------*/
/* -- Access layer -- */
/**
 * @brief   I2C write: device select from A17 A16, then A15..A8, A7..A0, then the data.
 * @param   addr  18-bit chip address.
 * @param   data  Bytes (already masked to 8 bits).
 * @param   n     Number of bytes.
 * @return  I2C driver status (EEP_I2C_OK = success).
 */
static Uint16 i2c_write(Uint32 addr, Uint8 *data, Uint16 n)
{
    Uint8 a[EEP_ADDR_BYTES];

    a[0] = (Uint8)((addr >> 8) & 0xFFUL);
    a[1] = (Uint8)(addr & 0xFFUL);
    return I2CA_WriteToManyRegs((Uint16)(EEP_I2C_BASE + (addr >> 16)), a, EEP_ADDR_BYTES, data, n);
}

/**
 * @brief   I2C read: same addressing as i2c_write(), then read n bytes.
 * @param   addr  18-bit chip address.
 * @param   buf   Destination, masked to 8 bits after the read.
 * @param   n     Number of bytes.
 * @return  I2C driver status (EEP_I2C_OK = success).
 */
static Uint16 i2c_read(Uint32 addr, Uint8 *buf, Uint16 n)
{
    Uint8  a[EEP_ADDR_BYTES];
    Uint16 status;
    Uint16 i;

    a[0] = (Uint8)((addr >> 8) & 0xFFUL);
    a[1] = (Uint8)(addr & 0xFFUL);
    status = I2CA_ReadFromManyRegs((Uint16)(EEP_I2C_BASE + (addr >> 16)), a, EEP_ADDR_BYTES, buf, n);
    for (i = 0U; i < n; i++)
    {
        buf[i] &= 0xFFU;
    }
    return status;
}

/**
 * @brief   Check a write range: inside the chip, 1..max bytes, inside one page.
 * @param   addr  18-bit chip address.
 * @param   n     Number of bytes.
 * @param   max   Largest allowed n.
 * @return  1 = OK, 0 = not allowed.
 */
static Uint16 addr_ok(Uint32 addr, Uint16 n, Uint16 max)
{
    if ((n == 0U) || (n > max) || (addr >= EEP_SIZE))
    {
        return 0U;
    }
    return (((addr & 0xFFUL) + n) <= EEP_PAGE_BYTES) ? 1U : 0U;   /* no page wrap */
}

/**
 * @brief   Read a written range back and compare it, in pieces of EEP_WRITE_MAX bytes.
 * @param   addr  18-bit chip address.
 * @param   data  Bytes that were written (compared as 8 bits).
 * @param   n     Number of bytes, 1..EEP_PAGE_BYTES.
 * @return  1 = same, 0 = read failed or different.
 */
static Uint16 verify(Uint32 addr, const Uint8 *data, Uint16 n)
{
    Uint16 done = 0U;
    Uint16 len;
    Uint16 i;

    while (done < n)
    {
        len = (Uint16)(n - done);
        if (len > EEP_WRITE_MAX)
        {
            len = EEP_WRITE_MAX;
        }
        if (i2c_read(addr + done, rb, len) != EEP_I2C_OK)
        {
            eep_stats.verify_mismatch++;
            return 0U;
        }
        for (i = 0U; i < len; i++)
        {
            if (rb[i] != (data[done + i] & 0xFFU))
            {
                eep_stats.verify_mismatch++;
                return 0U;
            }
        }
        done += len;
    }
    return 1U;
}

/**
 * @brief   Finish the job in progress: report the result and take the next job.
 * @param   res  EEP_OK or EEP_ERR_VERIFY.
 */
static void job_done(eep_result_t res)
{
    if (res != EEP_OK)
    {
        eep_stats.writes_failed++;
    }
    if (queue[q_head].result != 0)
    {
        *queue[q_head].result = res;
    }
    q_head = (q_head + 1U) % EEP_QUEUE_LEN;
    q_count--;
    job_tries = 0U;
    state = ST_IDLE;
}

/* -- First-boot scan + bad-page map -- */
/**
 * @brief   Read bytes from the start of a chip page, with retries.
 * @param   page  Chip page, 0..1023.
 * @param   buf   Destination, n bytes.
 * @param   n     Bytes to read, 1..256.
 * @return  1 = read OK, 0 = failed.
 */
static Uint16 page_read(Uint16 page, Uint8 *buf, Uint16 n)
{
    Uint16 t;

    for (t = 0U; t < SCAN_READ_TRIES; t++)
    {
        if (eep_read(PAGE_ADDR(page), buf, n) == EEP_OK)
        {
            return 1U;
        }
    }
    return 0U;
}

/**
 * @brief   Check if a page is blank (all 0xFF), i.e. holds no data and may be tested.
 * @param   page  Chip page, 0..1023.
 * @return  1 = blank, 0 = holds data or cannot be read (not touched).
 */
static Uint16 page_is_blank(Uint16 page)
{
    Uint16 i;

    if (!page_read(page, buf_rx, EEP_PAGE_SIZE))
    {
        return 0U;
    }
    for (i = 0U; i < EEP_PAGE_SIZE; i++)
    {
        if (buf_rx[i] != 0xFFU)
        {
            return 0U;
        }
    }
    return 1U;
}

/**
 * @brief   Write a whole page with a pattern and check it (eep_write_now: write + read-back).
 * @param   page  Chip page, 0..1023.
 * @param   even  Value for bytes 0, 2, 4 ...
 * @param   odd   Value for bytes 1, 3, 5 ...
 * @return  1 = failed (gave up, or needed a retry: a weak page is not used), 0 = OK.
 */
static Uint16 page_test(Uint16 page, Uint8 even, Uint8 odd)
{
    Uint16 mismatch_before = eep_stats.verify_mismatch;
    Uint16 i;

    for (i = 0U; i < EEP_PAGE_SIZE; i++)
    {
        buf_tx[i] = (i & 1U) ? odd : even;
    }
    if (eep_write_now(PAGE_ADDR(page), buf_tx, EEP_PAGE_SIZE) != EEP_OK)
    {
        return 1U;
    }
    return (eep_stats.verify_mismatch != mismatch_before) ? 1U : 0U;
}

/**
 * @brief   Bad bit of one page in the map (without the lock).
 * @param   page  Chip page, 0..1023.
 * @return  1 = marked bad.
 */
static Uint16 map_bit(Uint16 page)
{
    return (Uint16)((bad_map[page >> 3] >> (page & 7U)) & 1U);
}

/**
 * @brief   Set the bad bit of one page and count it.
 * @param   page  Chip page, 0..1023.
 */
static void mark_bad(Uint16 page)
{
    if (!map_bit(page))
    {
        bad_map[page >> 3] |= (Uint8)(1U << (page & 7U));
        eep_bad_page_count++;
    }
}

/**
 * @brief   A normal save (wear-level log or ring) failed after all retries: mark its page bad.
 *          The map is saved later (eep_map_save_pending(), field check task, contactors open).
 * @param   page  Chip page of the failed slot.
 */
static void mark_bad_in_use(Uint16 page)
{
    if (eep_page_mark_bad(page))
    {
        eep_bad_in_use++;
    }
}

/**
 * @brief   Test every blank page: 0x55/0xAA, 0xAA/0x55 (every bit as 0 and 1), then 0xFF.
 *          The 0xFF pass always runs, also after a failure, so every tested page is left blank
 *          (a later scan sees a failed page as blank again and tests it again).
 *          Pages with data are skipped.
 */
static void scan_all(void)
{
    Uint16 page;
    Uint16 failed;
    Uint16 i;

    for (i = 0U; i < MAP_BYTES; i++)
    {
        bad_map[i] = 0U;
    }
    eep_bad_page_count = 0U;
    eep_scan_skipped = 0U;

    for (page = 0U; page < EEP_PAGE_COUNT; page++)
    {
        if (!page_is_blank(page))
        {
            eep_scan_skipped++;                 /* holds data: keep it, not tested */
            continue;
        }
        failed = page_test(page, 0x55U, 0xAAU);
        if (!failed)
        {
            failed = page_test(page, 0xAAU, 0x55U);
        }
        if (page_test(page, 0xFFU, 0xFFU))      /* always: leave the page blank */
        {
            failed = 1U;
        }
        if (failed)
        {
            mark_bad(page);
        }
    }
}

/**
 * @brief   Read one map copy and add its bad pages to bad_map (OR: a bad page stays bad).
 * @param   page  Chip page in the map area (1016..1023).
 * @param   bits  Out: number of bad pages in this copy (valid copy only).
 * @return  1 = valid copy added; 0 = blank, corrupt or read failed, nothing changed.
 */
static Uint16 map_load(Uint16 page, Uint16 *bits)
{
    Uint16 magic;
    Uint16 stored;
    Uint16 n = 0U;
    Uint16 i;
    Uint16 k;

    if (!page_read(page, buf_rx, MAP_REC_LEN))
    {
        return 0U;
    }
    magic  = (Uint16)(buf_rx[MAP_REC_MAGIC] | (buf_rx[MAP_REC_MAGIC + 1U] << 8));
    stored = (Uint16)(buf_rx[MAP_REC_CRC]   | (buf_rx[MAP_REC_CRC + 1U] << 8));
    if ((magic != MAP_MAGIC) || (stored != eep_crc16(buf_rx, MAP_REC_CRC)))
    {
        return 0U;
    }
    for (i = 0U; i < MAP_BYTES; i++)
    {
        bad_map[i] |= (Uint8)(buf_rx[MAP_REC_MAP + i] & 0xFFU);
        for (k = 0U; k < 8U; k++)
        {
            n += (Uint16)((buf_rx[MAP_REC_MAP + i] >> k) & 1U);
        }
    }
    *bits = n;
    return 1U;
}

/**
 * @brief   Count the bad pages in bad_map.
 * @return  Number of bits set.
 */
static Uint16 map_count(void)
{
    Uint16 n = 0U;
    Uint16 page;

    for (page = 0U; page < EEP_PAGE_COUNT; page++)
    {
        n += map_bit(page);
    }
    return n;
}

/**
 * @brief   Check that the 3 highest good map pages each hold a valid copy of the combined map.
 * @details A valid copy is a subset of the combined map (OR), so it is equal when it has the
 *          same number of bad pages. Copies on pages that are now bad do not count.
 * @param   found  Bit i = page MAP_LAST_PAGE - i holds a valid copy.
 * @param   bits   Bad pages in each valid copy.
 * @return  1 = all copies there and up to date, 0 = save needed.
 */
static Uint16 map_copies_ok(Uint16 found, const Uint16 *bits)
{
    Uint16 good = 0U;
    Uint16 i;

    for (i = 0U; (i < EEP_MAP_PAGES) && (good < EEP_MAP_COPIES); i++)
    {
        if (map_bit(MAP_LAST_PAGE - i))
        {
            continue;
        }
        if (((found & (1U << i)) == 0U) || (bits[i] != eep_bad_page_count))
        {
            return 0U;
        }
        good++;
    }
    return 1U;
}

/**
 * @brief   Write one map copy (eep_write_now: write + read-back).
 * @param   page  Chip page in the map area (1016..1023).
 * @return  1 = written and verified, 0 = failed.
 */
static Uint16 map_save(Uint16 page)
{
    Uint16 crc;
    Uint16 i;

    buf_tx[MAP_REC_MAGIC]      = MAP_MAGIC & 0xFFU;
    buf_tx[MAP_REC_MAGIC + 1U] = (MAP_MAGIC >> 8) & 0xFFU;
    buf_tx[MAP_REC_COUNT]      = eep_bad_page_count & 0xFFU;
    buf_tx[MAP_REC_COUNT + 1U] = (eep_bad_page_count >> 8) & 0xFFU;
    for (i = 0U; i < MAP_BYTES; i++)
    {
        buf_tx[MAP_REC_MAP + i] = bad_map[i] & 0xFFU;
    }
    crc = eep_crc16(buf_tx, MAP_REC_CRC);
    buf_tx[MAP_REC_CRC]      = crc & 0xFFU;
    buf_tx[MAP_REC_CRC + 1U] = (crc >> 8) & 0xFFU;

    return (eep_write_now(PAGE_ADDR(page), buf_tx, MAP_REC_LEN) == EEP_OK) ? 1U : 0U;
}

/* -- Ring logs (32/64-byte records) -- */
/**
 * @brief   Slots in the ring (also on bad pages).
 * @param   r  Ring.
 * @return  pages x slots per page.
 */
static Uint16 ring_total_slots(const eep_ring_t *r)
{
    return (Uint16)(r->pages * (EEP_PAGE_SIZE / r->slot_size));
}

/**
 * @brief   Chip page of a slot.
 * @param   r     Ring.
 * @param   slot  Slot index.
 * @return  Chip page.
 */
static Uint16 slot_page(const eep_ring_t *r, Uint16 slot)
{
    return (Uint16)(r->first_page + slot / (EEP_PAGE_SIZE / r->slot_size));
}

/**
 * @brief   18-bit chip address of a slot.
 * @param   r     Ring.
 * @param   slot  Slot index.
 * @return  Chip address.
 */
static Uint32 ring_slot_addr(const eep_ring_t *r, Uint16 slot)
{
    return ((Uint32)slot_page(r, slot) << 8) |
           (Uint32)((slot % (EEP_PAGE_SIZE / r->slot_size)) * r->slot_size);
}

/**
 * @brief   Next or previous slot on a good page (wraps).
 * @param   r        Ring.
 * @param   slot     Start slot.
 * @param   forward  1 = next, 0 = previous.
 * @return  Slot (the start slot if all other pages are bad).
 */
static Uint16 step(const eep_ring_t *r, Uint16 slot, Uint16 forward)
{
    Uint16 total = ring_total_slots(r);
    Uint16 s = slot;
    Uint16 i;

    for (i = 0U; i < total; i++)
    {
        s = forward ? (Uint16)((s + 1U) % total) : (Uint16)((s + total - 1U) % total);
        if (!eep_page_is_bad(slot_page(r, s)))
        {
            return s;
        }
    }
    return slot;
}

/**
 * @brief   Read a 32-bit value, low byte first.
 * @param   b  Bytes.
 * @return  Value.
 */
static Uint32 get32(const Uint8 *b)
{
    return (Uint32)(b[0] & 0xFFU) | ((Uint32)(b[1] & 0xFFU) << 8) |
           ((Uint32)(b[2] & 0xFFU) << 16) | ((Uint32)(b[3] & 0xFFU) << 24);
}

/**
 * @brief   Check a record: tag, length and CRC.
 * @param   r  Ring.
 * @param   b  Slot bytes.
 * @return  1 = valid record of this ring.
 */
static Uint16 rec_valid(const eep_ring_t *r, const Uint8 *b)
{
    Uint16 crc_pos = (Uint16)(r->slot_size - 2U);
    Uint16 stored = (Uint16)((b[crc_pos] & 0xFFU) | ((b[crc_pos + 1U] & 0xFFU) << 8));
    Uint32 seq = get32(b);

    return ((seq != 0UL) && (seq != 0xFFFFFFFFUL) &&
            ((b[4] & 0xFFU) == (r->tag & 0xFFU)) &&
            ((b[5] & 0xFFU) >= 1U) && ((b[5] & 0xFFU) <= (Uint16)(r->slot_size - 8U)) &&
            (stored == eep_crc16(b, crc_pos))) ? 1U : 0U;
}

/* -- Wear-level logs (16-byte records) -- */
/**
 * @brief   Number of slots in a log.
 * @param   log  Log.
 * @return  page_count x 16.
 */
static Uint16 wl_total_slots(const eep_wl_log_t *log)
{
    return (Uint16)(log->page_count * EEP_WL_SLOTS_PER_PAGE);
}

/**
 * @brief   18-bit chip address of a slot.
 * @param   log   Log.
 * @param   slot  Slot index, 0..total_slots - 1.
 * @return  Chip address.
 */
static Uint32 wl_slot_addr(const eep_wl_log_t *log, Uint16 slot)
{
    Uint16 page = (Uint16)(log->first_page + slot / EEP_WL_SLOTS_PER_PAGE);

    return ((Uint32)page << 8) | (Uint32)((slot % EEP_WL_SLOTS_PER_PAGE) * EEP_WL_SLOT_SIZE);
}

/**
 * @brief   First slot from log->next on a good page.
 * @param   log  Log.
 * @return  Slot, or EEP_WL_NONE if all pages are bad.
 */
static Uint16 pick_slot(eep_wl_log_t *log)
{
    Uint16 total = wl_total_slots(log);
    Uint16 slot = log->next;
    Uint16 tries;

    for (tries = 0U; tries < total; tries++)
    {
        if (!eep_page_is_bad((Uint16)(log->first_page + slot / EEP_WL_SLOTS_PER_PAGE)))
        {
            return slot;
        }
        slot = (Uint16)((slot + 1U) % total);
    }
    return EEP_WL_NONE;
}

/**
 * @brief   Build the record to save in log->rec.
 * @param   log   Log.
 * @param   data  Payload, log->len bytes.
 * @param   seq   Sequence number.
 */
static void build(eep_wl_log_t *log, const Uint8 *data, Uint32 seq)
{
    Uint16 crc;
    Uint16 i;

    log->rec[WL_REC_SEQ]      = (Uint8)(seq & 0xFFUL);
    log->rec[WL_REC_SEQ + 1U] = (Uint8)((seq >> 8) & 0xFFUL);
    log->rec[WL_REC_SEQ + 2U] = (Uint8)((seq >> 16) & 0xFFUL);
    log->rec[WL_REC_SEQ + 3U] = (Uint8)((seq >> 24) & 0xFFUL);
    log->rec[WL_REC_TAG]      = log->tag & 0xFFU;
    log->rec[WL_REC_LEN]      = (Uint8)log->len;
    for (i = 0U; i < EEP_WL_PAYLOAD_MAX; i++)
    {
        log->rec[WL_REC_DATA + i] = (i < log->len) ? (data[i] & 0xFFU) : 0xFFU;
    }
    crc = eep_crc16(log->rec, WL_REC_CRC);
    log->rec[WL_REC_CRC]      = crc & 0xFFU;
    log->rec[WL_REC_CRC + 1U] = (crc >> 8) & 0xFFU;
}

/**
 * @brief   Check one record slot.
 * @param   log  Log the record must belong to (tag and length).
 * @param   r    Record bytes, EEP_WL_SLOT_SIZE.
 * @param   seq  Out: sequence number if valid.
 * @return  1 = valid record of this log, 0 = empty, torn, corrupt or other log.
 */
static Uint16 rec_parse(const eep_wl_log_t *log, const Uint8 *r, Uint32 *seq)
{
    Uint32 s;
    Uint16 stored = (Uint16)((r[WL_REC_CRC] & 0xFFU) | ((r[WL_REC_CRC + 1U] & 0xFFU) << 8));

    if (stored != eep_crc16(r, WL_REC_CRC))
    {
        return 0U;
    }
    if (((r[WL_REC_TAG] & 0xFFU) != (log->tag & 0xFFU)) || ((r[WL_REC_LEN] & 0xFFU) != log->len))
    {
        return 0U;
    }
    s = (Uint32)(r[WL_REC_SEQ] & 0xFFU) | ((Uint32)(r[WL_REC_SEQ + 1U] & 0xFFU) << 8) |
        ((Uint32)(r[WL_REC_SEQ + 2U] & 0xFFU) << 16) | ((Uint32)(r[WL_REC_SEQ + 3U] & 0xFFU) << 24);
    if ((s == 0UL) || (s == 0xFFFFFFFFUL))
    {
        return 0U;
    }
    *seq = s;
    return 1U;
}

/**
 * @brief   A save is written and verified: it is now the newest record.
 * @param   log   Log.
 * @param   slot  Slot that was saved.
 */
static void save_ok(eep_wl_log_t *log, Uint16 slot)
{
    Uint16 i;

    log->slot = slot;
    for (i = 0U; i < log->len; i++)
    {
        log->data[i] = log->rec[WL_REC_DATA + i];
    }
    log->valid = 1U;
    log->last = EEP_WL_OK;
}

/* end of file */
