/**
 * @file    eeprom_service.c
 * @brief   EEPROM services on CAN request (0xED -> 0x35): logger pages, dump, field check.
 * @details Parts (same order in eeprom_service.h and eeprom_service.c):
 *            1. Logger pages 7..13 (was bms_logger_can.c/.h)
 *            2. EEPROM dump, pages 14/15 (was eeprom_dump.c/.h)
 *            3. Field health check, pages 16/17 (was eeprom_fieldcheck.c/.h)
 *          Descriptions: see eeprom_service.h.
 * @author  Danushka Weerasinghe
 * @date    2026-11-18
 */

/* Hardware includes ---------------------------------------------------------*/
#include "DSP28x_Project.h"         /* Uint8, Uint16, Uint32, int16, CpuTimer0, DELAY_US */

/* Own includes --------------------------------------------------------------*/
#include "eeprom_service.h"
#include "bms_logger.h"             /* log_summary, log_err, trips, events */
#include "eeprom_core.h"            /* access layer, bad-page map, rings, wear-level logs */

/* Private defines -----------------------------------------------------------*/
/* -- Logger pages 7..13 -- */
#define PAGE_LAST_SUMMARY           12U     /**< Last summary page (7..12) */

/* -- EEPROM dump, pages 14/15 -- */
#define DUMP_CHIP_PAGES             1024U   /**< Pages in the chip */
#define PART_BYTES                  64U     /**< Bytes read at once (16 frames) */
#define PARTS_PER_PAGE              (EEP_PAGE_BYTES / PART_BYTES)
#define FRAME_BYTES                 4U      /**< EEPROM bytes per data frame */
#define FRAMES_PER_PART             (PART_BYTES / FRAME_BYTES)
#define DUMP_READ_TRIES             3U      /**< I2C read attempts before a part is skipped */
#define AREA_MAX                    5U      /**< Areas in the "used" list */

/* -- Field health check, pages 16/17 -- */
#define FHC_CHIP_PAGES              1024U   /**< Pages in the chip */
#define PAGE_BYTES                  256U    /**< Bytes per page */
#define CHUNK_BYTES                 64U     /**< Bytes per test write */
#define CHUNKS                      (PAGE_BYTES / CHUNK_BYTES)
#define FHC_READ_TRIES              3U      /**< Read attempts before a page is given up */
#define STATUS_TICKS                20U     /**< Status frame period while running: 1 s (50 ms ticks) */

#define MARK_FIRST_PAGE             934U    /**< Marker candidates: block 0x57 pages 166..168 */
#define MARK_PAGES                  3U      /**< Marker candidate pages (never tested) */
#define MARK_MAGIC_0                0x46U   /**< Marker byte 0 'F' */
#define MARK_MAGIC_1                0x43U   /**< Marker byte 1 'C' */

#define RING_SLOT                   32U     /**< Result log slot, bytes */
#define RING_TAG                    0x12U   /**< Result log tag */
#define RESULT_LEN                  24U     /**< Result payload, bytes (slot - 8) */

/* Test steps of one page: 0 = marker, then rounds x 3 patterns x 4 chunks, then clear marker.
   Check: 1 round (steps 1..12, clear 13). Re-test: 3 rounds (steps 1..36, clear 37). */
#define STEP_MARK                   0U
#define PATTERNS                    3U      /**< 55/AA, AA/55, FF */
#define RETEST_ROUNDS               3U      /**< Re-test: every round must pass without a retry */

#define SAT8(v)                     (((v) > 255U) ? 255U : (v))

/* Private enums -------------------------------------------------------------*/
/* -- Field health check, pages 16/17 -- */
/**
 * @brief   Internal step.
 */
typedef enum
{
    SUB_OFF = 0,                    /**< No check running */
    SUB_READ,                       /**< Read the next page */
    SUB_TEST,                       /**< Pattern test of a blank page */
    SUB_MAP,                        /**< Save the map (new bad pages) */
    SUB_RESULT,                     /**< Queue the result record */
    SUB_POLL                        /**< Wait for the result record */
} fhc_sub_t;

/* Private types -------------------------------------------------------------*/
/* -- EEPROM dump, pages 14/15 -- */
/**
 * @brief   One run of chip pages.
 */
typedef struct
{
    Uint16 first;                   /**< First chip page */
    Uint16 count;                   /**< Pages */
} dump_area_t;

/* Private constants ---------------------------------------------------------*/
/* -- EEPROM dump, pages 14/15 -- */
/** Used areas (chip pages), see README "EEPROM layout" */
static const dump_area_t used_areas[AREA_MAX] =
{
    {    0U,   5U },                /* 0x54 pages 0..4: old config/energy/cal, old SOH, config A/B */
    {  258U,   1U },                /* 0x55 page 2: old SOC */
    {  512U,  16U },                /* 0x56 pages 0..15: SOC log, energy log */
    {  768U, 189U },                /* 0x57 pages 0..188: logger summary A/B, trip ring, event ring, check results + marker, trip profiles, top-10 A/B */
    { EEP_MAP_FIRST_PAGE, EEP_MAP_PAGES }   /* 0x57 pages 248..255: bad-page map copies */
};

/* Private function prototypes -----------------------------------------------*/
/* -- Logger pages 7..13 -- */
static void   can_put16(Uint16 *d, Uint16 pos, Uint16 v);
static void   can_put32(Uint16 *d, Uint16 pos, Uint32 v);
static Uint16 to_int8(int16 v);
static void   fill_page(Uint16 *d, Uint16 page, Uint16 err_idx);

/* -- EEPROM dump, pages 14/15 -- */
static void start(Uint16 mode, Uint16 first, Uint16 count, Uint16 allowed);
static void next_part(void);
static void fill_status(Uint16 *d, Uint16 state);

/* -- Field health check, pages 16/17 -- */
static void   take_request(Uint16 cmd, Uint16 arg, Uint16 allowed);
static void   start_check(Uint16 mode, Uint16 allowed);
static void   start_page_test(void);
static void   step(Uint16 allowed);
static void   step_read(void);
static void   step_test(void);
static void   next_page(void);
static void   finish(Uint16 state);
static Uint16 skip_page(Uint16 page);
static Uint16 is_blank(const Uint8 *b);
static void   check_records(Uint16 page, const Uint8 *b);
static void   check_slots(const Uint8 *b, Uint16 size);
static void   check_rec(const Uint8 *b, Uint16 id, Uint16 crc_pos);
static void   build_result_frame(void);
static Uint16 crc_part(Uint16 crc, const Uint8 *d, Uint16 n);
static Uint16 get16(const Uint8 *b, Uint16 pos);
static Uint32 get32(const Uint8 *b, Uint16 pos);
static void   put16(Uint8 *b, Uint16 pos, Uint16 v);
static void   put32(Uint8 *b, Uint16 pos, Uint32 v);

/* Global variables ----------------------------------------------------------*/
/* -- Logger pages 7..13 -- */
Uint16 logcan_frames_sent = 0U;             /**< See eeprom_service.h */

/* -- EEPROM dump, pages 14/15 -- */
Uint16 dump_state = DUMP_ST_IDLE;           /**< See eeprom_service.h */
Uint16 dump_pages_sent = 0U;                /**< See eeprom_service.h */
Uint16 dump_pages_total = 0U;               /**< See eeprom_service.h */
Uint16 dump_read_errors = 0U;               /**< See eeprom_service.h */

/* -- Field health check, pages 16/17 -- */
Uint16 fhc_state = FHC_ST_IDLE;             /**< See eeprom_service.h */
Uint16 fhc_page = 0U;                       /**< See eeprom_service.h */
Uint16 fhc_tested = 0U;                     /**< See eeprom_service.h */
Uint16 fhc_data_pages = 0U;                 /**< See eeprom_service.h */
Uint16 fhc_new_bad = 0U;                    /**< See eeprom_service.h */
Uint16 fhc_records = 0U;                    /**< See eeprom_service.h */
Uint16 fhc_corrupt = 0U;                    /**< See eeprom_service.h */
Uint16 fhc_read_errors = 0U;                /**< See eeprom_service.h */
Uint16 fhc_repaired = 0U;                   /**< See eeprom_service.h */
Uint16 fhc_mode = FHC_MODE_CHECK;           /**< See eeprom_service.h */
Uint16 fhc_recovered = 0U;                  /**< See eeprom_service.h */
Uint16 fhc_still_bad = 0U;                  /**< See eeprom_service.h */

/* Private variables ---------------------------------------------------------*/
/* -- Logger pages 7..13 -- */
static volatile Uint16 req_page = 0U;       /**< Requested page (set by the CAN interrupt) */
static volatile Uint16 logcan_req_new = 0U;        /**< 1 = a new request is waiting */
static Uint16 cur_page = 0U;                /**< Page sent next, 0 = no request running */
static Uint16 cur_last = 0U;                /**< Last page of the running request */
static Uint16 cur_err = 0U;                 /**< Next error table index on page 13 */

/* -- EEPROM dump, pages 14/15 -- */
static volatile Uint16 req_mode = 0U;       /**< Requested mode (set by the CAN interrupt) */
static volatile Uint16 req_first = 0U;      /**< Requested first page */
static volatile Uint16 req_count = 0U;      /**< Requested page count */
static volatile Uint16 dump_req_new = 0U;   /**< 1 = a new request is waiting */

static dump_area_t areas[AREA_MAX];         /**< Areas of the running dump */
static Uint16 area_n = 0U;                  /**< Areas in use */
static Uint16 area_i = 0U;                  /**< Current area */
static Uint16 dump_cur_page = 0U;           /**< Current chip page */
static Uint16 part = 0U;                    /**< Current 64-byte part in the page */
static Uint16 frame = FRAMES_PER_PART;      /**< Next frame in buf, FRAMES_PER_PART = buf empty */
static Uint16 dump_tries = 0U;              /**< Failed reads of the current part */
static Uint16 running = 0U;                 /**< 1 = dump data still to send */
static Uint16 dump_status_due = 0U;         /**< State to send in a status frame, 0 = none */
static Uint16 status_page = 0U;             /**< Page reported in that status frame */
static Uint8  dump_buf[PART_BYTES];         /**< Current part */

/* -- Field health check, pages 16/17 -- */
static volatile Uint16 req_cmd = 0U;        /**< Request command (set by the CAN interrupt) */
static volatile Uint16 req_arg = 0U;        /**< Request argument */
static volatile Uint16 fhc_req_new = 0U;    /**< 1 = a new request is waiting */

static eep_ring_t ring = RING_INIT(FHC_RING_FIRST_PAGE, FHC_RING_PAGES, RING_SLOT, RING_TAG); /**< Result log */
static Uint16 sub = SUB_OFF;                /**< Internal step */
static Uint16 end_req = 0U;                 /**< fhc_state_t to end with, 0 = keep going */
static Uint16 save_fail = 0U;               /**< 1 = map or result save failed */
static Uint16 tstep = 0U;                   /**< Test step of the current page */
static Uint16 step_ff = 0U;                 /**< First step of the last 0xFF pass (leaves the page blank) */
static Uint16 step_clear = 0U;              /**< Step that clears the marker (page done) */
static Uint16 failed = 0U;                  /**< 1 = current page failed a test */
static Uint16 fhc_tries = 0U;               /**< Failed reads of the current page */
static Uint16 mark_page = EEP_PAGE_NONE;    /**< Marker page (first good candidate) */
static Uint16 ls_open = 0U;                 /**< Logger summary: second page expected next, 0 = none */
static Uint16 ls_crc = 0U;                  /**< Logger summary: CRC over the first page */
static Uint32 last_tick = 0UL;              /**< Tick of the last step */
static Uint32 last_status = 0UL;            /**< Tick of the last status frame */
static Uint16 fhc_status_due = 0U;          /**< 1 = send a status frame */
static Uint16 result_req = 0U;              /**< 1 = read a stored result */
static Uint16 result_age = 0U;              /**< Age to read */
static Uint16 result_due = 0U;              /**< 1 = result frame ready */
static Uint16 result_frame[8];              /**< Page 17 frame */
static Uint8  fhc_buf[PAGE_BYTES];          /**< Page read / test pattern / result record */

/* Public functions ----------------------------------------------------------*/
/* -- Logger pages 7..13 -- */
/**
 * @brief   Request logger pages.
 * @see     eeprom_service.h
 */
void logcan_request(Uint16 page)
{
    page &= 0xFFU;
    if (((page >= LOGCAN_PAGE_FIRST) && (page <= LOGCAN_PAGE_ERRORS)) || (page == LOGCAN_REQ_ALL))
    {
        req_page = page;
        logcan_req_new = 1U;                           /* set last: logcan_fill() reads it first */
    }
}

/**
 * @brief   Fill the next logger frame if a request is running.
 * @see     eeprom_service.h
 */
Uint16 logcan_fill(Uint16 *d)
{
    if (logclear_fill(d))                       /* logger clear status, page 20 (step 14) */
    {
        logcan_frames_sent++;
        return 1U;
    }
    if (logcan_req_new)
    {
        Uint16 p = req_page;

        logcan_req_new = 0U;
        cur_page = (p == LOGCAN_REQ_ALL) ? LOGCAN_PAGE_FIRST : p;
        cur_last = (p == LOGCAN_REQ_ALL) ? LOGCAN_PAGE_ERRORS : p;
        cur_err = 0U;
    }
    if (cur_page == 0U)
    {
        return 0U;
    }

    fill_page(d, cur_page, cur_err);
    logcan_frames_sent++;

    if (cur_page == LOGCAN_PAGE_ERRORS)
    {
        cur_err++;
        if (cur_err >= LOG_ERR_COUNT)
        {
            cur_page = 0U;                      /* all error codes sent: request done */
        }
    }
    else if (cur_page >= cur_last)
    {
        cur_page = 0U;                          /* single page done */
    }
    else
    {
        cur_page++;
    }
    return 1U;
}

/* -- EEPROM dump, pages 14/15 -- */
/**
 * @brief   Request a dump.
 * @see     eeprom_service.h
 */
void dump_request(Uint16 mode, Uint16 first, Uint16 count)
{
    req_mode = mode;
    req_first = first;
    req_count = count;
    dump_req_new = 1U;                               /* set last: dump_fill() reads it first */
}

/**
 * @brief   Fill the next dump frame.
 * @see     eeprom_service.h
 */
Uint16 dump_fill(Uint16 *d, Uint16 allowed)
{
    Uint16 i;
    eep_result_t rc;

    if (dump_req_new)
    {
        dump_req_new = 0U;
        start(req_mode, req_first, req_count, allowed);
    }

    if (dump_status_due != 0U)
    {
        fill_status(d, dump_status_due);
        dump_status_due = 0U;
        return 1U;
    }
    if (!running)
    {
        return 0U;
    }
    if (!allowed)
    {
        running = 0U;                           /* contactors closed: stop and report */
        dump_state = DUMP_ST_ABORTED;
        status_page = dump_cur_page;
        fill_status(d, DUMP_ST_ABORTED);
        return 1U;
    }

    if (frame >= FRAMES_PER_PART)               /* buffer empty: read the next part */
    {
        rc = eep_read(((Uint32)dump_cur_page << 8) | ((Uint32)part * PART_BYTES), dump_buf, PART_BYTES);
        if (rc == EEP_ERR_BUSY)
        {
            return 0U;                          /* write cycle running: try on the next pass */
        }
        if (rc != EEP_OK)
        {
            dump_tries++;
            if (dump_tries < DUMP_READ_TRIES)
            {
                return 0U;
            }
            dump_read_errors++;                 /* give up on this part, report it, go on */
            status_page = dump_cur_page;
            next_part();
            fill_status(d, DUMP_ST_READ_ERR);
            return 1U;
        }
        dump_tries = 0U;
        frame = 0U;
    }

    d[0] = DUMP_PAGE_DATA;
    d[1] = dump_cur_page & 0xFFU;
    d[2] = (dump_cur_page >> 8) & 0xFFU;
    d[3] = (part * FRAMES_PER_PART) + frame;    /* offset / 4 */
    for (i = 0U; i < FRAME_BYTES; i++)
    {
        d[4U + i] = dump_buf[(frame * FRAME_BYTES) + i] & 0xFFU;
    }
    frame++;
    if (frame >= FRAMES_PER_PART)
    {
        next_part();
    }
    return 1U;
}

/* -- Field health check, pages 16/17 -- */
/**
 * @brief   Start-up: repair a page left by a power loss during a test, find the result log.
 * @see     eeprom_service.h
 */
void fhc_init(void)
{
    Uint16 list[MARK_PAGES];
    Uint16 i;
    Uint16 p;
    Uint16 ok = 0U;

    for (i = 0U; i < MARK_PAGES; i++)
    {
        list[i] = MARK_FIRST_PAGE + i;
    }
    mark_page = eep_pick_page(list, MARK_PAGES);
    if (mark_page != EEP_PAGE_NONE)
    {
        for (i = 0U; (i < FHC_READ_TRIES) && !ok; i++)
        {
            ok = (eep_read((Uint32)mark_page << 8, fhc_buf, 4U) == EEP_OK) ? 1U : 0U;
        }
        if (ok && ((fhc_buf[0] & 0xFFU) == MARK_MAGIC_0) && ((fhc_buf[1] & 0xFFU) == MARK_MAGIC_1))
        {
            p = (fhc_buf[2] & 0xFFU) | ((fhc_buf[3] & 0xFFU) << 8);
            if ((p < FHC_CHIP_PAGES) && (!skip_page(p) || eep_page_is_bad(p)))   /* bad: re-test page */
            {
                for (i = 0U; i < CHUNK_BYTES; i++)
                {
                    fhc_buf[i] = 0xFFU;
                }
                for (i = 0U; i < CHUNKS; i++)   /* the page was blank before its test */
                {
                    (void)eep_write_now(((Uint32)p << 8) + ((Uint32)i * CHUNK_BYTES), fhc_buf, CHUNK_BYTES);
                }
                fhc_repaired = 1U;
            }
            for (i = 0U; i < 4U; i++)
            {
                fhc_buf[i] = 0xFFU;
            }
            (void)eep_write_now((Uint32)mark_page << 8, fhc_buf, 4U);   /* clear the marker */
        }
    }
    ring_init(&ring);
}

/**
 * @brief   Request.
 * @see     eeprom_service.h
 */
void fhc_request(Uint16 cmd, Uint16 arg)
{
    req_cmd = cmd & 0xFFU;
    req_arg = arg & 0xFFU;
    fhc_req_new = 1U;                               /* set last: fhc_task() reads it first */
}

/**
 * @brief   Run the check.
 * @see     eeprom_service.h
 */
void fhc_task(Uint16 allowed)
{
    Uint16 n;

    if (fhc_req_new)
    {
        fhc_req_new = 0U;
        take_request(req_cmd, req_arg, allowed);
    }
    if ((sub == SUB_OFF) && allowed && eep_map_save_pending() && eep_idle())
    {
        (void)eep_map_save();                   /* a normal save failed and marked a page bad: store the map */
    }
    if ((sub == SUB_OFF) && !result_req)
    {
        return;
    }
    if (CpuTimer0.InterruptCount == last_tick)
    {
        return;                                 /* one tick = at most FHC_STEPS_PER_TICK steps */
    }
    last_tick = CpuTimer0.InterruptCount;

    if (result_req && eep_idle())
    {
        result_req = 0U;
        build_result_frame();
    }
    for (n = 0U; (n < FHC_STEPS_PER_TICK) && (sub != SUB_OFF); n++)
    {
        step(allowed);
    }
}

/**
 * @brief   Fill a page 16/17 frame if one is due.
 * @see     eeprom_service.h
 */
Uint16 fhc_fill(Uint16 *d)
{
    Uint16 i;
    Uint16 progress;

    if (result_due)
    {
        result_due = 0U;
        for (i = 0U; i < 8U; i++)
        {
            d[i] = result_frame[i];
        }
        return 1U;
    }
    if ((fhc_state == FHC_ST_RUNNING) && ((CpuTimer0.InterruptCount - last_status) >= STATUS_TICKS))
    {
        fhc_status_due = 1U;
    }
    if (!fhc_status_due)
    {
        return 0U;
    }
    fhc_status_due = 0U;
    last_status = CpuTimer0.InterruptCount;

    progress = (Uint16)(((Uint32)((fhc_page > FHC_CHIP_PAGES) ? FHC_CHIP_PAGES : fhc_page) * 100UL) / FHC_CHIP_PAGES);
    if (fhc_mode == FHC_MODE_RETEST)
    {
        d[0] = FHC_PAGE_RETEST;
        d[1] = fhc_state & 0xFFU;
        d[2] = progress;
        d[3] = fhc_tested & 0xFFU;
        d[4] = (fhc_tested >> 8) & 0xFFU;
        d[5] = SAT8(fhc_recovered);
        d[6] = eep_bad_page_count & 0xFFU;
        d[7] = (eep_bad_page_count >> 8) & 0xFFU;
        return 1U;
    }
    d[0] = FHC_PAGE_STATUS;
    d[1] = fhc_state & 0xFFU;
    d[2] = progress;
    d[3] = SAT8(fhc_new_bad);
    d[4] = eep_bad_page_count & 0xFFU;
    d[5] = (eep_bad_page_count >> 8) & 0xFFU;
    d[6] = SAT8(fhc_corrupt);
    d[7] = SAT8(fhc_read_errors);
    return 1U;
}

/* Private functions ---------------------------------------------------------*/
/* -- Logger pages 7..13 -- */
/**
 * @brief   Store a 16-bit value, low byte first.
 * @param   d    Frame bytes.
 * @param   pos  Byte position.
 * @param   v    Value.
 */
static void can_put16(Uint16 *d, Uint16 pos, Uint16 v)
{
    d[pos]      = v & 0xFFU;
    d[pos + 1U] = (v >> 8) & 0xFFU;
}

/**
 * @brief   Store a 32-bit value, low byte first.
 * @param   d    Frame bytes.
 * @param   pos  Byte position.
 * @param   v    Value.
 */
static void can_put32(Uint16 *d, Uint16 pos, Uint32 v)
{
    can_put16(d, pos, (Uint16)(v & 0xFFFFUL));
    can_put16(d, (Uint16)(pos + 2U), (Uint16)(v >> 16));
}

/**
 * @brief   Temperature to one signed byte (limited to -128..127).
 * @param   v  degC.
 * @return  Byte (two's complement).
 */
static Uint16 to_int8(int16 v)
{
    if (v < -128)
    {
        v = -128;
    }
    else if (v > 127)
    {
        v = 127;
    }
    return (Uint16)v & 0xFFU;
}

/**
 * @brief   Fill one 0x35 logger page.
 * @param   d        Frame bytes 0..7.
 * @param   page     7..13.
 * @param   err_idx  Error table index (page 13 only).
 */
static void fill_page(Uint16 *d, Uint16 page, Uint16 err_idx)
{
    Uint16 i;
    Uint32 v;

    for (i = 0U; i < 8U; i++)
    {
        d[i] = 0U;
    }
    d[0] = page;

    switch (page)
    {
        case 7U:
            d[1] = to_int8(log_summary.temp_max.value);
            d[2] = log_summary.temp_max.id & 0xFFU;
            d[3] = to_int8(log_summary.temp_min.value);
            d[4] = log_summary.temp_min.id & 0xFFU;
            d[5] = (log_summary.delta_t.value > 255) ? 255U :
                   ((log_summary.delta_t.value < 0) ? 0U : (Uint16)log_summary.delta_t.value);
            break;

        case 8U:
            can_put16(d, 1U, (Uint16)log_summary.cell_max.value);
            d[3] = log_summary.cell_max.id & 0xFFU;
            can_put16(d, 4U, (Uint16)log_summary.cell_min.value);
            d[6] = log_summary.cell_min.id & 0xFFU;
            break;

        case 9U:
            can_put16(d, 1U, (Uint16)log_summary.delta_v.value);
            can_put16(d, 3U, (Uint16)log_summary.dischg_max.value);
            can_put16(d, 5U, (Uint16)log_summary.chg_max.value);
            break;

        case 10U:
            v = log_summary.chiller_on_s / 60UL;
            if (v > 0xFFFFFFUL)
            {
                v = 0xFFFFFFUL;                 /* 24-bit signal */
            }
            d[1] = (Uint16)(v & 0xFFUL);
            d[2] = (Uint16)((v >> 8) & 0xFFUL);
            d[3] = (Uint16)((v >> 16) & 0xFFUL);
            can_put16(d, 4U, log_summary.chiller_cycles);
            break;

        case 11U:
            can_put32(d, 1U, log_summary.bms_on_s / 60UL);
            can_put16(d, 5U, log_summary.trip_count);
            break;

        case PAGE_LAST_SUMMARY:
            can_put32(d, 1U, log_summary.last_odo);
            break;

        case LOGCAN_PAGE_ERRORS:
            if (err_idx < LOG_ERR_COUNT)
            {
                d[1] = logger_err_code(err_idx);
                can_put16(d, 2U, log_err[err_idx].count);
                can_put32(d, 4U, log_err[err_idx].active_s);
            }
            break;

        default:
            break;
    }
}

/* -- EEPROM dump, pages 14/15 -- */
/**
 * @brief   Take a request: set up the page list, or stop.
 * @param   mode     DUMP_MODE_xxx.
 * @param   first    First page (range).
 * @param   count    Page count (range), 0 = 1.
 * @param   allowed  1 = contactors open.
 */
static void start(Uint16 mode, Uint16 first, Uint16 count, Uint16 allowed)
{
    Uint16 i;

    mode &= 0xFFU;
    count &= 0xFFU;
    if (mode == DUMP_MODE_STOP)
    {
        if (running)
        {
            running = 0U;
            dump_state = DUMP_ST_STOPPED;
            status_page = dump_cur_page;
            dump_status_due = DUMP_ST_STOPPED;
        }
        return;
    }

    running = 0U;
    area_n = 0U;
    if (mode == DUMP_MODE_USED)
    {
        for (i = 0U; i < AREA_MAX; i++)
        {
            areas[i] = used_areas[i];
        }
        area_n = AREA_MAX;
    }
    else if (mode == DUMP_MODE_ALL)
    {
        areas[0].first = 0U;
        areas[0].count = DUMP_CHIP_PAGES;
        area_n = 1U;
    }
    else if ((mode == DUMP_MODE_RANGE) && (first < DUMP_CHIP_PAGES))
    {
        if (count == 0U)
        {
            count = 1U;
        }
        if (count > (DUMP_CHIP_PAGES - first))
        {
            count = DUMP_CHIP_PAGES - first;         /* do not run past the last page */
        }
        areas[0].first = first;
        areas[0].count = count;
        area_n = 1U;
    }

    dump_pages_sent = 0U;
    dump_pages_total = 0U;
    for (i = 0U; i < area_n; i++)
    {
        dump_pages_total += areas[i].count;
    }

    status_page = (area_n > 0U) ? areas[0].first : 0U;
    if ((area_n == 0U) || !allowed)
    {
        dump_pages_total = 0U;
        dump_state = DUMP_ST_REFUSED;           /* bad request or contactors closed */
        dump_status_due = DUMP_ST_REFUSED;
        return;
    }

    area_i = 0U;
    dump_cur_page = areas[0].first;
    part = 0U;
    frame = FRAMES_PER_PART;
    dump_tries = 0U;
    running = 1U;
    dump_state = DUMP_ST_RUNNING;
    dump_status_due = DUMP_ST_RUNNING;
}

/**
 * @brief   Move to the next 64-byte part; at the end of the last page, finish the dump.
 */
static void next_part(void)
{
    frame = FRAMES_PER_PART;
    dump_tries = 0U;
    part++;
    if (part < PARTS_PER_PAGE)
    {
        return;
    }

    part = 0U;
    dump_pages_sent++;
    if (dump_cur_page < (areas[area_i].first + areas[area_i].count - 1U))
    {
        dump_cur_page++;
        return;
    }
    area_i++;
    if (area_i < area_n)
    {
        dump_cur_page = areas[area_i].first;
        return;
    }

    running = 0U;                               /* last page sent */
    dump_state = DUMP_ST_DONE;
    status_page = dump_cur_page;
    if (dump_status_due == 0U)
    {
        dump_status_due = DUMP_ST_DONE;
    }
}

/**
 * @brief   Fill a status frame (page 15).
 * @param   d      Frame bytes 0..7.
 * @param   state  dump_state_t.
 */
static void fill_status(Uint16 *d, Uint16 state)
{
    d[0] = DUMP_PAGE_STATUS;
    d[1] = state & 0xFFU;
    d[2] = status_page & 0xFFU;
    d[3] = (status_page >> 8) & 0xFFU;
    d[4] = dump_pages_sent & 0xFFU;
    d[5] = (dump_pages_sent >> 8) & 0xFFU;
    d[6] = dump_pages_total & 0xFFU;
    d[7] = (dump_pages_total >> 8) & 0xFFU;
}

/* -- Field health check, pages 16/17 -- */
/**
 * @brief   Take a request.
 * @param   cmd      FHC_CMD_xxx.
 * @param   arg      Age for FHC_CMD_RESULT.
 * @param   allowed  1 = contactors open.
 */
static void take_request(Uint16 cmd, Uint16 arg, Uint16 allowed)
{
    switch (cmd)
    {
        case FHC_CMD_START:
            start_check(FHC_MODE_CHECK, allowed);
            break;

        case FHC_CMD_RETEST:
            start_check(FHC_MODE_RETEST, allowed);
            break;

        case FHC_CMD_STOP:
            if (((sub == SUB_READ) || (sub == SUB_TEST)) && (end_req == 0U))
            {
                end_req = FHC_ST_STOPPED;
            }
            break;

        case FHC_CMD_STATUS:
            fhc_status_due = 1U;
            break;

        case FHC_CMD_RESULT:
            result_age = arg;
            result_req = 1U;
            break;

        default:
            break;
    }
}

/**
 * @brief   Start a check or a re-test (refused while one runs or the contactors are closed).
 * @param   mode     FHC_MODE_CHECK or FHC_MODE_RETEST.
 * @param   allowed  1 = contactors open.
 */
static void start_check(Uint16 mode, Uint16 allowed)
{
    if (sub == SUB_OFF)
    {
        fhc_mode = mode;
        if (allowed)
        {
            fhc_page = 0U;
            fhc_tested = 0U;
            fhc_data_pages = 0U;
            fhc_new_bad = 0U;
            fhc_records = 0U;
            fhc_corrupt = 0U;
            fhc_read_errors = 0U;
            fhc_recovered = 0U;
            fhc_still_bad = 0U;
            end_req = 0U;
            save_fail = 0U;
            fhc_tries = 0U;
            ls_open = 0U;
            sub = SUB_READ;
            fhc_state = FHC_ST_RUNNING;
        }
        else
        {
            fhc_state = FHC_ST_REFUSED;
        }
    }
    fhc_status_due = 1U;                        /* running already: just report */
}

/**
 * @brief   One EEPROM step of the check.
 * @param   allowed  1 = contactors open.
 */
static void step(Uint16 allowed)
{
    ring_result_t r;
    Uint8 *p = fhc_buf;

    if (((sub == SUB_READ) || (sub == SUB_TEST)) && (end_req == 0U) && !allowed)
    {
        end_req = FHC_ST_ABORTED;               /* contactors closed: finish the page, then stop */
    }

    switch (sub)
    {
        case SUB_READ:
            step_read();
            break;

        case SUB_TEST:
            step_test();
            break;

        case SUB_MAP:
            if ((fhc_new_bad != 0U) || (fhc_recovered != 0U) || eep_map_save_pending())
            {
                if (!eep_idle())
                {
                    return;
                }
                if (!eep_map_save())
                {
                    save_fail = 1U;
                }
            }
            sub = SUB_RESULT;
            break;

        case SUB_RESULT:
            if (end_req != FHC_ST_DONE)
            {
                finish(end_req);                /* stopped / aborted: no result record */
                return;
            }
            put32(p, 0U, log_summary.bms_on_s / 60UL);
            put32(p, 4U, log_summary.last_odo);
            put16(p, 8U, fhc_tested);           /* check: blank pages tested; re-test: bad pages tested */
            if (fhc_mode == FHC_MODE_RETEST)
            {
                put16(p, 10U, fhc_recovered);
                put16(p, 12U, fhc_still_bad);
                put16(p, 16U, 0U);
                put16(p, 18U, 0U);
                put16(p, 20U, 0U);
            }
            else
            {
                put16(p, 10U, fhc_data_pages);
                put16(p, 12U, fhc_new_bad);
                put16(p, 16U, fhc_records);
                put16(p, 18U, fhc_corrupt);
                put16(p, 20U, fhc_read_errors);
            }
            put16(p, 14U, eep_bad_page_count);
            p[22] = FHC_ST_DONE;
            p[23] = fhc_mode & 0xFFU;           /* 0 = check, 1 = re-test */
            r = ring_save(&ring, p, RESULT_LEN);
            if (r == RING_OK)
            {
                sub = SUB_POLL;
            }
            else if (r == RING_ERR)
            {
                save_fail = 1U;
                finish(FHC_ST_DONE);
            }
            break;

        case SUB_POLL:
            r = ring_poll(&ring);
            if (r == RING_PENDING)
            {
                return;
            }
            if (r == RING_ERR)
            {
                save_fail = 1U;
            }
            finish(FHC_ST_DONE);
            break;

        default:
            sub = SUB_OFF;
            break;
    }
}

/**
 * @brief   Read the next page that is not bad, then test it (blank) or check its records (data).
 */
static void step_read(void)
{
    eep_result_t rc;

    if (end_req == 0U)
    {
        while ((fhc_page < FHC_CHIP_PAGES) &&
               ((fhc_mode == FHC_MODE_RETEST) ? !eep_page_is_bad(fhc_page) : eep_page_is_bad(fhc_page)))
        {
            fhc_page++;                         /* check: skip bad pages; re-test: only bad pages */
        }
        if (fhc_page >= FHC_CHIP_PAGES)
        {
            end_req = FHC_ST_DONE;
        }
    }
    if (end_req != 0U)
    {
        eep_page_lock(EEP_PAGE_NONE);
        sub = SUB_MAP;
        return;
    }
    if (fhc_mode == FHC_MODE_RETEST)
    {
        start_page_test();                      /* bad page: no log uses it, so it can be written */
        return;
    }

    eep_page_lock(fhc_page);                    /* from now on the logs do not write into it */
    if (!eep_idle())
    {
        return;                                 /* a queued write may still go to this page */
    }
    rc = eep_read((Uint32)fhc_page << 8, fhc_buf, PAGE_BYTES);
    if (rc == EEP_ERR_BUSY)
    {
        return;
    }
    if (rc != EEP_OK)
    {
        if (++fhc_tries < FHC_READ_TRIES)
        {
            return;
        }
        fhc_read_errors++;
        next_page();
        return;
    }

    if (!is_blank(fhc_buf))
    {
        fhc_data_pages++;                       /* data: read only */
        check_records(fhc_page, fhc_buf);
        next_page();
    }
    else if (skip_page(fhc_page))
    {
        next_page();                            /* marker / map pages are never tested */
    }
    else
    {
        start_page_test();
    }
}

/**
 * @brief   Start the pattern test of fhc_page: 1 round (check) or RETEST_ROUNDS rounds (re-test).
 */
static void start_page_test(void)
{
    Uint16 rounds = (fhc_mode == FHC_MODE_RETEST) ? RETEST_ROUNDS : 1U;

    step_clear = (Uint16)(rounds * PATTERNS * CHUNKS + 1U);
    step_ff = (Uint16)(step_clear - CHUNKS);
    tstep = STEP_MARK;
    failed = 0U;
    sub = SUB_TEST;
}

/**
 * @brief   One write of the pattern test of a blank page (eep_write_now: write + read-back).
 */
static void step_test(void)
{
    Uint32 addr;
    Uint16 i;
    Uint16 pat;
    Uint16 even;
    Uint16 odd;
    Uint16 mismatch;
    eep_result_t rc;

    if (!eep_idle())
    {
        return;
    }
    if ((end_req != 0U) && (tstep == STEP_MARK))
    {
        next_page();                            /* nothing written yet */
        return;
    }
    if ((end_req != 0U) && (tstep > STEP_MARK) && (tstep < step_ff))
    {
        tstep = step_ff;                        /* stopping: write the page back to 0xFF */
    }

    if ((tstep == STEP_MARK) || (tstep == step_clear))
    {
        fhc_buf[0] = (tstep == STEP_MARK) ? MARK_MAGIC_0 : 0xFFU;
        fhc_buf[1] = (tstep == STEP_MARK) ? MARK_MAGIC_1 : 0xFFU;
        fhc_buf[2] = (tstep == STEP_MARK) ? (fhc_page & 0xFFU) : 0xFFU;
        fhc_buf[3] = (tstep == STEP_MARK) ? ((fhc_page >> 8) & 0xFFU) : 0xFFU;
        rc = (mark_page != EEP_PAGE_NONE) ? eep_write_now((Uint32)mark_page << 8, fhc_buf, 4U) : EEP_ERR_PARAM;
        if (tstep == STEP_MARK)
        {
            if (rc != EEP_OK)
            {
                next_page();                    /* no marker: do not test (power loss would leave a pattern) */
                return;
            }
            tstep++;
            return;
        }
        /* clear step: page done. A failure counts even when stopping; a pass only after all rounds. */
        if (failed)
        {
            fhc_tested++;
            if (fhc_mode == FHC_MODE_RETEST)
            {
                fhc_still_bad++;
            }
            else if (eep_page_mark_bad(fhc_page))
            {
                fhc_new_bad++;
            }
        }
        else if (end_req == 0U)
        {
            fhc_tested++;
            if ((fhc_mode == FHC_MODE_RETEST) && eep_page_mark_good(fhc_page))
            {
                fhc_recovered++;                /* all rounds passed without a retry */
            }
        }
        else
        {
            /* stopped before the test was complete: not counted, bit unchanged */
        }
        next_page();
        return;
    }

    pat = ((tstep - 1U) / CHUNKS) % PATTERNS;   /* 0: 55/AA, 1: AA/55, 2: FF */
    even = (pat == 0U) ? 0x55U : ((pat == 1U) ? 0xAAU : 0xFFU);
    odd  = (pat == 0U) ? 0xAAU : ((pat == 1U) ? 0x55U : 0xFFU);
    for (i = 0U; i < CHUNK_BYTES; i++)
    {
        fhc_buf[i] = (i & 1U) ? odd : even;
    }
    addr = ((Uint32)fhc_page << 8) + ((Uint32)((tstep - 1U) % CHUNKS) * CHUNK_BYTES);
    mismatch = eep_stats.verify_mismatch;
    rc = eep_write_now(addr, fhc_buf, CHUNK_BYTES);
    if ((rc != EEP_OK) || (eep_stats.verify_mismatch != mismatch))
    {
        failed = 1U;                            /* failed or needed a retry: weak page */
        if (tstep < step_ff)
        {
            tstep = step_ff;                    /* skip the rest, leave the page blank */
            return;
        }
    }
    tstep++;
}

/**
 * @brief   Unlock the page and go to the next one.
 */
static void next_page(void)
{
    eep_page_lock(EEP_PAGE_NONE);
    fhc_page++;
    fhc_tries = 0U;
    sub = SUB_READ;
}

/**
 * @brief   End the check and report it.
 * @param   state  fhc_state_t.
 */
static void finish(Uint16 state)
{
    eep_page_lock(EEP_PAGE_NONE);
    fhc_state = ((state == FHC_ST_DONE) && save_fail) ? FHC_ST_SAVE_FAILED : state;
    sub = SUB_OFF;
    fhc_status_due = 1U;
}

/**
 * @brief   Pages that are never pattern-tested (marker, bad-page map).
 * @param   page  Chip page.
 * @return  1 = skip.
 */
static Uint16 skip_page(Uint16 page)
{
    return (((page >= MARK_FIRST_PAGE) && (page < (MARK_FIRST_PAGE + MARK_PAGES))) ||
            ((page >= EEP_MAP_FIRST_PAGE) && (page < (EEP_MAP_FIRST_PAGE + EEP_MAP_PAGES)))) ? 1U : 0U;
}

/**
 * @brief   Check if a page is blank.
 * @param   b  Page bytes.
 * @return  1 = all 0xFF.
 */
static Uint16 is_blank(const Uint8 *b)
{
    Uint16 i;

    for (i = 0U; i < PAGE_BYTES; i++)
    {
        if ((b[i] & 0xFFU) != 0xFFU)
        {
            return 0U;
        }
    }
    return 1U;
}

/**
 * @brief   Check the CRC of the records stored in one page (layout: README "EEPROM layout").
 * @param   page  Chip page.
 * @param   b     Page bytes.
 */
static void check_records(Uint16 page, const Uint8 *b)
{
    if ((page == 3U) || (page == 4U))
    {
        check_rec(b, 0x01C5U, 28U);             /* config A / B */
    }
    else if ((page >= 512U) && (page < 528U))
    {
        check_slots(b, 16U);                    /* SOC + energy logs */
    }
    else if ((page == 768U) || (page == 770U))
    {
        if (get16(b, 0U) == 0x01A7U)            /* logger summary: 496 bytes over 2 pages */
        {
            ls_crc = crc_part(0xFFFFU, b, PAGE_BYTES);
            ls_open = page + 1U;
        }
        else
        {
            fhc_records++;
            fhc_corrupt++;
        }
    }
    else if ((page == 769U) || (page == 771U))
    {
        if (ls_open == page)
        {
            fhc_records++;
            if (crc_part(ls_crc, b, 494U - PAGE_BYTES) != get16(b, 494U - PAGE_BYTES))
            {
                fhc_corrupt++;
            }
        }
        ls_open = 0U;
    }
    else if ((page >= 772U) && (page < 868U))
    {
        check_slots(b, 64U);                    /* trip ring */
    }
    else if ((page >= 868U) && (page < (FHC_RING_FIRST_PAGE + FHC_RING_PAGES)))
    {
        check_slots(b, 32U);                    /* event ring + check results */
    }
    else if ((page >= 937U) && (page < 945U))
    {
        check_slots(b, 64U);                    /* trip profile ring */
    }
    else if ((page == 950U) || (page == 956U))
    {
        fhc_records++;                          /* top-10 record: last page starts with id 0x01B1 (CRC: logger) */
        if (get16(b, 0U) != 0x01B1U)
        {
            fhc_corrupt++;
        }
    }
    else if ((page >= EEP_MAP_FIRST_PAGE) && (page < (EEP_MAP_FIRST_PAGE + EEP_MAP_PAGES)))
    {
        check_rec(b, 0x5CA1U, 132U);            /* bad-page map copy */
    }
}

/**
 * @brief   Check all used slots of a wear-level / ring page (seq 0..3, CRC in the last 2 bytes).
 * @param   b     Page bytes.
 * @param   size  Slot size.
 */
static void check_slots(const Uint8 *b, Uint16 size)
{
    Uint16 s;
    Uint32 seq;

    for (s = 0U; s < PAGE_BYTES; s += size)
    {
        seq = get32(b, s);
        if ((seq == 0UL) || (seq == 0xFFFFFFFFUL))
        {
            continue;                           /* empty slot */
        }
        fhc_records++;
        if (crc_part(0xFFFFU, &b[s], (Uint16)(size - 2U)) != get16(b, (Uint16)(s + size - 2U)))
        {
            fhc_corrupt++;
        }
    }
}

/**
 * @brief   Check one record at the start of a page (id in bytes 0..1, CRC of bytes 0..crc_pos-1).
 * @param   b        Page bytes.
 * @param   id       Expected id.
 * @param   crc_pos  CRC position.
 */
static void check_rec(const Uint8 *b, Uint16 id, Uint16 crc_pos)
{
    fhc_records++;
    if ((get16(b, 0U) != id) || (crc_part(0xFFFFU, b, crc_pos) != get16(b, crc_pos)))
    {
        fhc_corrupt++;
    }
}

/**
 * @brief   Read a stored result and build the page 17 frame.
 */
static void build_result_frame(void)
{
    Uint16 i;
    Uint32 odo;

    for (i = 0U; i < 8U; i++)
    {
        result_frame[i] = 0U;
    }
    result_frame[0] = FHC_PAGE_RESULT;
    if (ring_read(&ring, result_age, fhc_buf, RESULT_LEN) >= 22U)
    {
        odo = get32(fhc_buf, 4U);
        result_frame[2] = (Uint16)(odo & 0xFFUL);
        result_frame[3] = (Uint16)((odo >> 8) & 0xFFUL);
        result_frame[4] = (Uint16)((odo >> 16) & 0xFFUL);
        result_frame[6] = SAT8(get16(fhc_buf, 14U));
        if ((fhc_buf[23] & 0xFFU) == FHC_MODE_RETEST)
        {
            result_frame[1] = (result_age & 0x7FU) | 0x80U;     /* bit 7: re-test result */
            result_frame[5] = SAT8(get16(fhc_buf, 10U));        /* recovered */
            result_frame[7] = SAT8(get16(fhc_buf, 12U));        /* still bad */
        }
        else
        {
            result_frame[1] = result_age & 0x7FU;
            result_frame[5] = SAT8(get16(fhc_buf, 12U));        /* new bad */
            result_frame[7] = SAT8(get16(fhc_buf, 18U));        /* corrupt */
        }
    }
    else
    {
        result_frame[1] = 0xFFU;                /* no result at that age */
    }
    result_due = 1U;
}

/**
 * @brief   CRC-16/CCITT-FALSE, continued from a start value (0xFFFF = new CRC).
 * @param   crc  Start value.
 * @param   d    Data bytes.
 * @param   n    Number of bytes.
 * @return  CRC.
 */
static Uint16 crc_part(Uint16 crc, const Uint8 *d, Uint16 n)
{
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
 * @brief   Read a 16-bit value, low byte first.
 * @param   b    Bytes.
 * @param   pos  Byte position.
 * @return  Value.
 */
static Uint16 get16(const Uint8 *b, Uint16 pos)
{
    return (Uint16)((b[pos] & 0xFFU) | ((b[pos + 1U] & 0xFFU) << 8));
}

/**
 * @brief   Read a 32-bit value, low byte first.
 * @param   b    Bytes.
 * @param   pos  Byte position.
 * @return  Value.
 */
static Uint32 get32(const Uint8 *b, Uint16 pos)
{
    return (Uint32)get16(b, pos) | ((Uint32)get16(b, (Uint16)(pos + 2U)) << 16);
}

/**
 * @brief   Store a 16-bit value, low byte first.
 * @param   b    Bytes.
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
 * @param   b    Bytes.
 * @param   pos  Byte position.
 * @param   v    Value.
 */
static void put32(Uint8 *b, Uint16 pos, Uint32 v)
{
    put16(b, pos, (Uint16)(v & 0xFFFFUL));
    put16(b, (Uint16)(pos + 2U), (Uint16)(v >> 16));
}

/* end of file */
