/**
 * @file    bms_logger.c
 * @brief   Data logger: logger in RAM, lifetime summary store, trip / error event history.
 * @details Parts (same order in bms_logger.h and bms_logger.c):
 *            1. Logger in RAM (was bms_logger.c/.h)
 *            2. Lifetime summary + error table store (was eeprom_logstore.c/.h)
 *            3. Trip ring + error event ring (was eeprom_history.c/.h)
 *            4. Logger clear on CAN request (0xED param 0x14, status on 0x35 page 20)    // NEW (step 14)
 *          Descriptions: see bms_logger.h.
 * @author  Danushka Weerasinghe
 * @date    2026-11-18
 */

/* Hardware includes ---------------------------------------------------------*/
#include "DSP28x_Project.h"         /* Uint8, Uint16, Uint32, int16, CpuTimer0, DELAY_US */

/* Own includes --------------------------------------------------------------*/
#include "bms_logger.h"
#include "eeprom_core.h"            /* access layer, bad-page map, rings, wear-level logs */

/* Private defines -----------------------------------------------------------*/
/* -- Logger in RAM -- */
#define TICK_MS                     50U     /**< CpuTimer0 period, ms */

#define TEMP_VALID_MIN              (-40)   /**< Plausible temperature range, degC (outside = sensor fault, not logged) */
#define TEMP_VALID_MAX              120
#define CELL_VALID_MIN_MV           1000U   /**< Plausible cell voltage range, mV (outside = measurement fault, not logged) */
#define CELL_VALID_MAX_MV           5000U

#define INT16_LOWEST                (-32767 - 1)    /**< Start value of a "highest" extreme */
#define INT16_HIGHEST               32767           /**< Start value of a "lowest" extreme */

#define ERR_PACK_FIRST              0U      /**< Table index of code 1 (fixSetG bit 0) */
#define ERR_TRIP_FIRST              8U      /**< Table index of code 11 (trip cause 1) */
#define ERR_CHILLER_FIRST           15U     /**< Table index of code 21 (chiller fault 1) */
#define ERR_PUMP_FIRST              24U     /**< Table index of code 31 (pump fault 1) */

/* -- Lifetime summary + error table store -- */
#define LS_ADDR_A                   ((Uint32)768U << 8)     /**< Copy A: chip page 768 (block 0x57 page 0) */
#define LS_ADDR_B                   ((Uint32)770U << 8)     /**< Copy B: chip page 770 (block 0x57 page 2) */
#define LS_REC_ID                   0x01A7U /**< Record id 0xA7 + version 0x01 */
#define LS_REC_LEN                  496U    /**< Record length, bytes */
#define LS_CRC_POS                  494U    /**< CRC position = bytes covered by the CRC */
#define LS_SUM_POS                  4U      /**< Summary start */
#define LS_ERR_POS                  116U    /**< Error table start */
#define LS_EXT_BYTES                12U     /**< Bytes per extreme */
#define LS_ERR_BYTES                14U     /**< Bytes per error entry */

#define LS_CHUNK                    64U     /**< Bytes per queued write (EEP_WRITE_MAX) */
#define LS_CHUNKS                   8U      /**< Writes per copy (496 bytes, chunks do not cross a page) */
#define LS_QUEUE_KEEP               3U      /**< Queue places always left for SOC / energy / config / history saves */

#define LS_PERIOD_ACTIVE_TICKS      12000UL /**< 10 min (50 ms ticks): trip running or data changed */
#define LS_PERIOD_IDLE_TICKS        72000UL /**< 60 min: nothing changed (keeps the BMS operating time) */

/* -- Trip ring + error event ring -- */
#define TRIP_FIRST_PAGE             772U    /**< Block 0x57 page 4 */
#define TRIP_PAGES                  96U     /**< 96 pages x 4 slots = 384 trips */
#define TRIP_SLOT                   64U     /**< Bytes per trip slot */
#define TRIP_TAG                    0x10U   /**< Trip ring tag */
#define TRIP_LEN                    53U     /**< Trip payload bytes */

#define EVENT_FIRST_PAGE            868U    /**< Block 0x57 page 100 */
#define EVENT_PAGES                 64U     /**< 64 pages x 8 slots = 512 events */
#define EVENT_SLOT                  32U     /**< Bytes per event slot */
#define EVENT_TAG                   0x11U   /**< Event ring tag */
#define EVENT_LEN                   17U     /**< Event payload bytes */

#define PROF_FIRST_PAGE             937U    /**< Block 0x57 page 169 */
#define PROF_PAGES                  8U      /**< 8 pages x 4 slots = 32 trip profiles */
#define PROF_SLOT                   64U     /**< Bytes per trip profile slot */
#define PROF_TAG                    0x13U   /**< Trip profile ring tag */
#define PROF_LEN                    55U     /**< Trip profile payload bytes */
#define PROF_T_CAP                  0xFFFEU /**< Largest stored time, s (0xFFFF = never) */

/* -- Top-10 extremes -- */
#define TOP_ADDR_A                  ((Uint32)945U << 8)     /**< Copy A: chip page 945 (block 0x57 page 177) */
#define TOP_ADDR_B                  ((Uint32)951U << 8)     /**< Copy B: chip page 951 (block 0x57 page 183) */
#define TOP_REC_ID                  0x01B1U /**< Record id 0xB1 + version 0x01 */
#define TOP_ENTRY_BYTES             16U     /**< Bytes per entry (4 per 64-byte chunk) */
#define TOP_TAIL_BYTES              6U      /**< Last chunk: id, save counter, CRC */
#define TOP_CHUNKS                  21U     /**< 64-byte writes per copy (20 x 4 entries + the tail) */
#define TOP_CHILLER_MAX_S           0x7FFFU /**< Chiller state time saturation, s */

#define MINUTE_TICKS                1200UL  /**< 60 s in 50 ms ticks */

/* Private enums -------------------------------------------------------------*/
/* -- Lifetime summary + error table store -- */
/**
 * @brief   Save state.
 */
typedef enum
{
    SV_IDLE = 0,                    /**< No save in progress */
    SV_FEED,                        /**< Putting the chunks into the write queue */
    SV_WAIT                         /**< All chunks queued, waiting for their results */
} ls_save_t;

/* Private function prototypes -----------------------------------------------*/
static void   put16(Uint8 *b, Uint16 pos, Uint16 v);
static void   put32(Uint8 *b, Uint16 pos, Uint32 v);
static Uint16 get16(const Uint8 *b, Uint16 pos);
static Uint32 get32(const Uint8 *b, Uint16 pos);
/* -- Logger in RAM -- */
static void   clear_ext(log_ext_t *e, int16 start);
static void   set_ext(log_ext_t *e, int16 value, Uint16 id);
static int16  temp_degc(int16 raw);
static Uint16 err_active(const logger_input_t *in, Uint16 idx);
static void   update_errors(const logger_input_t *in, Uint16 secs);
static void   trip_start(const logger_input_t *in);
static void   trip_end(const logger_input_t *in);
static void   event_push(Uint16 idx);
static Uint16 trip_secs(void);
static void   prof_chiller(const logger_input_t *in, Uint16 secs);
static void   top_stamp(Uint16 k);
static void   top_insert(Uint16 k, int16 value, Uint16 id);
static void   top_clear(void);

/* -- Lifetime summary + error table store -- */
static void   build(void);
static void   apply(const Uint8 *b);
static Uint16 read_copy(Uint32 addr, Uint8 *b);
static Uint16 newer(Uint16 a, Uint16 b);
static void   save_start(void);
static void   save_feed(void);
static void   save_check(void);
static Uint16 crc_upd(Uint16 crc, const Uint8 *d, Uint16 n);
static void   top_chunk(Uint16 c, Uint8 *b);
static Uint16 top_read(Uint32 addr, Uint16 apply_it, Uint16 *seq);
static void   top_save_task(void);

/* -- Logger clear -- */
static void   clear_task(void);
static void   clear_start(Uint16 what);
static Uint16 clear_page(Uint16 idx);

/* -- Trip ring + error event ring -- */
static void   trip_pack(const log_trip_t *t, Uint8 *b);
static void   event_pack(const log_event_t *e, Uint8 *b);
static void   prof_pack(const log_trip_t *t, const log_prof_t *p, Uint8 *b);
static Uint16 s8(int16 v);
static Uint16 u16sat(Uint32 v);

/* Global variables ----------------------------------------------------------*/
/* No start values here (they would cost .cinit flash): logger_init(), logstore_load() and
 * history_init() set every variable before it is used. Only the ring configurations and the
 * request words written by the CAN interrupt have start values. */
/* -- Logger in RAM -- */
log_summary_t log_summary;                  /**< See bms_logger.h */
log_err_t     log_err[LOG_ERR_COUNT];       /**< See bms_logger.h */
log_trip_t    log_trip;                     /**< See bms_logger.h */
log_trip_t    log_last_trip;                /**< See bms_logger.h */
log_prof_t    log_prof;                     /**< See bms_logger.h */
log_prof_t    log_last_prof;                /**< See bms_logger.h */
log_top_t     log_top[LOG_TOP_LISTS][LOG_TOP_N]; /**< See bms_logger.h */
Uint16        log_trip_active;              /**< See bms_logger.h */
Uint16        log_trip_ready;               /**< See bms_logger.h */
Uint16        log_summary_changed;          /**< See bms_logger.h */
Uint16        log_event_lost;               /**< See bms_logger.h */

/* -- Lifetime summary + error table store -- */
ls_status_t ls_status;                      /**< See bms_logger.h */
Uint16 ls_seq;                              /**< See bms_logger.h */
Uint16 ls_saves;                            /**< See bms_logger.h */
Uint16 ls_fails;                            /**< See bms_logger.h */

/* -- Trip ring + error event ring -- */
Uint16 hist_trips_saved;                    /**< See bms_logger.h */
Uint16 hist_profs_saved;                    /**< See bms_logger.h */
Uint16 hist_events_saved;                   /**< See bms_logger.h */
Uint16 hist_events_dropped;                 /**< See bms_logger.h */
Uint16 hist_fails;                          /**< See bms_logger.h */

/* -- Logger clear -- */
Uint16 logclr_state;                        /**< See bms_logger.h */
Uint16 logclr_what;                         /**< See bms_logger.h */
Uint16 logclr_pages_done;                   /**< See bms_logger.h */
Uint16 logclr_pages_total;                  /**< See bms_logger.h */
Uint16 logclr_fails;                        /**< See bms_logger.h */

/* Private variables ---------------------------------------------------------*/
/* -- Logger in RAM -- */
static Uint16 started;                      /**< 1 = last_tick is set */
static Uint32 last_tick;                    /**< CpuTimer0 tick of the last update */
static Uint16 ms_acc;                       /**< Milliseconds not yet counted as a whole second */
static Uint32 cur_odo;                      /**< Last odometer received, km */
static Uint16 chiller_was_on;               /**< Chiller state at the last update */
static Uint16 prof_ch_was;                  /**< Chiller state at the last trip update (0 at the trip start) */
static Uint16 prof_off_counting;            /**< 1 = chiller OFF after an ON period in this trip */
static Uint32 prof_on_run;                  /**< Current chiller ON period, s */
static Uint32 prof_off_run;                 /**< Current chiller OFF period, s */
static Uint16 prof_cap_on;                  /**< 1 = take the temperature for temp_chiller_on */
static Uint16 prof_cap_off;                 /**< 1 = take the temperature for temp_chiller_off */
static Uint16 prof_off_seen;                /**< 1 = the chiller has switched OFF in this trip */
static Uint32 chiller_state_s;              /**< Seconds since the chiller last changed state */
/** Stamp of each trip extreme (odo, minute, chiller) when it was reached; order = log_top lists */
static Uint32 top_st_odo[LOG_TOP_LISTS];
static Uint32 top_st_min[LOG_TOP_LISTS];
static Uint16 top_st_ch[LOG_TOP_LISTS];
static Uint16 top_changed;                  /**< 1 = a list changed, save it */
static Uint16 err_was[LOG_ERR_COUNT];       /**< Error state at the last update */
static Uint32 err_start_odo[LOG_ERR_COUNT]; /**< Odometer when the running error started */
static Uint32 err_start_min[LOG_ERR_COUNT]; /**< BMS minutes when the running error started */
static Uint32 err_run_s[LOG_ERR_COUNT];     /**< Seconds the running error has been active */
static log_event_t ev_queue[LOG_EVENT_QUEUE]; /**< Finished error events */
static Uint16 ev_head;                      /**< Oldest event */
static Uint16 ev_count;                     /**< Events in the queue */

/* -- Lifetime summary + error table store -- */
static Uint8  rec[LS_REC_LEN];              /**< Record being saved / read */
static Uint8  rec_b[LS_REC_LEN];            /**< Second copy read at start-up */
static volatile eep_result_t chunk_res[LS_CHUNKS];  /**< Result of each queued chunk */
static ls_save_t sv_state;                  /**< Save state */
static Uint16 sv_chunk;                     /**< Next chunk to queue */
static Uint32 sv_addr;                      /**< Copy being written */
static Uint16 next_is_b;                    /**< 1 = the next save writes copy B */
static Uint16 requested;                    /**< 1 = save at the next call */
static Uint16 trip_was_active;              /**< log_trip_active at the last call */
static Uint32 last_save_tick;               /**< CpuTimer0 tick of the last save start */

/* -- Top-10 extremes store -- */
Uint16 top_status;                          /**< See bms_logger.h */
Uint16 top_saves;                           /**< See bms_logger.h */
Uint16 top_fails;                           /**< See bms_logger.h */
static Uint8  top_buf[EEP_WRITE_MAX];       /**< One chunk being built / read */
static volatile eep_result_t top_res[TOP_CHUNKS];   /**< Result of each queued chunk */
static ls_save_t top_state;                 /**< Save state */
static Uint16 top_chunk_i;                  /**< Next chunk to queue */
static Uint16 top_crc;                      /**< CRC of the chunks built so far */
static Uint16 top_seq;                      /**< Save counter of the newest copy */
static Uint16 top_next_b;                   /**< 1 = the next save writes copy B */
static Uint16 top_clr_saves;                /**< Clear: copies still to be saved cleared */

/* -- Trip ring + error event ring -- */
static eep_ring_t trip_ring  = RING_INIT(TRIP_FIRST_PAGE, TRIP_PAGES, TRIP_SLOT, TRIP_TAG);       /**< Trip ring */
static eep_ring_t event_ring = RING_INIT(EVENT_FIRST_PAGE, EVENT_PAGES, EVENT_SLOT, EVENT_TAG);   /**< Event ring */
static eep_ring_t prof_ring  = RING_INIT(PROF_FIRST_PAGE, PROF_PAGES, PROF_SLOT, PROF_TAG);       /**< Trip profile ring */
static Uint8  prof_buf[PROF_LEN];           /**< Trip profile being saved (kept for a retry) */
static Uint16 prof_state;                   /**< 0 idle, 1 to queue, 2 queued */
static Uint8  trip_buf[TRIP_LEN];           /**< Trip being saved (kept for a retry) */
static Uint8  event_buf[EVENT_LEN];         /**< Event being saved (kept for a retry) */
static Uint16 trip_state;                   /**< 0 idle, 1 to queue, 2 queued */
static Uint16 event_state;                  /**< 0 idle, 1 to queue, 2 queued */
static Uint32 minute_start;                 /**< CpuTimer0 tick when the event minute started */
static Uint16 minute_events;                /**< Events saved in this minute */

/* -- Logger clear -- */
#define CLR_CHUNKS                  4U      /**< 64-byte writes per page */
#define CLR_STATUS_TICKS            20UL    /**< Status frame every 1 s while running (50 ms ticks) */
static const Uint8 clr_blank[EEP_WRITE_MAX] = {                 /**< 0xFF: blank EEPROM bytes */
    0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU,
    0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU,
    0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU,
    0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU };
static volatile Uint16 clr_req = 0U;        /**< 1 = request from the CAN interrupt waiting */
static volatile Uint16 clr_req_k1 = 0U;     /**< Request: key byte 1 */
static volatile Uint16 clr_req_k2 = 0U;     /**< Request: key byte 2 */
static volatile Uint16 clr_req_what = 0U;   /**< Request: LOGCLR_xxx bits */
static Uint16 clr_ev_pages;                 /**< Event ring pages in the erase list (first part of the list) */
static Uint16 clr_tr_pages;                 /**< Trip ring pages in the erase list (after the event pages) */
static Uint16 clr_queued;                   /**< Chunks of the current page queued */
static volatile eep_result_t clr_res[CLR_CHUNKS];   /**< Result of each chunk of the current page */
static Uint16 clr_saves;                    /**< Record saves still needed (2 = both copies) */
static Uint16 clr_skip_save;                /**< 1 = the save running at the request was built before it */
static Uint16 clr_erasing;                  /**< 1 = ring erase started: history_task() saves nothing */
static Uint16 clr_status_due;               /**< 1 = send a page 20 status frame */
static Uint32 clr_status_tick;              /**< Tick of the last status frame */

/* Public functions ----------------------------------------------------------*/
/* -- Logger in RAM -- */
/**
 * @brief   Reset all logger data in RAM.
 * @see     bms_logger.h
 */
void logger_init(void)
{
    Uint16 i;

    clear_ext(&log_summary.temp_max, INT16_LOWEST);
    clear_ext(&log_summary.temp_min, INT16_HIGHEST);
    clear_ext(&log_summary.delta_t, 0);
    clear_ext(&log_summary.cell_max, 0);
    clear_ext(&log_summary.cell_min, INT16_HIGHEST);
    clear_ext(&log_summary.delta_v, 0);
    clear_ext(&log_summary.dischg_max, 0);
    clear_ext(&log_summary.chg_max, 0);
    log_summary.chiller_on_s = 0UL;
    log_summary.chiller_cycles = 0U;
    log_summary.bms_on_s = 0UL;
    log_summary.trip_count = 0U;
    log_summary.last_odo = 0UL;

    for (i = 0U; i < LOG_ERR_COUNT; i++)
    {
        log_err[i].count = 0U;
        log_err[i].active_s = 0UL;
        log_err[i].last_odo = 0UL;
        log_err[i].last_min = 0UL;
        err_was[i] = 0U;
        err_run_s[i] = 0UL;
    }

    top_clear();
    top_changed = 0U;
    chiller_state_s = 0UL;

    log_trip_active = 0U;
    log_trip_ready = 0U;
    log_summary_changed = 0U;
    log_event_lost = 0U;
    ev_head = 0U;
    ev_count = 0U;
    started = 0U;
    ms_acc = 0U;
    cur_odo = 0UL;
    chiller_was_on = 0U;
}

/**
 * @brief   Update the logger once per CpuTimer0 tick.
 * @see     bms_logger.h
 */
void logger_task(const logger_input_t *in)
{
    Uint32 now = CpuTimer0.InterruptCount;
    Uint32 dt;
    Uint16 secs = 0U;
    int16  tmax;
    int16  tmin;
    Uint16 t_ok;
    Uint16 v_ok;

    if (!started)
    {
        started = 1U;
        last_tick = now;
        return;
    }
    dt = now - last_tick;
    if (dt == 0UL)
    {
        return;                                 /* same tick: nothing to do */
    }
    last_tick = now;
    if (dt > 20UL)
    {
        dt = 20UL;                              /* long stop (e.g. start-up scan): count at most 1 s */
    }
    ms_acc += (Uint16)(dt * TICK_MS);
    while (ms_acc >= 1000U)
    {
        ms_acc -= 1000U;
        secs++;
    }

    /* time and odometer */
    log_summary.bms_on_s += secs;
    if ((in->odo != 0UL) && (in->odo != cur_odo))
    {
        cur_odo = in->odo;
        log_summary.last_odo = cur_odo;
    }

    /* chiller */
    if (in->chiller_on)
    {
        log_summary.chiller_on_s += secs;
        if (log_trip_active)
        {
            log_trip.chiller_on_s += secs;
        }
        if (!chiller_was_on)
        {
            log_summary.chiller_cycles++;
            log_summary_changed = 1U;
        }
    }
    if ((in->chiller_on ? 1U : 0U) != chiller_was_on)
    {
        chiller_state_s = 0UL;                  /* state changed: time in the new state starts */
    }
    else
    {
        chiller_state_s += secs;
    }
    chiller_was_on = in->chiller_on ? 1U : 0U;

    /* errors (also without valid measurements) */
    update_errors(in, secs);

    /* trip start / end */
    if (in->contactor_closed && !log_trip_active && in->valid)
    {
        trip_start(in);
    }
    else if (!in->contactor_closed && log_trip_active)
    {
        trip_end(in);
    }
    if (log_trip_active)
    {
        log_trip.duration_s += secs;
        log_trip.soc_end = in->soc_x100;
        if (in->odo != 0UL)
        {
            log_trip.odo_end = in->odo;
        }
        if (in->charging)
        {
            log_trip.type = LOG_TRIP_CHARGE;
        }
        prof_chiller(in, secs);
    }

    if (!in->valid)
    {
        return;                                 /* no measurements yet */
    }

    /* temperatures */
    tmax = temp_degc(in->temp_max);
    tmin = temp_degc(in->temp_min);
    t_ok = ((tmax >= TEMP_VALID_MIN) && (tmax <= TEMP_VALID_MAX) &&
            (tmin >= TEMP_VALID_MIN) && (tmin <= TEMP_VALID_MAX) && (tmin <= tmax)) ? 1U : 0U;
    if (t_ok)
    {
        if (tmax > log_summary.temp_max.value)
        {
            set_ext(&log_summary.temp_max, tmax, in->temp_max_id);
        }
        if (tmin < log_summary.temp_min.value)
        {
            set_ext(&log_summary.temp_min, tmin, in->temp_min_id);
        }
        if ((int16)(tmax - tmin) > log_summary.delta_t.value)
        {
            set_ext(&log_summary.delta_t, (int16)(tmax - tmin),
                    (Uint16)(((in->temp_max_id & 0xFFU) << 8) | (in->temp_min_id & 0xFFU)));
        }
        if (log_trip_active)
        {
            if (log_prof.temp_start == (int16)INT16_LOWEST)
            {
                log_prof.temp_start = tmax;
            }
            if (prof_cap_on)
            {
                log_prof.temp_chiller_on = tmax;
                prof_cap_on = 0U;
            }
            if (prof_cap_off)
            {
                log_prof.temp_chiller_off = tmax;
                prof_cap_off = 0U;
            }
            if (tmax > log_trip.temp_max)
            {
                log_trip.temp_max = tmax;
                log_trip.temp_max_id = in->temp_max_id;
                log_prof.t_temp_max = trip_secs();
                top_stamp(0U);
            }
            if (tmin < log_trip.temp_min)
            {
                log_trip.temp_min = tmin;
                log_trip.temp_min_id = in->temp_min_id;
                top_stamp(1U);
            }
            if ((int16)(tmax - tmin) > log_trip.delta_t)
            {
                log_trip.delta_t = (int16)(tmax - tmin);
                log_prof.t_delta_t = trip_secs();
                log_prof.dt_hi_id = in->temp_max_id;
                log_prof.dt_lo_id = in->temp_min_id;
                top_stamp(2U);
            }
        }
    }

    /* cell voltages */
    v_ok = ((in->cell_max_mv >= CELL_VALID_MIN_MV) && (in->cell_max_mv <= CELL_VALID_MAX_MV) &&
            (in->cell_min_mv >= CELL_VALID_MIN_MV) && (in->cell_min_mv <= CELL_VALID_MAX_MV) &&
            (in->cell_min_mv <= in->cell_max_mv)) ? 1U : 0U;
    if (v_ok)
    {
        if ((int16)in->cell_max_mv > log_summary.cell_max.value)
        {
            set_ext(&log_summary.cell_max, (int16)in->cell_max_mv, in->cell_max_id);
        }
        if ((int16)in->cell_min_mv < log_summary.cell_min.value)
        {
            set_ext(&log_summary.cell_min, (int16)in->cell_min_mv, in->cell_min_id);
        }
        if ((int16)(in->cell_max_mv - in->cell_min_mv) > log_summary.delta_v.value)
        {
            set_ext(&log_summary.delta_v, (int16)(in->cell_max_mv - in->cell_min_mv),
                    (Uint16)(((in->cell_max_id & 0xFFU) << 8) | (in->cell_min_id & 0xFFU)));
        }
        if (log_trip_active)
        {
            if (log_prof.cell_max_start == 0U)
            {
                log_prof.cell_max_start = in->cell_max_mv;
                log_prof.cell_min_start = in->cell_min_mv;
            }
            if (in->cell_max_mv > log_trip.cell_max_mv)
            {
                log_trip.cell_max_mv = in->cell_max_mv;
                log_trip.cell_max_id = in->cell_max_id;
                log_prof.t_cell_max = trip_secs();
                top_stamp(3U);
            }
            if (in->cell_min_mv < log_trip.cell_min_mv)
            {
                log_trip.cell_min_mv = in->cell_min_mv;
                log_trip.cell_min_id = in->cell_min_id;
                log_prof.t_cell_min = trip_secs();
                top_stamp(4U);
            }
            if ((Uint16)(in->cell_max_mv - in->cell_min_mv) > log_trip.delta_mv)
            {
                log_trip.delta_mv = (Uint16)(in->cell_max_mv - in->cell_min_mv);
                log_prof.t_delta_v = trip_secs();
                log_prof.dv_hi_id = in->cell_max_id;
                log_prof.dv_lo_id = in->cell_min_id;
                log_prof.dv_current = in->current_ca;
                top_stamp(5U);
            }
        }
    }

    /* current */
    if (in->current_ca > 0)
    {
        if (in->current_ca > log_summary.dischg_max.value)
        {
            set_ext(&log_summary.dischg_max, in->current_ca, 0U);
        }
        if (log_trip_active && (in->current_ca > log_trip.dischg_max))
        {
            log_trip.dischg_max = in->current_ca;
            log_prof.t_dischg_max = trip_secs();
            top_stamp(6U);
        }
    }
    else if (in->current_ca < 0)
    {
        int16 chg = (in->current_ca == (int16)INT16_LOWEST) ? (int16)INT16_HIGHEST : (int16)(-in->current_ca);

        if (chg > log_summary.chg_max.value)
        {
            set_ext(&log_summary.chg_max, chg, 0U);
        }
        if (log_trip_active && (chg > log_trip.chg_max))
        {
            log_trip.chg_max = chg;
            log_prof.t_chg_max = trip_secs();
            top_stamp(7U);
        }
    }
}

/**
 * @brief   Error code of a table index.
 * @see     bms_logger.h
 */
Uint16 logger_err_code(Uint16 idx)
{
    if (idx < ERR_TRIP_FIRST)
    {
        return (Uint16)(idx - ERR_PACK_FIRST + 1U);         /* 1..8 */
    }
    if (idx < ERR_CHILLER_FIRST)
    {
        return (Uint16)(idx - ERR_TRIP_FIRST + 11U);        /* 11..17 */
    }
    if (idx < ERR_PUMP_FIRST)
    {
        return (Uint16)(idx - ERR_CHILLER_FIRST + 21U);     /* 21..29 */
    }
    if (idx < LOG_ERR_COUNT)
    {
        return (Uint16)(idx - ERR_PUMP_FIRST + 31U);        /* 31..33 */
    }
    return 0U;
}

/**
 * @brief   Take the oldest finished error event.
 * @see     bms_logger.h
 */
Uint16 logger_event_get(log_event_t *ev)
{
    if (ev_count == 0U)
    {
        return 0U;
    }
    *ev = ev_queue[ev_head];
    ev_head = (Uint16)((ev_head + 1U) % LOG_EVENT_QUEUE);
    ev_count--;
    return 1U;
}

/* -- Lifetime summary + error table store -- */
/**
 * @brief   Load the stored summary and error table into the logger.
 * @see     bms_logger.h
 */
void logstore_load(void)
{
    Uint16 a_ok = read_copy(LS_ADDR_A, rec);
    Uint16 b_ok = read_copy(LS_ADDR_B, rec_b);
    Uint16 seq_a = get16(rec, 2U);
    Uint16 seq_b = get16(rec_b, 2U);

    last_save_tick = CpuTimer0.InterruptCount;
    trip_was_active = log_trip_active;
    ls_saves = 0U;
    ls_fails = 0U;
    sv_state = SV_IDLE;
    requested = 0U;
    top_saves = 0U;
    top_fails = 0U;
    top_state = SV_IDLE;
    top_clr_saves = 0U;

    if (a_ok && b_ok)
    {
        if (newer(seq_b, seq_a))
        {
            apply(rec_b);
            ls_seq = seq_b;
            next_is_b = 0U;                     /* A is older: write A next */
        }
        else
        {
            apply(rec);
            ls_seq = seq_a;
            next_is_b = 1U;
        }
        ls_status = LS_LOADED;
    }
    else if (a_ok)
    {
        apply(rec);
        ls_seq = seq_a;
        next_is_b = 1U;                         /* B is blank / torn: write it next */
        ls_status = LS_LOADED_ONE;
    }
    else if (b_ok)
    {
        apply(rec_b);
        ls_seq = seq_b;
        next_is_b = 0U;
        ls_status = LS_LOADED_ONE;
    }
    else
    {
        ls_seq = 0U;
        next_is_b = 0U;
        ls_status = LS_EMPTY;                   /* logger keeps its start values from logger_init() */
    }

    /* top-10 extremes: check both copies, then load the newer valid one */
    {
        Uint16 sa = 0U;
        Uint16 sb = 0U;
        Uint16 ta = top_read(TOP_ADDR_A, 0U, &sa);
        Uint16 tb = top_read(TOP_ADDR_B, 0U, &sb);

        if (ta && tb)
        {
            top_status = 0U;
        }
        else
        {
            top_status = (ta || tb) ? 1U : 2U;
        }
        if (tb && (!ta || newer(sb, sa)))
        {
            (void)top_read(TOP_ADDR_B, 1U, &top_seq);
            top_next_b = 0U;
        }
        else if (ta)
        {
            (void)top_read(TOP_ADDR_A, 1U, &top_seq);
            top_next_b = 1U;
        }
        else
        {
            top_seq = 0U;
            top_next_b = 0U;                    /* lists stay empty (logger_init) */
        }
        top_changed = 0U;
    }
}

/**
 * @brief   Save when it is time and feed the save into the write queue.
 * @see     bms_logger.h
 */
void logstore_task(void)
{
    Uint32 now = CpuTimer0.InterruptCount;
    Uint32 since = now - last_save_tick;
    Uint16 due = 0U;

    if (sv_state == SV_FEED)
    {
        save_feed();
    }
    if (sv_state == SV_WAIT)
    {
        save_check();
    }
    top_save_task();

    if (trip_was_active && !log_trip_active)
    {
        due = 1U;                               /* trip ended */
    }
    trip_was_active = log_trip_active;

    if (requested)
    {
        due = 1U;
    }
    else if ((log_trip_active || log_summary_changed) && (since >= LS_PERIOD_ACTIVE_TICKS))
    {
        due = 1U;
    }
    else if (since >= LS_PERIOD_IDLE_TICKS)
    {
        due = 1U;
    }

    if (due)
    {
        if (sv_state == SV_IDLE)
        {
            requested = 0U;
            save_start();
            save_feed();
        }
        else
        {
            requested = 1U;                     /* a save is running: save again after it */
        }
    }
}

/**
 * @brief   Ask for a save at the next logstore_task() call.
 * @see     bms_logger.h
 */
void logstore_request(void)
{
    requested = 1U;
}

/* -- Trip ring + error event ring -- */
/**
 * @brief   Find the newest trip and event records.
 * @see     bms_logger.h
 */
void history_init(void)
{
    ring_init(&trip_ring);
    ring_init(&event_ring);
    ring_init(&prof_ring);
    trip_state = 0U;
    prof_state = 0U;
    event_state = 0U;
    minute_start = CpuTimer0.InterruptCount;
    minute_events = 0U;
    hist_trips_saved = 0U;
    hist_profs_saved = 0U;
    hist_events_saved = 0U;
    hist_events_dropped = 0U;
    hist_fails = 0U;
    logclr_state = LOGCLR_ST_IDLE;
    logclr_what = 0U;
    logclr_pages_done = 0U;
    logclr_pages_total = 0U;
    logclr_fails = 0U;
    clr_saves = 0U;
    clr_skip_save = 0U;
    clr_erasing = 0U;
    clr_status_due = 0U;
}

/**
 * @brief   Save a finished trip and finished error events.
 * @see     bms_logger.h
 */
void history_task(void)
{
    log_event_t ev;
    ring_result_t r;

    clear_task();                               /* logger clear (0xED 0x14), if requested */
    if (clr_erasing)
    {
        return;                                 /* rings being erased: new trips / events wait */
    }

    /* trip */
    if ((trip_state == 0U) && log_trip_ready)
    {
        trip_pack(&log_last_trip, trip_buf);
        prof_pack(&log_last_trip, &log_last_prof, prof_buf);
        log_trip_ready = 0U;                    /* copied: the logger may finish the next trip */
        trip_state = 1U;
        prof_state = 1U;
    }
    if (trip_state == 1U)
    {
        if (ring_save(&trip_ring, trip_buf, TRIP_LEN) == RING_OK)
        {
            trip_state = 2U;
        }
    }
    else if (trip_state == 2U)
    {
        r = ring_poll(&trip_ring);
        if (r == RING_OK)
        {
            hist_trips_saved++;
            trip_state = 0U;
        }
        else if (r == RING_ERR)
        {
            hist_fails++;
            trip_state = 1U;                    /* save the same trip again (next slot) */
        }
    }

    /* trip profile (same trip, own ring) */
    if (prof_state == 1U)
    {
        if (ring_save(&prof_ring, prof_buf, PROF_LEN) == RING_OK)
        {
            prof_state = 2U;
        }
    }
    else if (prof_state == 2U)
    {
        r = ring_poll(&prof_ring);
        if (r == RING_OK)
        {
            hist_profs_saved++;
            prof_state = 0U;
        }
        else if (r == RING_ERR)
        {
            hist_fails++;
            prof_state = 1U;                    /* save the same profile again (next slot) */
        }
    }

    /* error events, limited per minute */
    if ((CpuTimer0.InterruptCount - minute_start) >= MINUTE_TICKS)
    {
        minute_start = CpuTimer0.InterruptCount;
        minute_events = 0U;
    }
    if ((event_state == 0U) && logger_event_get(&ev))
    {
        if (minute_events < HIST_EVENTS_PER_MIN)
        {
            event_pack(&ev, event_buf);
            minute_events++;
            event_state = 1U;
        }
        else
        {
            hist_events_dropped++;
        }
    }
    if (event_state == 1U)
    {
        if (ring_save(&event_ring, event_buf, EVENT_LEN) == RING_OK)
        {
            event_state = 2U;
        }
    }
    else if (event_state == 2U)
    {
        r = ring_poll(&event_ring);
        if (r == RING_OK)
        {
            hist_events_saved++;
            event_state = 0U;
        }
        else if (r == RING_ERR)
        {
            hist_fails++;
            event_state = 1U;
        }
    }
}

/* Private functions ---------------------------------------------------------*/
/* -- Logger in RAM -- */
/**
 * @brief   Reset one extreme.
 * @param   e      Extreme.
 * @param   start  Start value (lowest possible for a maximum, highest for a minimum).
 */
static void clear_ext(log_ext_t *e, int16 start)
{
    e->value = start;
    e->id = 0U;
    e->odo = 0UL;
    e->bms_min = 0UL;
}

/**
 * @brief   Store a new extreme with the current stamp.
 * @param   e      Extreme.
 * @param   value  New value.
 * @param   id     Probe / cell id.
 */
static void set_ext(log_ext_t *e, int16 value, Uint16 id)
{
    e->value = value;
    e->id = id;
    e->odo = cur_odo;
    e->bms_min = log_summary.bms_on_s / 60UL;
    log_summary_changed = 1U;
}

/**
 * @brief   Temperature to degC: the source is an 8-bit field, 128..255 means -128..-1.
 * @param   raw  Value from the input.
 * @return  degC.
 */
static int16 temp_degc(int16 raw)
{
    return ((raw > 127) && (raw <= 255)) ? (int16)(raw - 256) : raw;
}

/**
 * @brief   Is one error code active now?
 * @param   in   Inputs.
 * @param   idx  Table index.
 * @return  1 = active.
 */
static Uint16 err_active(const logger_input_t *in, Uint16 idx)
{
    if (idx < ERR_TRIP_FIRST)
    {
        return (Uint16)((in->pack_err_bits >> (idx - ERR_PACK_FIRST)) & 1U);
    }
    if (idx < ERR_CHILLER_FIRST)
    {
        return (in->trip_cause == (Uint16)(idx - ERR_TRIP_FIRST + 1U)) ? 1U : 0U;
    }
    if (idx < ERR_PUMP_FIRST)
    {
        return (in->chiller_fault == (Uint16)(idx - ERR_CHILLER_FIRST + 1U)) ? 1U : 0U;
    }
    return (in->pump_fault == (Uint16)(idx - ERR_PUMP_FIRST + 1U)) ? 1U : 0U;
}

/**
 * @brief   Count starts, active time and finished events of all error codes.
 * @param   in    Inputs.
 * @param   secs  Whole seconds since the last update.
 */
static void update_errors(const logger_input_t *in, Uint16 secs)
{
    Uint16 i;
    Uint16 act;

    for (i = 0U; i < LOG_ERR_COUNT; i++)
    {
        act = err_active(in, i);
        if (act && !err_was[i])                 /* started */
        {
            if (log_err[i].count < 0xFFFFU)
            {
                log_err[i].count++;
            }
            log_err[i].last_odo = cur_odo;
            log_err[i].last_min = log_summary.bms_on_s / 60UL;
            err_start_odo[i] = cur_odo;
            err_start_min[i] = log_err[i].last_min;
            err_run_s[i] = 0UL;
            log_summary_changed = 1U;
            if (log_trip_active)
            {
                log_trip.err_mask |= (1UL << i);
            }
        }
        if (act)
        {
            log_err[i].active_s += secs;
            err_run_s[i] += secs;
        }
        else if (err_was[i])                    /* ended */
        {
            event_push(i);
        }
        err_was[i] = act;
    }
}

/**
 * @brief   Contactors closed: start a new trip.
 * @param   in  Inputs.
 */
static void trip_start(const logger_input_t *in)
{
    Uint16 i;

    log_trip.type = in->charging ? LOG_TRIP_CHARGE : LOG_TRIP_DRIVE;
    log_trip.odo_start = cur_odo;
    log_trip.odo_end = cur_odo;
    log_trip.min_start = log_summary.bms_on_s / 60UL;
    log_trip.duration_s = 0UL;
    log_trip.soc_start = in->soc_x100;
    log_trip.soc_end = in->soc_x100;
    log_trip.temp_max = INT16_LOWEST;
    log_trip.temp_max_id = 0U;
    log_trip.temp_min = INT16_HIGHEST;
    log_trip.temp_min_id = 0U;
    log_trip.delta_t = 0;
    log_trip.cell_max_mv = 0U;
    log_trip.cell_max_id = 0U;
    log_trip.cell_min_mv = 0xFFFFU;
    log_trip.cell_min_id = 0U;
    log_trip.delta_mv = 0U;
    log_trip.dischg_max = 0;
    log_trip.chg_max = 0;
    log_trip.chiller_on_s = 0UL;
    log_trip.err_mask = 0UL;

    {
        Uint16 *w = (Uint16 *)&log_prof;            /* all fields 0, then the "unknown" start values */

        for (i = 0U; i < (Uint16)sizeof(log_prof); i++)
        {
            w[i] = 0U;
        }
    }
    log_prof.temp_start = INT16_LOWEST;
    log_prof.t_chiller_on = LOG_TIME_MAX;
    log_prof.temp_chiller_on = INT16_LOWEST;
    log_prof.temp_chiller_off = INT16_LOWEST;
    prof_ch_was = 0U;                           /* chiller ON at the start = first cycle at time 0 */
    prof_off_counting = 0U;
    prof_on_run = 0UL;
    prof_off_run = 0UL;
    prof_cap_on = 0U;
    prof_cap_off = 0U;
    prof_off_seen = 0U;
    for (i = 0U; i < LOG_ERR_COUNT; i++)
    {
        if (err_was[i])
        {
            log_trip.err_mask |= (1UL << i);    /* errors already active at the start */
        }
    }
    log_trip_active = 1U;
}

/**
 * @brief   Contactors opened: finish the trip and hand it to step 9.
 * @param   in  Inputs.
 */
static void trip_end(const logger_input_t *in)
{
    log_trip.soc_end = in->soc_x100;
    if (cur_odo != 0UL)
    {
        log_trip.odo_end = cur_odo;
    }
    log_last_trip = log_trip;
    log_last_prof = log_prof;
    log_trip_active = 0U;
    log_trip_ready = 1U;
    if (log_summary.trip_count < 0xFFFEU)
    {
        log_summary.trip_count++;
    }
    /* the trip's extremes into the top-10 lists (only values that were measured in the trip) */
    if (log_trip.temp_max != (int16)INT16_LOWEST)
    {
        top_insert(0U, log_trip.temp_max, log_trip.temp_max_id);
        top_insert(1U, log_trip.temp_min, log_trip.temp_min_id);
        if (log_trip.delta_t > 0)               /* stamp is set only when a delta above 0 was seen */
        {
            top_insert(2U, log_trip.delta_t, (Uint16)(((log_prof.dt_hi_id & 0xFFU) << 8) | (log_prof.dt_lo_id & 0xFFU)));
        }
    }
    if (log_trip.cell_max_mv != 0U)
    {
        top_insert(3U, (int16)log_trip.cell_max_mv, log_trip.cell_max_id);
        top_insert(4U, (int16)log_trip.cell_min_mv, log_trip.cell_min_id);
        if (log_trip.delta_mv > 0U)
        {
            top_insert(5U, (int16)log_trip.delta_mv, (Uint16)(((log_prof.dv_hi_id & 0xFFU) << 8) | (log_prof.dv_lo_id & 0xFFU)));
        }
    }
    if (log_trip.dischg_max > 0)
    {
        top_insert(6U, log_trip.dischg_max, 0U);
    }
    if (log_trip.chg_max > 0)
    {
        top_insert(7U, log_trip.chg_max, 0U);
    }
    log_summary_changed = 1U;
}

/**
 * @brief   An error ended: put the occurrence in the event queue.
 * @param   idx  Table index.
 */
static void event_push(Uint16 idx)
{
    log_event_t *ev;

    if (ev_count >= LOG_EVENT_QUEUE)
    {
        log_event_lost++;                       /* step 9 did not take them in time */
        return;
    }
    ev = &ev_queue[(ev_head + ev_count) % LOG_EVENT_QUEUE];
    ev->code = logger_err_code(idx);
    ev->odo = err_start_odo[idx];
    ev->bms_min = err_start_min[idx];
    ev->duration_s = err_run_s[idx];
    ev_count++;
}

/**
 * @brief   Seconds since the trip start, for the trip profile.
 * @return  0..PROF_T_CAP.
 */
static Uint16 trip_secs(void)
{
    return (log_trip.duration_s >= PROF_T_CAP) ? PROF_T_CAP : (Uint16)log_trip.duration_s;
}

/**
 * @brief   Chiller timing of the running trip: cycles, first ON, longest ON / OFF periods.
 * @param   in    Inputs.
 * @param   secs  Seconds since the last update.
 */
static void prof_chiller(const logger_input_t *in, Uint16 secs)
{
    if (in->chiller_on)
    {
        if (!prof_ch_was)                       /* OFF -> ON (or ON at the trip start) */
        {
            if (log_prof.chiller_cycles < 0xFFFFU)
            {
                log_prof.chiller_cycles++;
            }
            if (log_prof.t_chiller_on == LOG_TIME_MAX)
            {
                log_prof.t_chiller_on = trip_secs();
                prof_cap_on = 1U;               /* temperature taken in the temperature part */
            }
            if (prof_off_counting && (u16sat(prof_off_run) > log_prof.chiller_off_max_s))
            {
                log_prof.chiller_off_max_s = u16sat(prof_off_run);
            }
            prof_off_counting = 0U;
            prof_on_run = 0UL;
        }
        else
        {
            prof_on_run += secs;
        }
        if (u16sat(prof_on_run) > log_prof.chiller_on_max_s)
        {
            log_prof.chiller_on_max_s = u16sat(prof_on_run);
        }
    }
    else
    {
        if (prof_ch_was)                        /* ON -> OFF */
        {
            if (!prof_off_seen)
            {
                prof_off_seen = 1U;
                prof_cap_off = 1U;
            }
            prof_off_counting = 1U;
            prof_off_run = 0UL;
        }
        else if (prof_off_counting)
        {
            prof_off_run += secs;
        }
    }
    prof_ch_was = in->chiller_on ? 1U : 0U;
}

/**
 * @brief   A trip extreme was just reached: remember odometer, minute and chiller state for it.
 * @param   k  List index (0 temp max .. 7 charge max).
 */
static void top_stamp(Uint16 k)
{
    top_st_odo[k] = cur_odo;
    top_st_min[k] = log_summary.bms_on_s / 60UL;
    top_st_ch[k] = (Uint16)(((chiller_state_s > TOP_CHILLER_MAX_S) ? TOP_CHILLER_MAX_S : (Uint16)chiller_state_s) |
                            (chiller_was_on ? LOG_CHILLER_ON_BIT : 0U));
}

/**
 * @brief   Put a finished trip's extreme into its top-10 list if it is among the 10 worst.
 * @param   k      List index; 1 (temp min) and 4 (cell min) keep the lowest values, the others the highest.
 * @param   value  The trip's extreme.
 * @param   id     Probe / cell.
 */
static void top_insert(Uint16 k, int16 value, Uint16 id)
{
    log_top_t *l = log_top[k];
    Uint16 low = ((k == 1U) || (k == 4U)) ? 1U : 0U;
    Uint16 pos;
    Uint16 i;

    for (pos = 0U; pos < LOG_TOP_N; pos++)
    {
        if ((l[pos].trip == LOG_TOP_EMPTY) || (low ? (value < l[pos].value) : (value > l[pos].value)))
        {
            break;                              /* goes here (equal values: the older entry stays first) */
        }
    }
    if (pos >= LOG_TOP_N)
    {
        return;                                 /* not among the 10 worst */
    }
    for (i = (Uint16)(LOG_TOP_N - 1U); i > pos; i--)
    {
        l[i] = l[i - 1U];                       /* the 10th drops out */
    }
    l[pos].value = value;
    l[pos].id = id;
    l[pos].odo = top_st_odo[k];
    l[pos].bms_min = top_st_min[k];
    l[pos].trip = log_summary.trip_count;
    l[pos].chiller = top_st_ch[k];
    top_changed = 1U;
}

/**
 * @brief   Empty all top-10 lists (RAM).
 */
static void top_clear(void)
{
    Uint16 k;
    Uint16 i;

    for (k = 0U; k < LOG_TOP_LISTS; k++)
    {
        for (i = 0U; i < LOG_TOP_N; i++)
        {
            log_top[k][i].value = 0;
            log_top[k][i].id = 0U;
            log_top[k][i].odo = 0UL;
            log_top[k][i].bms_min = 0UL;
            log_top[k][i].trip = LOG_TOP_EMPTY;
            log_top[k][i].chiller = 0U;
        }
    }
}

/* -- Lifetime summary + error table store -- */
/**
 * @brief   Build the record in rec from the logger data (counter = ls_seq + 1).
 */
static void build(void)
{
    const log_ext_t *ext[8];
    Uint16 pos = LS_SUM_POS;
    Uint16 i;

    ext[0] = &log_summary.temp_max;
    ext[1] = &log_summary.temp_min;
    ext[2] = &log_summary.delta_t;
    ext[3] = &log_summary.cell_max;
    ext[4] = &log_summary.cell_min;
    ext[5] = &log_summary.delta_v;
    ext[6] = &log_summary.dischg_max;
    ext[7] = &log_summary.chg_max;

    put16(rec, 0U, LS_REC_ID);
    put16(rec, 2U, (Uint16)(ls_seq + 1U));
    for (i = 0U; i < 8U; i++)
    {
        put16(rec, pos, (Uint16)ext[i]->value);
        put16(rec, (Uint16)(pos + 2U), ext[i]->id);
        put32(rec, (Uint16)(pos + 4U), ext[i]->odo);
        put32(rec, (Uint16)(pos + 8U), ext[i]->bms_min);
        pos = (Uint16)(pos + LS_EXT_BYTES);
    }
    put32(rec, pos, log_summary.chiller_on_s);
    put16(rec, (Uint16)(pos + 4U), log_summary.chiller_cycles);
    put32(rec, (Uint16)(pos + 6U), log_summary.bms_on_s);
    put16(rec, (Uint16)(pos + 10U), log_summary.trip_count);
    put32(rec, (Uint16)(pos + 12U), log_summary.last_odo);

    pos = LS_ERR_POS;
    for (i = 0U; i < LOG_ERR_COUNT; i++)
    {
        put16(rec, pos, log_err[i].count);
        put32(rec, (Uint16)(pos + 2U), log_err[i].active_s);
        put32(rec, (Uint16)(pos + 6U), log_err[i].last_odo);
        put32(rec, (Uint16)(pos + 10U), log_err[i].last_min);
        pos = (Uint16)(pos + LS_ERR_BYTES);
    }
    put16(rec, LS_CRC_POS, eep_crc16(rec, LS_CRC_POS));
}

/**
 * @brief   Copy a valid record into the logger data.
 * @param   b  Record.
 */
static void apply(const Uint8 *b)
{
    log_ext_t *ext[8];
    Uint16 pos = LS_SUM_POS;
    Uint16 i;

    ext[0] = &log_summary.temp_max;
    ext[1] = &log_summary.temp_min;
    ext[2] = &log_summary.delta_t;
    ext[3] = &log_summary.cell_max;
    ext[4] = &log_summary.cell_min;
    ext[5] = &log_summary.delta_v;
    ext[6] = &log_summary.dischg_max;
    ext[7] = &log_summary.chg_max;

    for (i = 0U; i < 8U; i++)
    {
        ext[i]->value   = (int16)get16(b, pos);
        ext[i]->id      = get16(b, (Uint16)(pos + 2U));
        ext[i]->odo     = get32(b, (Uint16)(pos + 4U));
        ext[i]->bms_min = get32(b, (Uint16)(pos + 8U));
        pos = (Uint16)(pos + LS_EXT_BYTES);
    }
    log_summary.chiller_on_s   = get32(b, pos);
    log_summary.chiller_cycles = get16(b, (Uint16)(pos + 4U));
    log_summary.bms_on_s       = get32(b, (Uint16)(pos + 6U));
    log_summary.trip_count     = get16(b, (Uint16)(pos + 10U));
    log_summary.last_odo       = get32(b, (Uint16)(pos + 12U));

    pos = LS_ERR_POS;
    for (i = 0U; i < LOG_ERR_COUNT; i++)
    {
        log_err[i].count    = get16(b, pos);
        log_err[i].active_s = get32(b, (Uint16)(pos + 2U));
        log_err[i].last_odo = get32(b, (Uint16)(pos + 6U));
        log_err[i].last_min = get32(b, (Uint16)(pos + 10U));
        pos = (Uint16)(pos + LS_ERR_BYTES);
    }
    log_summary_changed = 0U;
}

/**
 * @brief   Read one copy (2 pages) and check id and CRC.
 * @param   addr  LS_ADDR_A or LS_ADDR_B.
 * @param   b     Buffer, LS_REC_LEN bytes.
 * @return  1 = valid, 0 = read failed, blank or corrupt.
 */
static Uint16 read_copy(Uint32 addr, Uint8 *b)
{
    if ((eep_read(addr, b, 256U) != EEP_OK) ||
        (eep_read(addr + 256UL, &b[256], (Uint16)(LS_REC_LEN - 256U)) != EEP_OK))
    {
        return 0U;
    }
    return ((get16(b, 0U) == LS_REC_ID) && (get16(b, LS_CRC_POS) == eep_crc16(b, LS_CRC_POS))) ? 1U : 0U;
}

/**
 * @brief   Compare two save counters (wraps after 65535).
 * @param   a  Counter.
 * @param   b  Counter.
 * @return  1 = a is newer than b.
 */
static Uint16 newer(Uint16 a, Uint16 b)
{
    return ((a != b) && ((Uint16)(a - b) < 0x8000U)) ? 1U : 0U;
}

/**
 * @brief   Start a save: build the record (snapshot of the logger data now).
 */
static void save_start(void)
{
    Uint16 i;

    build();
    sv_addr = next_is_b ? LS_ADDR_B : LS_ADDR_A;
    sv_chunk = 0U;
    for (i = 0U; i < LS_CHUNKS; i++)
    {
        chunk_res[i] = EEP_PENDING;
    }
    sv_state = SV_FEED;
    last_save_tick = CpuTimer0.InterruptCount;
    log_summary_changed = 0U;                   /* changes after this point start a new 10 min */
}

/**
 * @brief   Queue the next chunks while the write queue has room (keeps LS_QUEUE_KEEP places free).
 */
static void save_feed(void)
{
    Uint16 off;
    Uint16 len;

    while ((sv_chunk < LS_CHUNKS) && (eep_queue_free() > LS_QUEUE_KEEP))
    {
        off = (Uint16)(sv_chunk * LS_CHUNK);
        len = ((Uint16)(LS_REC_LEN - off) < LS_CHUNK) ? (Uint16)(LS_REC_LEN - off) : LS_CHUNK;
        if (eep_write(sv_addr + off, &rec[off], len, &chunk_res[sv_chunk]) != EEP_PENDING)
        {
            break;                              /* not accepted: try again on the next call */
        }
        sv_chunk++;
    }
    if (sv_chunk >= LS_CHUNKS)
    {
        sv_state = SV_WAIT;
    }
}

/**
 * @brief   All chunks queued: when they are finished, count the save and switch copies.
 */
static void save_check(void)
{
    Uint16 i;
    Uint16 ok = 1U;

    for (i = 0U; i < LS_CHUNKS; i++)
    {
        if (chunk_res[i] == EEP_PENDING)
        {
            return;                             /* not finished yet */
        }
        if (chunk_res[i] != EEP_OK)
        {
            ok = 0U;
        }
    }
    sv_state = SV_IDLE;
    if (ok)
    {
        ls_seq++;
        ls_saves++;
        next_is_b = next_is_b ? 0U : 1U;        /* the other copy is older now */
    }
    else
    {
        ls_fails++;                             /* this copy is torn: write the same copy next time */
    }
    if (clr_skip_save)
    {
        clr_skip_save = 0U;                     /* built before the clear: does not count */
    }
    else if (ok && (clr_saves > 0U))
    {
        clr_saves--;                            /* one copy holds the cleared record */
    }
    if (clr_saves > 0U)
    {
        requested = 1U;                         /* clear: save again until both copies are cleared */
    }
}

/* -- Top-10 extremes store -- */
/**
 * @brief   CRC-16/CCITT-FALSE, continued over more bytes (same result as eep_crc16() in one go).
 * @param   crc  CRC so far (0xFFFF at the start).
 * @param   d    Bytes.
 * @param   n    Count.
 * @return  New CRC.
 */
static Uint16 crc_upd(Uint16 crc, const Uint8 *d, Uint16 n)
{
    Uint16 i;
    Uint16 j;

    for (i = 0U; i < n; i++)
    {
        crc ^= (Uint16)((d[i] & 0xFFU) << 8);
        for (j = 0U; j < 8U; j++)
        {
            crc = (crc & 0x8000U) ? (Uint16)((crc << 1) ^ 0x1021U) : (Uint16)(crc << 1);
        }
    }
    return crc;
}

/**
 * @brief   Build chunk c of the record into b: chunks 0..19 = 4 entries each, chunk 20 = id, save
 *          counter, CRC. Chunks in order 0, 1, 2 ... (the CRC runs along).
 * @param   c  Chunk 0..TOP_CHUNKS-1.
 * @param   b  Out: chunk bytes.
 */
static void top_chunk(Uint16 c, Uint8 *b)
{
    Uint16 i;
    Uint16 p;
    const log_top_t *t;

    if (c < (TOP_CHUNKS - 1U))
    {
        t = &log_top[0][0] + (c * 4U);
        for (i = 0U; i < 4U; i++, t++)
        {
            p = (Uint16)(i * TOP_ENTRY_BYTES);
            put16(b, p, (Uint16)t->value);
            put16(b, (Uint16)(p + 2U), t->id);
            put32(b, (Uint16)(p + 4U), t->odo);
            put32(b, (Uint16)(p + 8U), t->bms_min);
            put16(b, (Uint16)(p + 12U), t->trip);
            put16(b, (Uint16)(p + 14U), t->chiller);
        }
        top_crc = crc_upd(top_crc, b, EEP_WRITE_MAX);
    }
    else
    {
        put16(b, 0U, TOP_REC_ID);
        put16(b, 2U, (Uint16)(top_seq + 1U));
        top_crc = crc_upd(top_crc, b, 4U);
        put16(b, 4U, top_crc);
    }
}

/**
 * @brief   Read one record copy (blocking, 64 bytes at a time), check id + CRC, optionally load it.
 * @param   addr      Copy address.
 * @param   apply_it  1 = copy the entries into log_top (only call with a copy that checked OK).
 * @param   seq       Out: save counter.
 * @return  1 = valid copy.
 */
static Uint16 top_read(Uint32 addr, Uint16 apply_it, Uint16 *seq)
{
    Uint16 c;
    Uint16 i;
    Uint16 p;
    Uint16 crc = 0xFFFFU;
    log_top_t *t;

    for (c = 0U; c < (TOP_CHUNKS - 1U); c++)
    {
        if (eep_read(addr + ((Uint32)c * EEP_WRITE_MAX), top_buf, EEP_WRITE_MAX) != EEP_OK)
        {
            return 0U;
        }
        crc = crc_upd(crc, top_buf, EEP_WRITE_MAX);
        if (apply_it)
        {
            t = &log_top[0][0] + (c * 4U);
            for (i = 0U; i < 4U; i++, t++)
            {
                p = (Uint16)(i * TOP_ENTRY_BYTES);
                t->value   = (int16)get16(top_buf, p);
                t->id      = get16(top_buf, (Uint16)(p + 2U));
                t->odo     = get32(top_buf, (Uint16)(p + 4U));
                t->bms_min = get32(top_buf, (Uint16)(p + 8U));
                t->trip    = get16(top_buf, (Uint16)(p + 12U));
                t->chiller = get16(top_buf, (Uint16)(p + 14U));
            }
        }
    }
    if (eep_read(addr + ((Uint32)c * EEP_WRITE_MAX), top_buf, TOP_TAIL_BYTES) != EEP_OK)
    {
        return 0U;
    }
    crc = crc_upd(crc, top_buf, 4U);
    *seq = get16(top_buf, 2U);
    return ((get16(top_buf, 0U) == TOP_REC_ID) && (get16(top_buf, 4U) == crc)) ? 1U : 0U;
}

/**
 * @brief   Save the top-10 record (older copy) when a list changed or a clear needs it; feed and check.
 */
static void top_save_task(void)
{
    Uint16 i;
    Uint16 ok;
    Uint32 addr = top_next_b ? TOP_ADDR_B : TOP_ADDR_A;

    if (top_state == SV_IDLE)
    {
        if (!top_changed && (top_clr_saves == 0U))
        {
            return;
        }
        top_changed = 0U;                       /* changes from now on: saved again after this one */
        top_chunk_i = 0U;
        top_crc = 0xFFFFU;
        for (i = 0U; i < TOP_CHUNKS; i++)
        {
            top_res[i] = EEP_PENDING;
        }
        top_state = SV_FEED;
    }
    if (top_state == SV_FEED)
    {
        while ((top_chunk_i < TOP_CHUNKS) && (eep_queue_free() > LS_QUEUE_KEEP))
        {
            Uint16 n = (top_chunk_i == (TOP_CHUNKS - 1U)) ? TOP_TAIL_BYTES : EEP_WRITE_MAX;
            Uint16 crc_before = top_crc;

            top_chunk(top_chunk_i, top_buf);
            if (eep_write(addr + ((Uint32)top_chunk_i * EEP_WRITE_MAX), top_buf, n, &top_res[top_chunk_i]) != EEP_PENDING)
            {
                top_crc = crc_before;           /* not accepted: build the same chunk again next call */
                break;
            }
            top_chunk_i++;
        }
        if (top_chunk_i >= TOP_CHUNKS)
        {
            top_state = SV_WAIT;
        }
        return;
    }
    /* SV_WAIT */
    ok = 1U;
    for (i = 0U; i < TOP_CHUNKS; i++)
    {
        if (top_res[i] == EEP_PENDING)
        {
            return;
        }
        if (top_res[i] != EEP_OK)
        {
            ok = 0U;
        }
    }
    top_state = SV_IDLE;
    if (ok)
    {
        top_seq++;
        top_saves++;
        top_next_b = top_next_b ? 0U : 1U;
        if (top_clr_saves > 0U)
        {
            top_clr_saves--;
        }
    }
    else
    {
        top_fails++;
        top_changed = 1U;                       /* torn copy: write the same copy again */
    }
}

/* -- Trip ring + error event ring -- */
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
 * @brief   Trip to its 53-byte payload (layout in bms_logger.h).
 * @param   t  Trip.
 * @param   b  Out: payload.
 */
static void trip_pack(const log_trip_t *t, Uint8 *b)
{
    b[0] = t->type & 0xFFU;
    put32(b, 1U, t->odo_start);
    put32(b, 5U, t->odo_end);
    put32(b, 9U, t->min_start);
    put32(b, 13U, t->duration_s);
    put16(b, 17U, t->soc_start);
    put16(b, 19U, t->soc_end);
    put16(b, 21U, (Uint16)t->temp_max);
    b[23] = t->temp_max_id & 0xFFU;
    put16(b, 24U, (Uint16)t->temp_min);
    b[26] = t->temp_min_id & 0xFFU;
    put16(b, 27U, (Uint16)t->delta_t);
    put16(b, 29U, t->cell_max_mv);
    b[31] = t->cell_max_id & 0xFFU;
    put16(b, 32U, t->cell_min_mv);
    b[34] = t->cell_min_id & 0xFFU;
    put16(b, 35U, t->delta_mv);
    put16(b, 37U, (Uint16)t->dischg_max);
    put16(b, 39U, (Uint16)t->chg_max);
    put32(b, 41U, t->chiller_on_s);
    put32(b, 45U, t->err_mask);
    put32(b, 49U, 0UL);                         /* reserved: RTC time (step 13) */
}

/**
 * @brief   Event to its 17-byte payload (layout in bms_logger.h).
 * @param   e  Event.
 * @param   b  Out: payload.
 */
static void event_pack(const log_event_t *e, Uint8 *b)
{
    b[0] = e->code & 0xFFU;
    put32(b, 1U, e->odo);
    put32(b, 5U, e->bms_min);
    put32(b, 9U, e->duration_s);
    put32(b, 13U, 0UL);                         /* reserved: RTC time (step 13) */
}

/**
 * @brief   Temperature to one byte: -127..127 degC, 0x80 = unknown.
 * @param   v  degC (INT16_LOWEST = unknown).
 * @return  Byte.
 */
static Uint16 s8(int16 v)
{
    if (v == (int16)INT16_LOWEST)
    {
        return 0x80U;
    }
    if (v > 127)
    {
        v = 127;
    }
    if (v < -127)
    {
        v = -127;
    }
    return (Uint16)v & 0xFFU;
}

/**
 * @brief   32-bit value to 16 bits, saturated.
 * @param   v  Value.
 * @return  0..0xFFFF.
 */
static Uint16 u16sat(Uint32 v)
{
    return (v > 0xFFFFUL) ? 0xFFFFU : (Uint16)v;
}

/**
 * @brief   Trip + its profile to the 55-byte profile payload (layout in bms_logger.h).
 * @param   t  Trip (extreme values).
 * @param   p  Profile (times, start values, chiller timing).
 * @param   b  Out: payload.
 */
static void prof_pack(const log_trip_t *t, const log_prof_t *p, Uint8 *b)
{
    b[0] = t->type & 0xFFU;
    put32(b, 1U, t->min_start);
    b[5] = s8(p->temp_start);
    b[6] = s8(t->temp_max);
    b[7] = t->temp_max_id & 0xFFU;
    put16(b, 8U, p->t_temp_max);
    b[10] = (t->delta_t > 255) ? 255U : ((t->delta_t < 0) ? 0U : (Uint16)t->delta_t);
    b[11] = p->dt_hi_id & 0xFFU;
    b[12] = p->dt_lo_id & 0xFFU;
    put16(b, 13U, p->t_delta_t);
    put16(b, 15U, p->cell_max_start);
    put16(b, 17U, p->cell_min_start);
    put16(b, 19U, t->cell_max_mv);
    b[21] = t->cell_max_id & 0xFFU;
    put16(b, 22U, p->t_cell_max);
    put16(b, 24U, (t->cell_min_mv == 0xFFFFU) ? 0U : t->cell_min_mv);
    b[26] = t->cell_min_id & 0xFFU;
    put16(b, 27U, p->t_cell_min);
    put16(b, 29U, t->delta_mv);
    b[31] = p->dv_hi_id & 0xFFU;
    b[32] = p->dv_lo_id & 0xFFU;
    put16(b, 33U, p->t_delta_v);
    put16(b, 35U, (Uint16)p->dv_current);
    put16(b, 37U, (Uint16)t->dischg_max);
    put16(b, 39U, p->t_dischg_max);
    put16(b, 41U, (Uint16)t->chg_max);
    put16(b, 43U, p->t_chg_max);
    put16(b, 45U, p->chiller_cycles);
    put16(b, 47U, p->t_chiller_on);
    put16(b, 49U, p->chiller_on_max_s);
    put16(b, 51U, p->chiller_off_max_s);
    b[53] = s8(p->temp_chiller_on);
    b[54] = s8(p->temp_chiller_off);
}

/* -- Logger clear -- */
/**
 * @brief   Clear request (CAN interrupt): only stored here, checked and done by history_task().
 * @see     bms_logger.h
 */
void logclear_request(Uint16 key1, Uint16 key2, Uint16 what)
{
    clr_req_k1 = key1 & 0xFFU;
    clr_req_k2 = key2 & 0xFFU;
    clr_req_what = what & 0xFFU;
    clr_req = 1U;                               /* set last: clear_task() reads it first */
}

/**
 * @brief   Fill a page 20 status frame if one is due.
 * @see     bms_logger.h
 */
Uint16 logclear_fill(Uint16 *d)
{
    if (!clr_status_due)
    {
        return 0U;
    }
    clr_status_due = 0U;
    d[0] = LOGCLR_PAGE;
    d[1] = logclr_state & 0xFFU;
    d[2] = logclr_what & 0xFFU;
    d[3] = logclr_pages_done & 0xFFU;
    d[4] = (logclr_pages_done >> 8) & 0xFFU;
    d[5] = logclr_pages_total & 0xFFU;
    d[6] = (logclr_pages_total >> 8) & 0xFFU;
    d[7] = (logclr_fails > 255U) ? 255U : logclr_fails;
    return 1U;
}

/**
 * @brief   Take a waiting request, run the clear: wait for the rings to be idle, erase their pages
 *          (one page = 4 queued writes), wait for both record saves, report.
 */
static void clear_task(void)
{
    Uint16 i;
    Uint16 page;
    Uint16 busy;

    if (clr_req)
    {
        Uint16 k1 = clr_req_k1;
        Uint16 k2 = clr_req_k2;
        Uint16 what = clr_req_what;

        clr_req = 0U;
        if (logclr_state == LOGCLR_ST_RUNNING)
        {
            /* already running: ignore */
        }
        else if ((k1 != LOGCLR_KEY1) || (k2 != LOGCLR_KEY2) || ((what & LOGCLR_ALL) == 0U))
        {
            logclr_state = LOGCLR_ST_REFUSED_KEY;
            logclr_what = what;
            clr_status_due = 1U;
        }
        else if (log_trip_active)
        {
            logclr_state = LOGCLR_ST_REFUSED_CLOSED;
            logclr_what = what;
            clr_status_due = 1U;
        }
        else
        {
            clear_start(what & LOGCLR_ALL);
        }
    }

    if (logclr_state != LOGCLR_ST_RUNNING)
    {
        return;
    }
    if ((CpuTimer0.InterruptCount - clr_status_tick) >= CLR_STATUS_TICKS)
    {
        clr_status_tick = CpuTimer0.InterruptCount;
        clr_status_due = 1U;                    /* progress every 1 s */
    }

    if (logclr_pages_done < logclr_pages_total)
    {
        if (!clr_erasing)
        {
            if ((trip_state != 0U) || (event_state != 0U) || (prof_state != 0U))
            {
                return;                         /* a ring save is running: let it finish first */
            }
            clr_erasing = 1U;
        }
        page = clear_page(logclr_pages_done);
        if (clr_queued == 0U && eep_page_is_bad(page))
        {
            logclr_pages_done++;                /* bad page: never written, nothing to erase */
            return;
        }
        while ((clr_queued < CLR_CHUNKS) && (eep_queue_free() > LS_QUEUE_KEEP))
        {
            clr_res[clr_queued] = EEP_PENDING;
            if (eep_write(((Uint32)page << 8) + ((Uint32)clr_queued * EEP_WRITE_MAX), clr_blank, EEP_WRITE_MAX,
                          &clr_res[clr_queued]) != EEP_PENDING)
            {
                break;                          /* not accepted: try again on the next call */
            }
            clr_queued++;
        }
        if (clr_queued < CLR_CHUNKS)
        {
            return;
        }
        busy = 0U;
        for (i = 0U; i < CLR_CHUNKS; i++)
        {
            if (clr_res[i] == EEP_PENDING)
            {
                busy = 1U;
            }
        }
        if (busy)
        {
            return;
        }
        for (i = 0U; i < CLR_CHUNKS; i++)
        {
            if (clr_res[i] != EEP_OK)
            {
                logclr_fails++;                 /* that chunk keeps its old bytes */
            }
        }
        clr_queued = 0U;
        logclr_pages_done++;
        if (logclr_pages_done < logclr_pages_total)
        {
            return;
        }
        /* all pages blank: the rings start empty, numbering goes on (old leftovers sort before new) */
        if (logclr_what & LOGCLR_EVENTS)
        {
            event_ring.newest = RING_NONE;
            event_ring.next = 0U;
            event_ring.pending = RING_NONE;
        }
        if (logclr_what & LOGCLR_TRIPS)
        {
            trip_ring.newest = RING_NONE;
            trip_ring.next = 0U;
            trip_ring.pending = RING_NONE;
            prof_ring.newest = RING_NONE;
            prof_ring.next = 0U;
            prof_ring.pending = RING_NONE;
        }
        clr_erasing = 0U;
    }

    if ((clr_saves > 0U) || (top_clr_saves > 0U))
    {
        return;                                 /* record copies not both saved yet (save_check / top_save_task) */
    }
    logclr_state = (logclr_fails == 0U) ? LOGCLR_ST_DONE : LOGCLR_ST_DONE_ERRORS;
    clr_status_due = 1U;
}

/**
 * @brief   Accepted request: clear the RAM data now, set up the ring erase and the record saves.
 * @param   what  LOGCLR_xxx bits.
 */
static void clear_start(Uint16 what)
{
    Uint16 i;

    logclr_what = what;
    logclr_fails = 0U;
    logclr_pages_done = 0U;
    clr_queued = 0U;
    clr_erasing = 0U;
    clr_ev_pages = (what & LOGCLR_EVENTS) ? EVENT_PAGES : 0U;
    clr_tr_pages = (what & LOGCLR_TRIPS) ? TRIP_PAGES : 0U;
    logclr_pages_total = (Uint16)(clr_ev_pages + clr_tr_pages + ((what & LOGCLR_TRIPS) ? PROF_PAGES : 0U));

    if (what & LOGCLR_ERRORS)
    {
        for (i = 0U; i < LOG_ERR_COUNT; i++)
        {
            log_err[i].count = 0U;              /* err_was[] is kept: an active error is not counted again */
            log_err[i].active_s = 0UL;
            log_err[i].last_odo = 0UL;
            log_err[i].last_min = 0UL;
        }
    }
    if (what & LOGCLR_EVENTS)
    {
        ev_head = 0U;                           /* finished events not saved yet */
        ev_count = 0U;
    }
    if (what & LOGCLR_TRIPS)
    {
        log_trip_ready = 0U;                    /* finished trip not saved yet */
    }
    if (what & LOGCLR_SUMMARY)
    {
        clear_ext(&log_summary.temp_max, INT16_LOWEST);
        clear_ext(&log_summary.temp_min, INT16_HIGHEST);
        clear_ext(&log_summary.delta_t, 0);
        clear_ext(&log_summary.cell_max, 0);
        clear_ext(&log_summary.cell_min, INT16_HIGHEST);
        clear_ext(&log_summary.delta_v, 0);
        clear_ext(&log_summary.dischg_max, 0);
        clear_ext(&log_summary.chg_max, 0);
        log_summary.chiller_on_s = 0UL;
        log_summary.chiller_cycles = 0U;
        log_summary.trip_count = 0U;
        log_summary.last_odo = cur_odo;         /* bms_on_s is kept */
        top_clear();
        top_changed = 0U;
        top_clr_saves = (top_state != SV_IDLE) ? 3U : 2U;   /* both copies (+1: a save built before) */
    }
    if (what & (LOGCLR_ERRORS | LOGCLR_SUMMARY))
    {
        clr_skip_save = (sv_state != SV_IDLE) ? 1U : 0U;
        clr_saves = 2U;                         /* both copies, so no old copy can be loaded */
        requested = 1U;
    }
    else
    {
        clr_saves = 0U;
    }
    logclr_state = LOGCLR_ST_RUNNING;
    clr_status_tick = CpuTimer0.InterruptCount;
    clr_status_due = 1U;
}

/**
 * @brief   Chip page of an erase list index: event ring pages, then trip ring pages, then trip profile pages.
 * @param   idx  0..logclr_pages_total-1.
 * @return  Chip page.
 */
static Uint16 clear_page(Uint16 idx)
{
    if (idx < clr_ev_pages)
    {
        return (Uint16)(EVENT_FIRST_PAGE + idx);
    }
    if (idx < (Uint16)(clr_ev_pages + clr_tr_pages))
    {
        return (Uint16)(TRIP_FIRST_PAGE + (idx - clr_ev_pages));
    }
    return (Uint16)(PROF_FIRST_PAGE + (idx - clr_ev_pages - clr_tr_pages));
}

/* end of file */
