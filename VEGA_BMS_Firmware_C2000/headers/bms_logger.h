/**
 * @file    bms_logger.h
 * @brief   Data logger: logger in RAM, lifetime summary store, trip / error event history.
 * @details Parts (same order in bms_logger.h and bms_logger.c):
 *            1. Logger in RAM (was bms_logger.c/.h)
 *            2. Lifetime summary + error table store (was eeprom_logstore.c/.h)
 *            3. Trip ring + error event ring (was eeprom_history.c/.h)
 *
 *          --- Part 1: Logger in RAM ---
 *          BMS data logger (RAM part): lifetime extremes and totals, error counters, current
 *          trip and error events. Step 8/9 store this in the EEPROM, step 10 sends it on 0x35.
 *          logger_task() runs once per CpuTimer0 tick (50 ms) from the main loop. Inputs come in
 *          a logger_input_t filled by the caller, so this module does not use firmware globals.
 *          Every extreme has a stamp: odometer (raw, km) and BMS operating minutes.
 *
 *          Error codes (same as the DBC, LOG_ErrCode):
 *            1..8   pack error bits (fixSetG bit 0..7)
 *            11..17 trip cause 1..7 (latched until BMS reset)
 *            21..29 chiller fault 1..9 (latched until BMS reset)
 *            31..33 pump fault 1..3 (latched until BMS reset)
 *
 *          --- Part 2: Lifetime summary + error table store ---
 *          Stores the logger lifetime summary and error table in the EEPROM (one 496-byte record,
 *          copies A and B in block 0x57), so they survive power off.
 *          Record (little-endian, 2 pages):
 *            0..1     record id + version (LS_REC_ID)
 *            2..3     save counter (+1 per save, the higher valid copy is newer)
 *            4..115   lifetime summary: 8 extremes x 12 bytes (value, id, odo, minutes),
 *                     chiller ON s, chiller cycles, BMS ON s, trip count, last odo
 *            116..493 error table: 27 x 14 bytes (count, active s, last odo, last minutes)
 *            494..495 CRC-16/CCITT-FALSE of bytes 0..493
 *          Copy A: block 0x57 pages 0..1 (chip pages 768..769), copy B: pages 2..3 (770..771).
 *          Each save writes only the older copy (A, B, A ...): half the wear, and a power loss
 *          during a save still leaves the other copy (the previous save).
 *          Save: at trip end, every 10 min while a trip runs or something changed, else every 60 min.
 *
 *          --- Part 3: Trip ring + error event ring ---
 *          Trip history and error event history in the EEPROM (two ring logs in block 0x57).
 *          Trip ring:  block 0x57 pages 4..99   (chip pages 772..867), 64-byte slots, 384 trips.
 *          Event ring: block 0x57 pages 100..163 (chip pages 868..931), 32-byte slots, 512 events.
 *          The oldest record is overwritten when a ring is full (also for the trip profile ring below).
 *
 *          Trip payload (53 bytes, little-endian):
 *            0 type, 1..4 odo start, 5..8 odo end, 9..12 start minute, 13..16 duration s,
 *            17..18 SOC start, 19..20 SOC end, 21..22 temp max, 23 probe, 24..25 temp min, 26 probe,
 *            27..28 delta T, 29..30 cell max mV, 31 cell, 32..33 cell min mV, 34 cell, 35..36 delta mV,
 *            37..38 discharge max, 39..40 charge max, 41..44 chiller s, 45..48 error mask,
 *            49..52 reserved for the RTC time (0)
 *          Event payload (17 bytes): 0 code, 1..4 odo, 5..8 minute, 9..12 duration s,
 *            13..16 reserved for the RTC time (0)
 *
 *          Trip profile ring: block 0x57 pages 169..176 (chip pages 937..944), 64-byte slots,
 *          32 trips (the newest 10+ are always there). One record per trip, saved with the trip
 *          record; bytes 1..4 = the trip's start minute, so it links to its trip record.
 *          Times are seconds from the contactor close (trip start), max 65535.
 *          Trip profile payload (55 bytes, little-endian):
 *            0 type (1 drive, 2 charge), 1..4 start minute,
 *            5 temp at the start (int8 degC, -128 = unknown),
 *            6 temp max (int8), 7 probe, 8..9 time to temp max,
 *            10 delta T max (degC), 11 high probe, 12 low probe, 13..14 time to delta T max,
 *            15..16 cell max at the start mV, 17..18 cell min at the start mV (0 = unknown),
 *            19..20 cell max mV, 21 cell, 22..23 time to cell max,
 *            24..25 cell min mV, 26 cell, 27..28 time to cell min,
 *            29..30 delta V max mV, 31 high cell, 32 low cell, 33..34 time to delta V max,
 *            35..36 pack current at delta V max (A x 100, + = discharge),
 *            37..38 discharge max (A x 100), 39..40 time to it,
 *            41..42 charge max (A x 100), 43..44 time to it,
 *            45..46 chiller cycles (OFF -> ON) in the trip, 47..48 time to the first chiller ON
 *            (0xFFFF = never ON), 49..50 longest chiller ON s, 51..52 longest chiller OFF s
 *            (between two ON periods), 53 temp max at the first chiller ON (int8),
 *            54 temp max when it first switched OFF (int8, -128 = not OFF in the trip)
 *
 *          --- Part 4: Top-10 extremes ---
 *          For each of the 8 extremes of the summary (temp max, temp min, delta T, cell max, cell min,
 *          delta V, discharge max, charge max) the 10 worst values ever, at most one per trip
 *          (the trip's own extreme, added when the trip ends). Each entry: value, probe / cell,
 *          odometer, BMS minute, trip number and the chiller state with how long it was in that state.
 *          Record (1286 bytes, little-endian): 0..1279 8 lists x 10 entries x 16 bytes
 *            (list order as above, worst first; 4 entries per 64-byte write),
 *            entry: 0..1 value, 2..3 probe / cell (delta: high << 8 | low), 4..7 odo km,
 *            8..11 BMS minute, 12..13 trip number (0xFFFF = empty entry),
 *            14..15 chiller: bit 15 = ON, bits 0..14 = seconds in that state (0x7FFF = 9.1 h or more)
 *            1280..1281 id 0x01B1, 1282..1283 save counter,
 *            1284..1285 CRC-16/CCITT-FALSE of bytes 0..1283
 *          Copy A: block 0x57 pages 177..182 (chip pages 945..950), copy B: pages 183..188 (951..956).
 *          Saved (older copy, A / B alternating) only when a trip end changed a list.
 *          Loaded by logstore_load(), saved by logstore_task(); logger clear bit LOGCLR_SUMMARY clears it.
 *
 *          Events are limited to HIST_EVENTS_PER_MIN per minute (an error that switches on and off
 *          quickly cannot wear the EEPROM); the extra ones are counted in hist_events_dropped.
 * @author  Danushka Weerasinghe
 * @date    2026-11-18
 */

#ifndef BMS_LOGGER_H_
#define BMS_LOGGER_H_

/* Hardware includes ---------------------------------------------------------*/
#include "DSP28x_Project.h"         /* Uint8, Uint16, Uint32, int16, CpuTimer0, DELAY_US */

/* Public defines ------------------------------------------------------------*/
/* -- Logger in RAM -- */
#define LOG_ERR_COUNT               27U     /**< Error codes in the table */
#define LOG_EVENT_QUEUE             8U      /**< Finished error events waiting for step 9 */

#define LOG_TRIP_DRIVE              1U      /**< Trip type: driving */
#define LOG_TRIP_CHARGE             2U      /**< Trip type: charging was seen during the trip */

/* -- Trip ring + error event ring -- */
#define HIST_EVENTS_PER_MIN         6U      /**< Most error events saved per minute */
#define LOG_TIME_MAX                0xFFFFU /**< Trip profile time saturation, s; also "never" */

/* -- Top-10 extremes -- */
#define LOG_TOP_LISTS               8U      /**< Lists: same order as the summary extremes */
#define LOG_TOP_N                   10U     /**< Entries per list */
#define LOG_TOP_EMPTY               0xFFFFU /**< trip value of an empty entry */
#define LOG_CHILLER_ON_BIT          0x8000U /**< log_top_t.chiller: bit 15 = chiller ON */

/* -- Logger clear (0xED param 0x14) -- */                                                         // NEW (step 14)
#define LOGCLR_KEY1                 0xC1U   /**< 0xED byte 1: key, must match */
#define LOGCLR_KEY2                 0xEAU   /**< 0xED byte 2: key, must match */
#define LOGCLR_ERRORS               0x01U   /**< byte 3 bit: error table (count, active s, last odo / minute) */
#define LOGCLR_EVENTS               0x02U   /**< byte 3 bit: error event history (event ring) */
#define LOGCLR_TRIPS                0x04U   /**< byte 3 bit: trip history (trip ring + trip profile ring) */
#define LOGCLR_SUMMARY              0x08U   /**< byte 3 bit: extremes + top-10 extremes, chiller time / cycles, trip count */
#define LOGCLR_ALL                  0x0FU   /**< All of the above (BMS on-time is always kept) */
#define LOGCLR_PAGE                 20U     /**< 0x35 mux page of the clear status */

/* Public enums (logger clear) -----------------------------------------------*/
/**
 * @brief   State of the logger clear, sent on 0x35 page 20 byte 1.
 */
typedef enum
{
    LOGCLR_ST_IDLE = 0,             /**< No clear since power-up */
    LOGCLR_ST_RUNNING,              /**< Clear accepted and running */
    LOGCLR_ST_DONE,                 /**< Finished: RAM cleared, record saved to both copies, rings erased */
    LOGCLR_ST_REFUSED_KEY,          /**< Not started: wrong key bytes or nothing selected */
    LOGCLR_ST_REFUSED_CLOSED,       /**< Not started: contactors closed (trip running) */
    LOGCLR_ST_DONE_ERRORS           /**< Finished, but some ring writes failed (count in page 20 byte 7) */
} logclr_state_t;

/* Public enums --------------------------------------------------------------*/
/* -- Lifetime summary + error table store -- */
/**
 * @brief   Result of logstore_load() at start-up.
 */
typedef enum
{
    LS_LOADED = 0,                  /**< Both copies valid, newer one loaded */
    LS_LOADED_ONE,                  /**< One copy valid and loaded (the other is blank / torn; rewritten on the next save) */
    LS_EMPTY                        /**< No valid copy: new pack or first boot with this firmware, logger starts from zero */
} ls_status_t;

/* Public structs ------------------------------------------------------------*/
/* -- Logger in RAM -- */
/**
 * @brief   Inputs, filled by the caller on every main loop pass.
 */
typedef struct
{
    Uint16 valid;                   /**< 1 = BMS data valid (first_data_cycle_ok); 0 = nothing is logged */
    int16  temp_max;                /**< Highest cell temperature, degC (raw 8-bit value also accepted) */
    Uint16 temp_max_id;             /**< Probe of temp_max */
    int16  temp_min;                /**< Lowest cell temperature, degC */
    Uint16 temp_min_id;             /**< Probe of temp_min */
    Uint16 cell_max_mv;             /**< Highest cell voltage, mV */
    Uint16 cell_max_id;             /**< Cell of cell_max_mv */
    Uint16 cell_min_mv;             /**< Lowest cell voltage, mV */
    Uint16 cell_min_id;             /**< Cell of cell_min_mv */
    int16  current_ca;              /**< Pack current, A x 100, positive = discharge (Current_value) */
    Uint16 soc_x100;                /**< SOC, % x 100 */
    Uint32 odo;                     /**< Odometer from the VCU (0x41), raw km; 0 = not received yet */
    Uint16 contactor_closed;        /**< 1 = contactors closed (trip running) */
    Uint16 charging;                /**< 1 = charger connected / fast charging */
    Uint16 chiller_on;              /**< 1 = chiller compressor ON */
    Uint16 pack_err_bits;           /**< fixSetG.all: bit 0..7 = codes 1..8 */
    Uint16 trip_cause;              /**< trip_cause, 0 = none, 1..7 = codes 11..17 */
    Uint16 chiller_fault;           /**< chiller_fault_code, 0 = none, 1..9 = codes 21..29 */
    Uint16 pump_fault;              /**< pump_fault_code, 0 = none, 1..3 = codes 31..33 */
} logger_input_t;

/**
 * @brief   One extreme value with its stamp.
 */
typedef struct
{
    int16  value;                   /**< Value (unit depends on the field) */
    Uint16 id;                      /**< Probe / cell (delta: high id << 8 | low id) */
    Uint32 odo;                     /**< Odometer when it happened, km (0 = unknown) */
    Uint32 bms_min;                 /**< BMS operating minutes when it happened */
} log_ext_t;

/**
 * @brief   Lifetime summary (since production; loaded from / saved to the EEPROM in step 8).
 */
typedef struct
{
    log_ext_t temp_max;             /**< Highest temperature, degC, id = probe */
    log_ext_t temp_min;             /**< Lowest temperature, degC, id = probe */
    log_ext_t delta_t;              /**< Largest max - min temperature, degC */
    log_ext_t cell_max;             /**< Highest cell voltage, mV, id = cell */
    log_ext_t cell_min;             /**< Lowest cell voltage, mV, id = cell */
    log_ext_t delta_v;              /**< Largest max - min cell voltage, mV */
    log_ext_t dischg_max;           /**< Highest discharge current, A x 100 */
    log_ext_t chg_max;              /**< Highest charge current (magnitude), A x 100 */
    Uint32 chiller_on_s;            /**< Total chiller ON time, s */
    Uint16 chiller_cycles;          /**< Chiller OFF -> ON switches */
    Uint32 bms_on_s;                /**< Total BMS operating time, s */
    Uint16 trip_count;              /**< Trips (contactors close -> open) */
    Uint32 last_odo;                /**< Last odometer received, km */
} log_summary_t;

/**
 * @brief   Counters of one error code.
 */
typedef struct
{
    Uint16 count;                   /**< Times it became active */
    Uint32 active_s;                /**< Total active time, s */
    Uint32 last_odo;                /**< Odometer at the last start, km */
    Uint32 last_min;                /**< BMS minutes at the last start */
} log_err_t;

/**
 * @brief   One trip (contactors close -> open).
 */
typedef struct
{
    Uint16 type;                    /**< LOG_TRIP_DRIVE or LOG_TRIP_CHARGE */
    Uint32 odo_start;               /**< Odometer at the start, km */
    Uint32 odo_end;                 /**< Odometer at the end, km */
    Uint32 min_start;               /**< BMS minutes at the start */
    Uint32 duration_s;              /**< Trip duration, s */
    Uint16 soc_start;               /**< SOC at the start, % x 100 */
    Uint16 soc_end;                 /**< SOC at the end, % x 100 */
    int16  temp_max;                /**< Highest temperature in the trip, degC */
    Uint16 temp_max_id;             /**< Its probe */
    int16  temp_min;                /**< Lowest temperature in the trip, degC */
    Uint16 temp_min_id;             /**< Its probe */
    int16  delta_t;                 /**< Largest max - min temperature in the trip, degC */
    Uint16 cell_max_mv;             /**< Highest cell voltage in the trip, mV */
    Uint16 cell_max_id;             /**< Its cell */
    Uint16 cell_min_mv;             /**< Lowest cell voltage in the trip, mV */
    Uint16 cell_min_id;             /**< Its cell */
    Uint16 delta_mv;                /**< Largest max - min cell voltage in the trip, mV */
    int16  dischg_max;              /**< Highest discharge current in the trip, A x 100 */
    int16  chg_max;                 /**< Highest charge current in the trip (magnitude), A x 100 */
    Uint32 chiller_on_s;            /**< Chiller ON time in the trip, s */
    Uint32 err_mask;                /**< Error codes seen in the trip: bit n = table index n */
} log_trip_t;

/**
 * @brief   Trip profile: when the trip extremes were reached, the start values, chiller timing.
 *          Values of the extremes are in log_trip_t; times are seconds from the trip start.
 */
typedef struct
{
    int16  temp_start;              /**< Highest temperature at the start, degC (INT16 lowest = unknown) */
    Uint16 cell_max_start;          /**< Highest cell voltage at the start, mV (0 = unknown) */
    Uint16 cell_min_start;          /**< Lowest cell voltage at the start, mV (0 = unknown) */
    Uint16 t_temp_max;              /**< Time to temp max, s */
    Uint16 t_delta_t;               /**< Time to delta T max, s */
    Uint16 dt_hi_id;                /**< Probe with the highest temperature at delta T max */
    Uint16 dt_lo_id;                /**< Probe with the lowest temperature at delta T max */
    Uint16 t_cell_max;              /**< Time to cell max, s */
    Uint16 t_cell_min;              /**< Time to cell min, s */
    Uint16 t_delta_v;               /**< Time to delta V max, s */
    Uint16 dv_hi_id;                /**< Highest cell at delta V max */
    Uint16 dv_lo_id;                /**< Lowest cell at delta V max */
    int16  dv_current;              /**< Pack current at delta V max, A x 100, + = discharge */
    Uint16 t_dischg_max;            /**< Time to discharge max, s */
    Uint16 t_chg_max;               /**< Time to charge max, s */
    Uint16 chiller_cycles;          /**< Chiller OFF -> ON in the trip (ON at the start counts 1) */
    Uint16 t_chiller_on;            /**< Time to the first chiller ON, s (LOG_TIME_MAX = never) */
    Uint16 chiller_on_max_s;        /**< Longest chiller ON period in the trip, s */
    Uint16 chiller_off_max_s;       /**< Longest chiller OFF period between two ON periods, s */
    int16  temp_chiller_on;         /**< Temp max at the first chiller ON, degC (INT16 lowest = unknown) */
    int16  temp_chiller_off;        /**< Temp max at the first chiller OFF, degC (INT16 lowest = unknown) */
} log_prof_t;

/**
 * @brief   One top-10 entry (one trip's extreme).
 */
typedef struct
{
    int16  value;                   /**< Value (unit as the summary extreme) */
    Uint16 id;                      /**< Probe / cell (delta: high << 8 | low) */
    Uint32 odo;                     /**< Odometer when it happened, km */
    Uint32 bms_min;                 /**< BMS operating minutes when it happened */
    Uint16 trip;                    /**< Trip number (summary trip count after that trip), LOG_TOP_EMPTY = empty */
    Uint16 chiller;                 /**< Bit 15 = chiller ON, bits 0..14 = s in that state (max 0x7FFF) */
} log_top_t;

/**
 * @brief   One finished error occurrence (for the event ring, step 9).
 */
typedef struct
{
    Uint16 code;                    /**< Error code (1..33, see the file description) */
    Uint32 odo;                     /**< Odometer at the start, km */
    Uint32 bms_min;                 /**< BMS minutes at the start */
    Uint32 duration_s;              /**< How long it was active, s */
} log_event_t;

/* Extern declarations -------------------------------------------------------*/
/* -- Logger in RAM -- */
extern log_summary_t log_summary;               /**< Lifetime summary */
extern log_err_t     log_err[LOG_ERR_COUNT];    /**< Error table, index -> code: logger_err_code() */
extern log_trip_t    log_trip;                  /**< Trip running now (valid while log_trip_active = 1) */
extern log_trip_t    log_last_trip;             /**< Last finished trip */
extern log_prof_t    log_prof;                  /**< Profile of the trip running now */
extern log_prof_t    log_last_prof;             /**< Profile of the last finished trip */
extern log_top_t     log_top[LOG_TOP_LISTS][LOG_TOP_N]; /**< Top-10 extremes, worst first */
extern Uint16        log_trip_active;           /**< 1 = a trip is running */
extern Uint16        log_trip_ready;            /**< 1 = log_last_trip is new (step 9 stores it and clears this) */
extern Uint16        log_summary_changed;       /**< 1 = an extreme or counter changed (step 8 clears it after a save) */
extern Uint16        log_event_lost;            /**< Events dropped because the queue was full */

/* -- Lifetime summary + error table store -- */
extern ls_status_t ls_status;       /**< Result of logstore_load() */
extern Uint16 ls_seq;               /**< Save counter of the newest copy */
extern Uint16 ls_saves;             /**< Saves finished since power-up */
extern Uint16 ls_fails;             /**< Saves failed since power-up (that copy is written again next time) */
extern Uint16 top_status;           /**< Top-10 load at start-up: 0 both copies, 1 one copy, 2 none (empty lists) */
extern Uint16 top_saves;            /**< Top-10 saves finished since power-up */
extern Uint16 top_fails;            /**< Top-10 saves failed since power-up (written again) */

/* -- Trip ring + error event ring -- */
extern Uint16 hist_trips_saved;     /**< Trips saved since power-up */
extern Uint16 hist_profs_saved;     /**< Trip profiles saved since power-up */
extern Uint16 hist_events_saved;    /**< Events saved since power-up */
extern Uint16 hist_events_dropped;  /**< Events not saved (rate limit) since power-up */
extern Uint16 hist_fails;           /**< Failed saves since power-up (retried) */

/* -- Logger clear (0xED param 0x14) -- */
extern Uint16 logclr_state;         /**< logclr_state_t */
extern Uint16 logclr_what;          /**< LOGCLR_xxx bits of the last request */
extern Uint16 logclr_pages_done;    /**< Ring pages erased so far */
extern Uint16 logclr_pages_total;   /**< Ring pages to erase */
extern Uint16 logclr_fails;         /**< Ring writes that failed (page left as it was) */

/* Public function prototypes ------------------------------------------------*/
/* -- Logger in RAM -- */
/**
 * @brief   Reset all logger data in RAM (summary, error table, trips, events).
 * @note    Step 8 loads the stored summary and error table after this.
 */
void logger_init(void);

/**
 * @brief   Update the logger. Call on every main loop pass; it works once per CpuTimer0 tick.
 * @param   in  Inputs filled by the caller.
 */
void logger_task(const logger_input_t *in);

/**
 * @brief   Error code of a table index.
 * @param   idx  0..LOG_ERR_COUNT-1.
 * @return  Code 1..33 (0 = bad index).
 */
Uint16 logger_err_code(Uint16 idx);

/**
 * @brief   Take the oldest finished error event from the queue.
 * @param   ev  Out: the event.
 * @return  1 = event returned, 0 = queue empty.
 */
Uint16 logger_event_get(log_event_t *ev);

/* -- Lifetime summary + error table store -- */
/**
 * @brief   Load the stored summary and error table, and the top-10 extremes, into the logger.
 *          Blocking (4 page reads + 3 x 1286 bytes for the top-10 record).
 * @note    Call once at start-up, after logger_init() and eep_scan_init().
 */
void logstore_load(void);

/**
 * @brief   Save when it is time (trip end, 10 / 60 min) and feed the save into the write queue.
 *          Call on every main loop pass, after logger_update().
 */
void logstore_task(void);

/**
 * @brief   Ask for a save at the next logstore_task() call (e.g. before a planned power-off).
 */
void logstore_request(void);

/* -- Trip ring + error event ring -- */
/**
 * @brief   Find the newest trip and event records. Start-up only, after eep_scan_init()
 *          (reads the sequence number of every slot, about 0.3 s).
 */
void history_init(void);

/**
 * @brief   Save a finished trip (log_trip_ready) and finished error events. Call on every main
 *          loop pass, after logger_update().
 */
void history_task(void);

/* -- Logger clear (0xED param 0x14) -- */
/**
 * @brief   Clear request from 0xED: byte 1 / 2 = LOGCLR_KEY1 / LOGCLR_KEY2, byte 3 = LOGCLR_xxx bits.
 *          Can be called from the CAN receive interrupt; the work is done by history_task().
 * @details Refused (state on 0x35 page 20) with a wrong key, no bit set, or contactors closed.
 *          Error table / summary: cleared in RAM, then saved to both record copies (no old copy
 *          is left to load). Rings: every page written blank (0xFF) through the write queue,
 *          ~1 s per 64 pages; the sequence numbers go on, so a power cut during the clear can
 *          only leave old records that sort before new ones. Active errors are not counted again.
 *          The BMS on-time is kept (event / error minute stamps keep counting up).
 */
void logclear_request(Uint16 key1, Uint16 key2, Uint16 what);

/**
 * @brief   Fill a 0x35 page 20 status frame if one is due (state change, every 1 s while running).
 * @param   d  Frame bytes 0..7: 20, state, what, pages done (LE), pages total (LE), fails (max 255).
 * @return  1 = frame filled, 0 = nothing to send.
 */
Uint16 logclear_fill(Uint16 *d);

#endif /* BMS_LOGGER_H_ */
