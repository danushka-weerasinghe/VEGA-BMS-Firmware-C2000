/**
 * @file    eeprom_service.h
 * @brief   EEPROM services on CAN request (0xED -> 0x35): logger pages, dump, field check.
 * @details Parts (same order in eeprom_service.h and eeprom_service.c):
 *            1. Logger pages 7..13 (was bms_logger_can.c/.h)
 *            2. EEPROM dump, pages 14/15 (was eeprom_dump.c/.h)
 *            3. Field health check, pages 16/17 (was eeprom_fieldcheck.c/.h)
 *
 *          --- Part 1: Logger pages 7..13 ---
 *          Sends the logger data on CAN 0x35 pages 7..13 after a request on 0xED (index 0x10),
 *          one frame per 100 ms CAN task pass (layout = VEGA BATTERY DBC.dbc, eepromData).
 *          Request (0xED): byte 0 = 0x10, byte 1 = page:
 *            7..12  that page (1 frame)
 *            13     error page for all 27 codes (27 frames)
 *            0xFF   pages 7..12 + all error codes (33 frames, about 3.7 s)
 *          A new request replaces a running one.
 *
 *          Page  bytes 1..7 (little-endian)
 *            7   max temp (int8 degC), probe, min temp (int8), probe, max delta T (degC)
 *            8   max cell mV (2), cell, min cell mV (2), cell
 *            9   max delta mV (2), max discharge A x 100 (2), max charge A x 100 (2)
 *            10  chiller ON minutes (3), chiller cycles (2)
 *            11  BMS ON minutes (4), trip count (2)
 *            12  last odo km (4)
 *            13  error code, count (2), active s (4)
 *          Not recorded yet (no data since production): max temp = -128, min temp = 127,
 *          min cell = 32767 mV.
 *
 *          --- Part 2: EEPROM dump, pages 14/15 ---
 *          EEPROM dump on CAN 0x35 (mux pages 14 and 15) after a request on 0xED (index 0x11).
 *          Reads the EEPROM and sends the raw bytes, so a PC tool can save a copy of the chip.
 *          Request (0xED): byte 0 = 0x11, byte 1 = mode:
 *            0  stop a running dump
 *            1  used areas (219 pages: config, SOC/energy logs, logger, trips, events, check results, trip profiles, top-10, scan map)
 *            2  whole chip (1024 pages)
 *            3  page range: bytes 2..3 = first chip page (LE, 0..1023), byte 4 = page count
 *               (0 = 1), e.g. to read one page again
 *          A dump runs only while the contactors are open; it stops if they close.
 *          A new request replaces a running dump. The dump only reads, never writes.
 *
 *          Page 14, data (4 EEPROM bytes per frame, 64 frames per EEPROM page):
 *            byte 1..2  chip page 0..1023 (LE)
 *            byte 3     offset in the page / 4 (0..63)
 *            byte 4..7  EEPROM bytes at offset*4 .. offset*4+3
 *          Page 15, status (sent at the start, at the end and on errors):
 *            byte 1     state, see dump_state_t
 *            byte 2..3  chip page (current page; for DUMP_ST_READ_ERR the page with the error)
 *            byte 4..5  pages sent
 *            byte 6..7  pages in this dump
 *
 *          Speed: DUMP_FRAMES_PER_PASS frames on each 100 ms CAN pass that sends no other 0x35
 *          frame (9 passes per second). 16 frames -> about 144 frames/s:
 *          used areas about 90 s, whole chip about 7.6 min.
 *
 *          --- Part 3: Field health check, pages 16/17 ---
 *          EEPROM field health check on a CAN request (0xED index 0x12): tests the blank pages
 *          for new bad pages and checks the CRC of every stored record, in the background,
 *          while the contactors are open. Results on CAN 0x35 pages 16/17 and in a small
 *          result log in the EEPROM (last 16 checks).
 *          What it does, page by page (0..1023):
 *            - blank page (all 0xFF): lock it (the logs skip it), write 0x55/0xAA, 0xAA/0x55 and
 *              0xFF with read-back (same test as the first-boot scan), unlock. A page that fails
 *              or needs a retry is marked bad and the map is saved at the end.
 *            - page with data: only read, never written. Records with a CRC are checked:
 *              config A/B, SOC/energy log slots, logger summary A/B, trip / event / check-result
 *              slots, bad-page map. A record with a wrong CRC is counted as corrupt (a record
 *              torn by a power loss during its save also counts).
 *            - pages already bad: skipped.
 *          Power loss during a page test: a marker (chip page 934..936) holds the page under test;
 *          fhc_init() at the next start-up writes that page back to 0xFF.
 *
 *          Request (0xED): byte 0 = 0x12, byte 1 = command:
 *            1  start (refused while the contactors are closed or a check is running)
 *            0  stop
 *            2  send the status frame now (page 16)
 *            3  send a stored result (page 17), byte 2 = age (0 = newest .. 15)
 *            4  re-test the bad pages (refused while the contactors are closed or a check runs)
 *
 *          Re-test (command 4): every page in the bad-page map is tested again with
 *          3 rounds of 0x55/0xAA, 0xAA/0x55, 0xFF (marker as above). A page that passes all
 *          rounds without a single retry is cleared from the map (good again); any failure or
 *          retry keeps it bad. A bad page holds no data any log uses, so it can be written
 *          (records left in a page that was marked bad in use are lost). The map is saved at
 *          the end. About 2 s per bad page. Status on page 18, result in the result log
 *          (type 1, page 17 byte 1 bit 7).
 *
 *          Bad pages found in normal use: when a wear-level log or ring save fails after all
 *          retries, its page is marked bad at once (eeprom_core); fhc_task() saves the map
 *          while the contactors are open and no check runs.
 *
 *          0x35 page 16, status (at start, every 1 s while running, at the end, on request):
 *            byte 1  state (fhc_state_t)
 *            byte 2  progress, %
 *            byte 3  new bad pages found by this check (max 255)
 *            byte 4..5 bad pages in the map (total)
 *            byte 6  corrupt records (max 255)
 *            byte 7  pages that could not be read (max 255)
 *          0x35 page 17, stored result:
 *            byte 1  bits 0..6 age, bit 7 = 1 re-test result (0xFF = no result stored at that age)
 *            byte 2..4 odo at the check, km (24 bit)
 *            byte 5  check: new bad pages      / re-test: recovered pages
 *            byte 6  total bad pages after it
 *            byte 7  check: corrupt records    / re-test: pages still bad   (each max 255)
 *          0x35 page 18, re-test status (at start, every 1 s while running, at the end, on request):
 *            byte 1  state (fhc_state_t)
 *            byte 2  progress, %
 *            byte 3..4 bad pages tested so far
 *            byte 5  recovered (max 255)
 *            byte 6..7 bad pages in the map (total)
 *
 *          Time: one EEPROM step per 50 ms tick (FHC_STEPS_PER_TICK): about 0.75 s per blank page,
 *          0.05 s per data page: about 11 min for a chip with 850 blank pages.
 * @author  Danushka Weerasinghe
 * @date    2026-11-18
 */

#ifndef EEPROM_SERVICE_H_
#define EEPROM_SERVICE_H_

/* Hardware includes ---------------------------------------------------------*/
#include "DSP28x_Project.h"         /* Uint8, Uint16, Uint32, int16, CpuTimer0, DELAY_US */

/* Public defines ------------------------------------------------------------*/
/* -- Logger pages 7..13 -- */
#define LOGCAN_PAGE_FIRST           7U      /**< First logger page on 0x35 */
#define LOGCAN_PAGE_ERRORS          13U     /**< Error page (one frame per error code) */
#define LOGCAN_REQ_ALL              0xFFU   /**< Request byte: all logger pages */

/* -- EEPROM dump, pages 14/15 -- */
#define DUMP_PAGE_DATA              14U     /**< 0x35 mux page: dump data */
#define DUMP_PAGE_STATUS            15U     /**< 0x35 mux page: dump status */
#define DUMP_FRAMES_PER_PASS        16U     /**< Frames per CAN pass (16 x 4 bytes = one 64-byte read) */

#define DUMP_MODE_STOP              0U      /**< Request: stop */
#define DUMP_MODE_USED              1U      /**< Request: used areas */
#define DUMP_MODE_ALL               2U      /**< Request: whole chip */
#define DUMP_MODE_RANGE             3U      /**< Request: page range */

/* -- Field health check, pages 16/17 -- */
#define FHC_PAGE_STATUS             16U     /**< 0x35 mux page: check status */
#define FHC_PAGE_RESULT             17U     /**< 0x35 mux page: stored result */
#define FHC_PAGE_RETEST             18U     /**< 0x35 mux page: re-test status */
#define FHC_STEPS_PER_TICK          1U      /**< EEPROM steps per 50 ms tick (each blocks about 12 ms) */

#define FHC_CMD_STOP                0U      /**< Request: stop */
#define FHC_CMD_START               1U      /**< Request: start */
#define FHC_CMD_STATUS              2U      /**< Request: send status */
#define FHC_CMD_RESULT              3U      /**< Request: send a stored result, arg = age */
#define FHC_CMD_RETEST              4U      /**< Request: re-test the bad pages */

#define FHC_MODE_CHECK              0U      /**< fhc_mode: field check */
#define FHC_MODE_RETEST             1U      /**< fhc_mode: re-test of the bad pages */

#define FHC_RING_FIRST_PAGE         932U    /**< Result log: block 0x57 pages 164..165 */
#define FHC_RING_PAGES              2U      /**< Result log pages (16 records of 32 bytes) */

/* Public enums --------------------------------------------------------------*/
/* -- EEPROM dump, pages 14/15 -- */
/**
 * @brief   Dump state (page 15 byte 1).
 */
typedef enum
{
    DUMP_ST_IDLE = 0,               /**< No dump since power-up */
    DUMP_ST_RUNNING,                /**< Dump started (first status frame) */
    DUMP_ST_DONE,                   /**< All pages sent */
    DUMP_ST_REFUSED,                /**< Not started: contactors closed or bad request */
    DUMP_ST_STOPPED,                /**< Stopped by a request (mode 0) */
    DUMP_ST_ABORTED,                /**< Stopped: contactors closed during the dump */
    DUMP_ST_READ_ERR                /**< One 64-byte part could not be read (skipped), dump goes on */
} dump_state_t;

/* -- Field health check, pages 16/17 -- */
/**
 * @brief   Check state (page 16 byte 1).
 */
typedef enum
{
    FHC_ST_IDLE = 0,                /**< No check since power-up */
    FHC_ST_RUNNING,                 /**< Check running */
    FHC_ST_DONE,                    /**< Finished, result saved */
    FHC_ST_REFUSED,                 /**< Not started: contactors closed */
    FHC_ST_STOPPED,                 /**< Stopped by a request */
    FHC_ST_ABORTED,                 /**< Stopped: contactors closed during the check */
    FHC_ST_SAVE_FAILED              /**< Finished, but the map or the result could not be saved */
} fhc_state_t;

/* Extern declarations -------------------------------------------------------*/
/* -- Logger pages 7..13 -- */
extern Uint16 logcan_frames_sent;   /**< Logger frames sent since power-up */

/* -- EEPROM dump, pages 14/15 -- */
extern Uint16 dump_state;           /**< Last dump_state_t */
extern Uint16 dump_pages_sent;      /**< Pages sent in the running / last dump */
extern Uint16 dump_pages_total;     /**< Pages in the running / last dump */
extern Uint16 dump_read_errors;     /**< 64-byte parts skipped since power-up (I2C error) */

/* -- Field health check, pages 16/17 -- */
extern Uint16 fhc_state;            /**< fhc_state_t */
extern Uint16 fhc_page;             /**< Page being checked */
extern Uint16 fhc_tested;           /**< Blank pages tested in this check */
extern Uint16 fhc_data_pages;       /**< Pages with data read in this check */
extern Uint16 fhc_new_bad;          /**< New bad pages found in this check */
extern Uint16 fhc_records;          /**< Records checked */
extern Uint16 fhc_corrupt;          /**< Records with a wrong CRC */
extern Uint16 fhc_read_errors;      /**< Pages that could not be read */
extern Uint16 fhc_repaired;         /**< 1 = start-up wrote back a page left by a power loss during a test */
extern Uint16 fhc_mode;             /**< FHC_MODE_CHECK or FHC_MODE_RETEST (running / last run) */
extern Uint16 fhc_recovered;        /**< Re-test: bad pages that passed all rounds (now good) */
extern Uint16 fhc_still_bad;        /**< Re-test: bad pages that failed again */

/* Public function prototypes ------------------------------------------------*/
/* -- Logger pages 7..13 -- */
/**
 * @brief   Request logger pages. Can be called from the CAN receive interrupt.
 * @param   page  7..13 or LOGCAN_REQ_ALL; other values are ignored.
 */
void logcan_request(Uint16 page);

/**
 * @brief   Fill the next logger frame if a request is running. Call from the CAN task on the
 *          passes that do not send a normal 0x35 page.
 * @param   d  Out: sendData[0..7] of the 0x35 mailbox (one byte per element).
 * @return  1 = frame filled, send it now; 0 = nothing to send.
 */
Uint16 logcan_fill(Uint16 *d);

/* -- EEPROM dump, pages 14/15 -- */
/**
 * @brief   Request a dump. Can be called from the CAN receive interrupt.
 * @param   mode   DUMP_MODE_xxx.
 * @param   first  First chip page (DUMP_MODE_RANGE only).
 * @param   count  Page count, 0 = 1 (DUMP_MODE_RANGE only).
 */
void dump_request(Uint16 mode, Uint16 first, Uint16 count);

/**
 * @brief   Fill the next dump frame. Call from the CAN task, up to DUMP_FRAMES_PER_PASS times on a
 *          pass that sends no other 0x35 frame, each time after the mailbox has sent the last frame.
 * @param   d        Out: sendData[0..7] of the 0x35 mailbox (one byte per element).
 * @param   allowed  1 = contactors open (dump may run), 0 = closed.
 * @return  1 = frame filled, send it now; 0 = nothing to send now (stop this pass).
 */
Uint16 dump_fill(Uint16 *d, Uint16 allowed);

/* -- Field health check, pages 16/17 -- */
/**
 * @brief   Start-up: repair a page left by a power loss during a test, find the result log.
 * @note    Call right after eep_scan_init(), before the other EEPROM modules read their pages.
 */
void fhc_init(void);

/**
 * @brief   Request (from parse_config_update_cmd). Can be called from the CAN receive interrupt.
 * @param   cmd  FHC_CMD_xxx.
 * @param   arg  Age for FHC_CMD_RESULT.
 */
void fhc_request(Uint16 cmd, Uint16 arg);

/**
 * @brief   Run the check / re-test: at most FHC_STEPS_PER_TICK EEPROM steps per 50 ms tick.
 *          Also saves the bad-page map after a page was marked bad in normal use (contactors
 *          open, no check running; blocks about 50 ms once). Main loop.
 * @param   allowed  1 = contactors open; 0 = closed (a running check stops).
 */
void fhc_task(Uint16 allowed);

/**
 * @brief   Fill a page 16/17 frame if one is due. CAN task, passes without another 0x35 frame.
 * @param   d  Out: sendData[0..7] of the 0x35 mailbox.
 * @return  1 = frame filled, send it; 0 = nothing to send.
 */
Uint16 fhc_fill(Uint16 *d);

#endif /* EEPROM_SERVICE_H_ */
