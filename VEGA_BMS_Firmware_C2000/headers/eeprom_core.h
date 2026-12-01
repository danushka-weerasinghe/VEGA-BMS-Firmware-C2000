/**
 * @file    eeprom_core.h
 * @brief   EEPROM core: access layer, bad-page map, ring logs, wear-level logs.
 * @details Parts (same order in eeprom_core.h and eeprom_core.c):
 *            1. Access layer (was eeprom_access.c/.h)
 *            2. First-boot scan + bad-page map (was eeprom_scan.c/.h)
 *            3. Ring logs (32/64-byte records) (was eeprom_ring.c/.h)
 *            4. Wear-level logs (16-byte records) (was eeprom_wl.c/.h)
 *
 *          --- Part 1: Access layer ---
 *          EEPROM access layer (M24M02): one queue for all writes, write time, status check,
 *          read-back verify and error counters.
 *          Every EEPROM write in the firmware goes through eep_write(). The writes are done one
 *          at a time by eep_task(): I2C write, wait for the write cycle (tW), read back, compare.
 *          A failed write is retried; the result is reported through an optional result flag.
 *
 *          Address: one 18-bit chip address 0x00000..0x3FFFF (A17..A0):
 *            A17 A16 = block (I2C 0x54..0x57), A15..A8 = page in block, A7..A0 = byte in page.
 *          Use EEP_ADDR() to build it from the old I2C address + 2 address bytes.
 *
 *          --- Part 2: First-boot scan + bad-page map ---
 *          One-time EEPROM page test (M24M02) and bad-page map for choosing good pages.
 *          Production rule: on a new board eep_bad_page_count must be 0 after the first boot.
 *          A new EEPROM has no bad bytes; any bad page points to a damaged chip or a soldering
 *          problem, so the board fails the end-of-line test.
 *          Map storage: chip pages 1016..1023. Each save writes 3 copies into the 3 highest good
 *          pages (all good: 1023, 1022, 1021; 1023 bad: 1022, 1021, 1020 ...). A copy that cannot
 *          be written marks its page bad and the next page down is used. Start-up reads all
 *          8 pages and combines every valid copy (a bad page never becomes good again).
 *          Record (little-endian): 0..1 magic 0x5CA1, 2..3 bad page count, 4..131 map
 *          (bit p % 8 of byte 4 + p / 8 = page p bad), 132..133 CRC-16 of bytes 0..131.
 *
 *          --- Part 3: Ring logs (32/64-byte records) ---
 *          EEPROM ring log of fixed-size records (32 or 64 bytes): the newest record goes into the
 *          next slot, the oldest is overwritten when the ring is full. Used for trips and error events.
 *          Record slot (little-endian):
 *            0..3          sequence number (1, 2, 3 ...; 0 and 0xFFFFFFFF = empty)
 *            4             ring tag
 *            5             payload length
 *            6..slot-3     payload (unused bytes 0xFF)
 *            slot-2..-1    CRC-16/CCITT-FALSE of bytes 0..slot-3
 *          Pages marked bad by the scan are skipped. Writes go through the access layer (queue,
 *          read-back verify, retries); one record = one queued write.
 *          Start-up reads only the 4-byte sequence number of every slot (fast), then checks the
 *          newest candidates completely.
 *
 *          --- Part 4: Wear-level logs (16-byte records) ---
 *          EEPROM wear levelling: each value is a ring log of records spread over several pages.
 *          Every save goes to the next 16-byte slot, so each slot is written only once per
 *          (pages x 16) saves. Each record has a sequence number and a CRC: at boot the newest
 *          valid record is used, a torn write (power loss) is ignored and the previous record
 *          stays valid. Pages marked bad by eeprom_scan are skipped. All writes go through the
 *          access layer (eeprom_access: queue, write time, read-back verify, retries).
 *
 *          Record slot (16 bytes, little-endian):
 *            0..3   sequence number (1, 2, 3 ...; 0 and 0xFFFFFFFF = empty)
 *            4      log tag
 *            5      payload length
 *            6..13  payload (unused bytes 0xFF)
 *            14..15 CRC-16 of bytes 0..13
 *
 *          Logs (block 0x56, chip pages 512..767):
 *            SOC     pages 512..519 (EEP_WL_SOC_FIRST), tag 1
 *            energy  pages 520..527 (EEP_WL_ENERGY_FIRST), tag 2
 * @author  Danushka Weerasinghe
 * @date    2026-11-18
 */

#ifndef EEPROM_CORE_H_
#define EEPROM_CORE_H_

/* Hardware includes ---------------------------------------------------------*/
#include "DSP28x_Project.h"         /* Uint8, Uint16, Uint32, int16, CpuTimer0, DELAY_US */

/* Public defines ------------------------------------------------------------*/
/* -- Access layer -- */
#define EEP_SIZE                    0x40000UL   /**< Chip size, bytes (2 Mbit) */
#define EEP_PAGE_BYTES              256U        /**< Page size, bytes; a write must stay in one page */
#define EEP_WRITE_MAX               64U         /**< Max bytes per queued write */
#define EEP_QUEUE_LEN               8U          /**< Queued writes */

/**
 * @brief   18-bit chip address from an I2C address (0x54..0x57) and the 2 address bytes.
 * @details Example: SOC main flag, I2C 0x55, address {0x02, 0x00} -> EEP_ADDR(0x55, 0x02, 0x00) = 0x10200.
 */
#define EEP_ADDR(i2c, addr_hi, addr_lo) \
    ((((Uint32)(i2c) - 0x54UL) << 16) | ((Uint32)((addr_hi) & 0xFFU) << 8) | (Uint32)((addr_lo) & 0xFFU))

/* -- First-boot scan + bad-page map -- */
#define EEP_PAGE_COUNT              1024U   /**< Pages in the chip: 4 blocks x 256 pages */
#define EEP_PAGE_SIZE               256U    /**< Bytes per page */
#define EEP_PAGE_NONE               0xFFFFU /**< eep_pick_page(): no good page in the list */
#define EEP_MAP_FIRST_PAGE          1016U   /**< Bad-page map area: chip pages 1016..1023 (block 0x57 pages 248..255) */
#define EEP_MAP_PAGES               8U      /**< Pages in the map area */
#define EEP_MAP_COPIES              3U      /**< Map copies saved: the 3 highest good pages of the area */

/** Chip page (0..1023) from block I2C address (0x54..0x57) and page in block (0..255) */
#define EEP_CHIP_PAGE(i2c_addr, page)   ((Uint16)((((i2c_addr) - 0x54U) << 8) | ((page) & 0xFFU)))
/** Block I2C address (0x54..0x57) of a chip page: top 2 bits = A17 A16 */
#define EEP_I2C_ADDR(chip_page)         ((Uint16)(0x54U + ((chip_page) >> 8)))
/** Page in block (0..255) of a chip page: first address byte, A15..A8 */
#define EEP_PAGE_IN_BLOCK(chip_page)    ((Uint8)((chip_page) & 0xFFU))

/* -- Ring logs (32/64-byte records) -- */
#define RING_SLOT_MAX               64U     /**< Largest slot size, bytes (= EEP_WRITE_MAX) */
#define RING_HEADER                 6U      /**< Bytes before the payload */
#define RING_NONE                   0xFFFFU /**< No slot */

/**
 * @brief   Initialiser for one ring.
 * @param   first  First chip page.
 * @param   pages  Number of pages.
 * @param   slot   Slot size: 32 or 64 bytes (divides 256).
 * @param   tag    Ring tag, unique per ring.
 */
#define RING_INIT(first, pages, slot, tag) \
    { (first), (pages), (slot), (tag), 0UL, RING_NONE, 0U, RING_NONE, EEP_OK, 0U, {0U} }

/* -- Wear-level logs (16-byte records) -- */
#define EEP_WL_AREA_FIRST           512U    /**< First chip page for logs: block 0x56 page 0x00 */
#define EEP_WL_AREA_LAST            767U    /**< Last chip page for logs: block 0x56 page 0xFF */
#define EEP_WL_SLOT_SIZE            16U     /**< Bytes per record slot (divides 256, multiple of 4) */
#define EEP_WL_SLOTS_PER_PAGE       (EEP_PAGE_SIZE / EEP_WL_SLOT_SIZE)  /**< 16 */
#define EEP_WL_PAYLOAD_MAX          8U      /**< Max payload per record, bytes */
#define EEP_WL_NONE                 0xFFFFU /**< No slot */

#define EEP_WL_SOC_FIRST            512U    /**< SOC log: first chip page (block 0x56 page 0) */
#define EEP_WL_SOC_PAGES            8U      /**< SOC log: pages (128 slots) */
#define EEP_WL_SOC_TAG              0x01U   /**< SOC log: tag */

#define EEP_WL_ENERGY_FIRST         520U    /**< Energy log: first chip page (block 0x56 page 8) */
#define EEP_WL_ENERGY_PAGES         8U      /**< Energy log: pages (128 slots) */
#define EEP_WL_ENERGY_TAG           0x02U   /**< Energy log: tag */

/**
 * @brief   Initialiser for one log. All its pages must lie in EEP_WL_AREA_FIRST..LAST.
 * @param   first  First chip page (see EEP_CHIP_PAGE()).
 * @param   count  Number of pages, at least 2 (one page = 16 slots).
 * @param   tag    Log tag, unique per log (1..254).
 * @param   len    Payload length, 1..EEP_WL_PAYLOAD_MAX bytes.
 */
#define EEP_WL_LOG(first, count, tag, len) \
    { (first), (count), (tag), (len), 0U, 0UL, EEP_WL_NONE, 0U, EEP_WL_NONE, EEP_OK, EEP_WL_OK, 0U, {0U}, {0U} }

/* Public enums --------------------------------------------------------------*/
/* -- Access layer -- */
/**
 * @brief   Result of an EEPROM call, and the value written to a result flag.
 */
typedef enum
{
    EEP_OK = 0,                     /**< Done (write: written and verified) */
    EEP_PENDING,                    /**< Write is queued or in progress */
    EEP_ERR_PARAM,                  /**< Bad address, length 0 or > EEP_WRITE_MAX, or crosses a page */
    EEP_ERR_QUEUE_FULL,             /**< Queue full, write not accepted */
    EEP_ERR_BUSY,                   /**< Read refused: a write cycle is running, try again later */
    EEP_ERR_I2C,                    /**< I2C transfer failed */
    EEP_ERR_VERIFY                  /**< Write failed after all retries (no ACK or read-back mismatch) */
} eep_result_t;

/* -- First-boot scan + bad-page map -- */
/**
 * @brief   Result of eep_scan_init().
 */
typedef enum
{
    EEP_SCAN_LOADED = 0,            /**< Normal boot: bad-page map loaded, no scan */
    EEP_SCAN_DONE_NOW,              /**< First boot: scan done now and map saved */
    EEP_SCAN_SAVE_FAILED            /**< Scan done, but no map copy could be saved (scan runs again next boot) */
} eep_scan_status_t;

/* -- Ring logs (32/64-byte records) -- */
/**
 * @brief   Result of a ring call.
 */
typedef enum
{
    RING_OK = 0,                    /**< Saved (written and verified) / queued */
    RING_PENDING,                   /**< Last save is still in the write queue */
    RING_BUSY,                      /**< Save refused: the previous save is not finished */
    RING_ERR                        /**< Not saved (all pages bad, queue full, or write failed) */
} ring_result_t;

/* -- Wear-level logs (16-byte records) -- */
/**
 * @brief   Result of a log call.
 */
typedef enum
{
    EEP_WL_OK = 0,                  /**< Saved (written and verified) / queued */
    EEP_WL_PENDING,                 /**< Last save is still in the write queue */
    EEP_WL_BUSY,                    /**< Save refused: the previous save of this log is not finished */
    EEP_WL_ERR_NO_SLOT,             /**< All pages of the log are bad */
    EEP_WL_ERR_WRITE                /**< Write failed (queue full, or failed after all retries) */
} eep_wl_result_t;

/* Public structs ------------------------------------------------------------*/
/* -- Access layer -- */
/**
 * @brief   Error counters since power-up (watch window, health counters on CAN).
 */
typedef struct
{
    Uint16 writes_ok;               /**< Writes written and verified */
    Uint16 writes_failed;           /**< Writes given up after all retries */
    Uint16 retries;                 /**< Write attempts repeated (NACK, I2C error or mismatch) */
    Uint16 verify_mismatch;         /**< Read-backs that did not match */
    Uint16 queue_full;              /**< eep_write() calls refused: queue full */
    Uint16 queue_max;               /**< Highest number of queued writes seen */
} eep_stats_t;

/* -- Ring logs (32/64-byte records) -- */
/**
 * @brief   One ring. Declare with RING_INIT(); the module fills the rest.
 */
typedef struct
{
    Uint16 first_page;              /**< First chip page */
    Uint16 pages;                   /**< Pages in the ring */
    Uint16 slot_size;               /**< Bytes per slot */
    Uint8  tag;                     /**< Tag stored in every record */
    Uint32 seq;                     /**< Highest sequence number used */
    Uint16 newest;                  /**< Slot of the newest valid record, RING_NONE = empty */
    Uint16 next;                    /**< Slot for the next save */
    Uint16 pending;                 /**< Slot of the save in the write queue, RING_NONE = none */
    volatile eep_result_t wr;       /**< Result flag of that write */
    Uint16 fails;                   /**< Failed saves since power-up */
    Uint8  rec[RING_SLOT_MAX];      /**< Record being saved */
} eep_ring_t;

/* -- Wear-level logs (16-byte records) -- */
/**
 * @brief   One wear-levelled value. Declare with EEP_WL_LOG(); the module fills the rest.
 */
typedef struct
{
    Uint16 first_page;              /**< First chip page of the log */
    Uint16 page_count;              /**< Pages in the log */
    Uint8  tag;                     /**< Log tag stored in each record */
    Uint16 len;                     /**< Payload length, bytes */
    Uint16 valid;                   /**< 1 = data[] holds the newest stored value */
    Uint32 seq;                     /**< Highest sequence number used */
    Uint16 slot;                    /**< Slot of the newest valid record, EEP_WL_NONE = none */
    Uint16 next;                    /**< Slot to try for the next save */
    Uint16 pending;                 /**< Slot of the save in the write queue, EEP_WL_NONE = none */
    volatile eep_result_t wr_result;/**< Result flag of that write (set by the access layer) */
    eep_wl_result_t last;           /**< Result of the last finished save */
    Uint16 fail_count;              /**< Failed saves since power-up */
    Uint8  data[EEP_WL_PAYLOAD_MAX];/**< Newest stored value */
    Uint8  rec[EEP_WL_SLOT_SIZE];   /**< Record being saved */
} eep_wl_log_t;

/* Extern declarations -------------------------------------------------------*/
/* -- Access layer -- */
extern eep_stats_t eep_stats;       /**< Error counters, see eep_stats_t */

/* -- First-boot scan + bad-page map -- */
extern eep_scan_status_t eep_scan_status;   /**< Result of eep_scan_init() */
extern Uint16 eep_bad_page_count;           /**< Pages marked bad (must be 0 on a new board) */
extern Uint16 eep_scan_skipped;             /**< Pages not tested because they hold data (0 on a new chip) */
extern Uint16 eep_bad_in_use;               /**< Pages marked bad since power-up because a normal save failed */

/* Public function prototypes ------------------------------------------------*/
/* -- Access layer -- */
/**
 * @brief   Queue a write. Non-blocking: the data is copied, eep_task() writes it later.
 * @param   addr    18-bit chip address (see EEP_ADDR()).
 * @param   data    Bytes to write (masked to 8 bits: on C28x a Uint8 is 16 bits wide).
 * @param   n       Number of bytes, 1..EEP_WRITE_MAX; addr..addr+n-1 must be in one 256-byte page.
 * @param   result  Optional (NULL = not used): set to EEP_PENDING now, then EEP_OK or
 *                  EEP_ERR_VERIFY when the write is finished. Must stay valid until then.
 * @return  EEP_PENDING = queued; EEP_ERR_PARAM or EEP_ERR_QUEUE_FULL = not queued.
 * @note    Writes are done in the order they were queued.
 */
eep_result_t eep_write(Uint32 addr, const Uint8 *data, Uint16 n, volatile eep_result_t *result);

/**
 * @brief   Read bytes now. Blocking for the I2C transfer only (about 40 us per byte).
 * @param   addr  18-bit chip address.
 * @param   buf   Destination, n bytes (masked to 8 bits).
 * @param   n     Number of bytes, 1..256; may cross pages inside one block.
 * @return  EEP_OK, EEP_ERR_PARAM, EEP_ERR_BUSY (a write cycle is running) or EEP_ERR_I2C.
 * @note    Data that is still in the queue is not seen yet: wait for its result flag first.
 */
eep_result_t eep_read(Uint32 addr, Uint8 *buf, Uint16 n);

/**
 * @brief   Write now and verify. Blocking, about 10 ms. Only for start-up, before eep_task() runs.
 * @param   addr  18-bit chip address.
 * @param   data  Bytes to write.
 * @param   n     Number of bytes, 1..EEP_PAGE_BYTES (a whole page is allowed), in one page.
 * @return  EEP_OK, EEP_ERR_PARAM, EEP_ERR_BUSY (queue not empty) or EEP_ERR_VERIFY.
 */
eep_result_t eep_write_now(Uint32 addr, const Uint8 *data, Uint16 n);

/**
 * @brief   Run the write queue. Call on every main loop pass (it returns at once when there is
 *          nothing to do).
 * @details One write at a time: I2C write, then wait until CpuTimer0 has moved at least
 *          EEP_WAIT_TICKS (50 to 100 ms, more than tW = 10 ms), then read back and compare.
 *          No ACK, I2C error or mismatch: try again, up to EEP_RETRIES times.
 */
void eep_task(void);

/**
 * @brief   Free places in the write queue (for modules that queue several writes).
 * @return  0..EEP_QUEUE_LEN.
 */
Uint16 eep_queue_free(void);

/**
 * @brief   Check if all queued writes are finished.
 * @return  1 = queue empty and no write in progress, 0 = busy.
 */
Uint16 eep_idle(void);

/* -- First-boot scan + bad-page map -- */
/**
 * @brief   Load the bad-page map, or scan the whole EEPROM once if there is no map yet.
 * @details Normal boot: reads the map copies (chip pages 1016..1023, CRC-16) and combines the
 *          valid ones, about 50 ms; a missing or old copy of the 3 is written again.
 *          First boot (no valid copy: new or replaced chip): every **blank** page
 *          (all 0xFF) is tested with 0x55/0xAA, 0xAA/0x55 and 0xFF through eep_write_now()
 *          (write + read-back); a page is marked bad if a test fails or needs a retry. Tested
 *          pages are left blank, also a page that failed. Pages that are not blank hold data and
 *          are **not touched** (counted in eep_scan_skipped), so stored data is never erased.
 *          Then the map is saved (3 copies).
 *          About 2..3 minutes on a new chip, blocking.
 * @note    Call once at start-up after I2CA_Init() and the CpuTimer0 start, before the first
 *          other EEPROM access (before config_init()). The EEPROM write queue must be empty.
 */
void eep_scan_init(void);

/**
 * @brief   Check one page in the bad-page map.
 * @param   chip_page  Chip page, 0..1023 (see EEP_CHIP_PAGE()).
 * @return  1 = bad (or chip_page out of range), 0 = good.
 */
Uint16 eep_page_is_bad(Uint16 chip_page);

/**
 * @brief   Lock one page while the field check tests it: eep_page_is_bad() returns 1 for it, so
 *          the logs (wear-level, rings) do not write into it.
 * @param   chip_page  Page to lock, EEP_PAGE_NONE = unlock.
 */
void eep_page_lock(Uint16 chip_page);

/**
 * @brief   Mark one page bad in the map (RAM only; save with eep_map_save()).
 * @details Also called by the wear-level logs and rings when a save fails after all retries
 *          (counted in eep_bad_in_use), so a page that fails in use is not used again.
 * @param   chip_page  Chip page, 0..1023.
 * @return  1 = newly marked, 0 = already bad or out of range.
 */
Uint16 eep_page_mark_bad(Uint16 chip_page);

/**
 * @brief   Clear the bad bit of one page (RAM only; save with eep_map_save()). Used by the
 *          field check re-test when a bad page passed all test rounds.
 * @param   chip_page  Chip page, 0..1023.
 * @return  1 = cleared, 0 = was not bad or out of range.
 */
Uint16 eep_page_mark_good(Uint16 chip_page);

/**
 * @brief   Check if the RAM map changed since the last save (a page was marked bad or good).
 * @return  1 = eep_map_save() needed.
 * @note    fhc_task() saves it while the contactors are open (the save blocks about 50 ms).
 *          Until then the RAM map is already used, so no log writes into the page.
 */
Uint16 eep_map_save_pending(void);

/**
 * @brief   Save the bad-page map: 3 copies into the 3 highest good pages of 1016..1023.
 *          A page whose copy cannot be written is marked bad and the next page down is used
 *          (all copies are then written again with that page in the map). Blocking, about 50 ms.
 * @return  1 = at least one copy saved, 0 = none saved or the write queue was not empty.
 */
Uint16 eep_map_save(void);

/**
 * @brief   Choose the first good page from a list of candidate pages.
 * @param   list  Candidate chip pages, preferred page first.
 * @param   n     Number of entries in list.
 * @return  First good chip page, or EEP_PAGE_NONE if all are bad.
 * @note    The result must be the same at every boot, so the list must not change between
 *          firmware versions without moving the stored data.
 */
Uint16 eep_pick_page(const Uint16 *list, Uint16 n);

/**
 * @brief   CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF), same as the calibration record.
 * @param   d  Data bytes (masked to 8 bits: on C28x a Uint8 is 16 bits wide).
 * @param   n  Number of bytes.
 * @return  CRC.
 */
Uint16 eep_crc16(const Uint8 *d, Uint16 n);

/* -- Ring logs (32/64-byte records) -- */
/**
 * @brief   Find the newest valid record. Start-up only (after eep_scan_init()).
 * @param   r  Ring.
 */
void ring_init(eep_ring_t *r);

/**
 * @brief   Save a record: queue it in the next slot. Non-blocking, main loop only.
 * @param   r        Ring.
 * @param   payload  Data (copied).
 * @param   len      Bytes, 1..slot_size - 8.
 * @return  RING_OK = queued; RING_BUSY = previous save not finished; RING_ERR = not saved.
 */
ring_result_t ring_save(eep_ring_t *r, const Uint8 *payload, Uint16 len);

/**
 * @brief   Check the save started by ring_save().
 * @param   r  Ring.
 * @return  RING_PENDING, RING_OK (saved and verified) or RING_ERR (failed); RING_OK when no save runs.
 */
ring_result_t ring_poll(eep_ring_t *r);

/**
 * @brief   Read a stored record by age. Blocking (one slot read).
 * @param   r        Ring.
 * @param   age      0 = newest, 1 = the one before, ...
 * @param   payload  Out: payload.
 * @param   max      Size of payload.
 * @return  Payload length, 0 = no valid record at that age (empty, torn or older than the ring).
 */
Uint16 ring_read(eep_ring_t *r, Uint16 age, Uint8 *payload, Uint16 max);

/**
 * @brief   Number of slots on good pages (most records the ring can hold).
 * @param   r  Ring.
 * @return  Slots.
 */
Uint16 ring_capacity(const eep_ring_t *r);

/* -- Wear-level logs (16-byte records) -- */
/**
 * @brief   Find the newest valid record of a log. Call once at start-up, after eep_scan_init().
 * @param   log  Log declared with EEP_WL_LOG().
 * @note    Reads every good page of the log (about 10 ms per page at 250 kHz I2C).
 */
void eep_wl_init(eep_wl_log_t *log);

/**
 * @brief   Get the newest stored value.
 * @param   log   Log after eep_wl_init().
 * @param   data  Destination, log->len bytes.
 * @return  1 = value copied, 0 = log is empty (first use): data unchanged.
 */
Uint16 eep_wl_read(const eep_wl_log_t *log, Uint8 *data);

/**
 * @brief   Save a value: queue the next record. Non-blocking.
 * @param   log   Log after eep_wl_init().
 * @param   data  Value, log->len bytes (copied).
 * @return  EEP_WL_OK = queued (check with eep_wl_poll()); EEP_WL_BUSY = previous save of this
 *          log not finished; EEP_WL_ERR_NO_SLOT / EEP_WL_ERR_WRITE = not saved.
 * @note    Main loop only.
 */
eep_wl_result_t eep_wl_save(eep_wl_log_t *log, const Uint8 *data);

/**
 * @brief   Check the save started by eep_wl_save().
 * @param   log  Log.
 * @return  EEP_WL_PENDING = still in the queue; EEP_WL_OK = saved and verified (log->data
 *          updated); EEP_WL_ERR_WRITE = failed (the next save uses the next page).
 *          Without a save in progress: the result of the last finished save.
 */
eep_wl_result_t eep_wl_poll(eep_wl_log_t *log);

/**
 * @brief   Save a value now and verify. Blocking, about 10 ms. Start-up only (e.g. migration).
 * @param   log   Log after eep_wl_init().
 * @param   data  Value, log->len bytes.
 * @return  EEP_WL_OK, EEP_WL_ERR_NO_SLOT or EEP_WL_ERR_WRITE.
 */
eep_wl_result_t eep_wl_write_now(eep_wl_log_t *log, const Uint8 *data);

#endif /* EEPROM_CORE_H_ */
