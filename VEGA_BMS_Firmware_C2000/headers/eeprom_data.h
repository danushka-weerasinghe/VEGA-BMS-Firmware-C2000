/**
 * @file    eeprom_data.h
 * @brief   EEPROM data records: config record, SOC log, energy log, health bytes.
 * @details Parts (same order in eeprom_data.h and eeprom_data.c):
 *            1. Config record (A/B copies) (was eeprom_config_rec.c/.h)
 *            2. SOC log (was eeprom_soc.c/.h)
 *            3. Charged energy log (was eeprom_energy.c/.h)
 *            4. EEPROM health bytes (0x35 page 6) (was eeprom_health.c/.h)
 *
 *          --- Part 1: Config record (A/B copies) ---
 *          Config record in EEPROM: all config values in one record with CRC, stored twice
 *          (copy A and copy B on different pages), the newer valid copy is used.
 *          Record (30 bytes, little-endian), copy A at 0x00300 (block 0x54 page 3),
 *          copy B at 0x00400 (block 0x54 page 4):
 *            0..1   record id + version (CFG_REC_ID)
 *            2..3   save counter (+1 on every save, the higher one is newer)
 *            4..7   nominal capacity, Ah
 *            8..11  charge current limit, A x 100 (negative)
 *            12..15 discharge current limit, A x 100
 *            16..19 short-circuit current limit, A x 100
 *            20..23 pack year, pack month, pack serial (2 bytes)
 *            24..27 FW update year, month, day, 0
 *            28..29 CRC-16/CCITT-FALSE of bytes 0..27
 *          A save writes the older copy first, then the other one, so a power loss always
 *          leaves one complete copy. This module only stores the values; range checks and
 *          defaults stay in eprom_config.c.
 *
 *          --- Part 2: SOC log ---
 *          SOC storage in the EEPROM SOC wear-level log (block 0x56 pages 0..7, 128 slots).
 *          Stored value: SOC % x 100 as Uint16, little-endian (0..10000). One save = one 16-byte
 *          record in the next slot (sequence number + CRC), written and verified by the access
 *          layer. Replaces the old fixed SOC address (block 0x55 page 2, main + backup + flags),
 *          which is read once for the migration and never written again.
 *
 *          --- Part 3: Charged energy log ---
 *          Charged energy storage in the EEPROM energy wear-level log (block 0x56 pages 8..15, 128 slots).
 *          Stored value: charged_energy_acc in Wh, Uint32 little-endian. One save = one 16-byte
 *          record in the next slot (sequence number + CRC), written and verified by the access
 *          layer. Replaces the old fixed addresses (0x014C main, 0x0150 backup), which are read
 *          once for the migration and never written again.
 *
 *          --- Part 4: EEPROM health bytes (0x35 page 6) ---
 *          EEPROM health bytes for CAN: 0x35 page 6, bytes 3..7 (next to the pump / chiller fault).
 *          Byte 3  flags:
 *            bit 0..1  scan status      (eep_scan_status: 0 map loaded, 1 scanned this boot, 2 map save failed)
 *            bit 2..4  config status    (cfg_rec_status: 0 OK, 1 repaired, 2 empty / migrated, 4 repair failed)
 *            bit 5     a write failed since power-up      (eep_stats.writes_failed > 0)
 *            bit 6     write queue was full since power-up (eep_stats.queue_full > 0)
 *            bit 7     a write needed a retry since power-up (eep_stats.retries > 0, early wear warning)
 *          Byte 4..5 bad pages (eep_bad_page_count), little-endian
 *          Byte 6..7 failed writes since power-up (eep_stats.writes_failed), little-endian
 * @author  Danushka Weerasinghe
 * @date    2026-11-18
 */

#ifndef EEPROM_DATA_H_
#define EEPROM_DATA_H_

/* System includes -----------------------------------------------------------*/
#include <stdint.h>

/* Hardware includes ---------------------------------------------------------*/
#include "DSP28x_Project.h"         /* Uint8, Uint16, Uint32, int16, CpuTimer0, DELAY_US */

/* Own includes --------------------------------------------------------------*/
#include "eeprom_core.h"            /* access layer, bad-page map, rings, wear-level logs */

/* Public defines ------------------------------------------------------------*/
/* -- EEPROM health bytes (0x35 page 6) -- */
#define EEP_HEALTH_BYTES            5U      /**< Bytes written by eep_health_fill() */

#define EEP_HF_WRITE_FAILED         0x20U   /**< Flags bit 5: a write failed since power-up */
#define EEP_HF_QUEUE_FULL           0x40U   /**< Flags bit 6: write queue was full since power-up */
#define EEP_HF_RETRY                0x80U   /**< Flags bit 7: a write needed a retry since power-up */

/* Public enums --------------------------------------------------------------*/
/* -- Config record (A/B copies) -- */
/**
 * @brief   Result of a config record call.
 */
typedef enum
{
    CFG_OK = 0,                     /**< Loaded (both copies valid and equal) / save queued or done */
    CFG_REPAIRED,                   /**< Loaded; one copy was missing, corrupt or older and has been rewritten */
    CFG_EMPTY,                      /**< No valid copy (first boot with this firmware, or both corrupt) */
    CFG_ERR_BUSY,                   /**< Save not started: EEPROM write queue not empty, try again later */
    CFG_ERR_WRITE                   /**< Save or repair failed */
} cfg_result_t;

/* Public structs ------------------------------------------------------------*/
/* -- Config record (A/B copies) -- */
/**
 * @brief   All config values (same units as the RAM variables in eprom_config.c).
 */
typedef struct
{
    Uint32  nominal_capacity;       /**< Ah */
    int32_t charge_limit;           /**< A x 100, negative (CHARGE_CURRENT_THRESHOLD) */
    int32_t discharge_limit;        /**< A x 100 (DISCHARGE_CURRENT_THRESHOLD) */
    int32_t sc_limit;               /**< A x 100 (SC_CURRENT_THRESHOLD) */
    Uint8   pack_year;              /**< Hex as written, 0x20..0x50; 0x00 = not programmed */
    Uint8   pack_month;             /**< Hex as written, 0x01..0x12 */
    Uint16  pack_serial;            /**< Pack serial number */
    Uint8   fw_year;                /**< FW update year, hex as written */
    Uint8   fw_month;               /**< FW update month */
    Uint8   fw_day;                 /**< FW update day */
} cfg_values_t;

/* Extern declarations -------------------------------------------------------*/
/* -- Config record (A/B copies) -- */
extern cfg_result_t cfg_rec_status;     /**< Result of cfg_load() at start-up (watch window, CAN) */
extern Uint16 cfg_rec_seq;              /**< Save counter of the record in use */

/* Public function prototypes ------------------------------------------------*/
/* -- Config record (A/B copies) -- */
/**
 * @brief   Load the config record at start-up. Blocking (repair write about 10 ms).
 * @param   out  Filled with the values of the newer valid copy (unchanged if CFG_EMPTY).
 * @return  CFG_OK, CFG_REPAIRED or CFG_EMPTY (also stored in cfg_rec_status).
 * @note    Call before the main loop (uses eep_write_now() for a repair).
 */
cfg_result_t cfg_load(cfg_values_t *out);

/**
 * @brief   Save the config record: queue copy (older first) and the other copy. Non-blocking.
 * @param   v  Values to save.
 * @return  CFG_OK = both writes queued; CFG_ERR_BUSY = write queue not empty, nothing queued.
 * @note    Main loop only. Watch eep_stats for the write result.
 */
cfg_result_t cfg_save(const cfg_values_t *v);

/**
 * @brief   Save the config record now, both copies. Blocking, about 20 ms. Start-up only.
 * @param   v  Values to save.
 * @return  CFG_OK or CFG_ERR_WRITE.
 */
cfg_result_t cfg_save_now(const cfg_values_t *v);

/* -- SOC log -- */
/**
 * @brief   Find the newest SOC record. Call once at start-up, after eep_scan_init().
 * @param   soc  Out: stored SOC in %, only written when found.
 * @return  1 = SOC found in the log, 0 = log empty (first boot with this firmware).
 */
Uint16 soc_eep_load(float *soc);

/**
 * @brief   First boot with this firmware: store the SOC read from the old address. Blocking.
 * @param   soc  SOC in %.
 * @return  EEP_WL_OK or an error.
 */
eep_wl_result_t soc_eep_migrate(float soc);

/**
 * @brief   Start an SOC save (queue the next record). Non-blocking, main loop only.
 * @param   soc  SOC in % (limited to 0..100).
 * @return  EEP_WL_OK = queued; EEP_WL_BUSY = the previous save is not finished; other = not saved.
 */
eep_wl_result_t soc_eep_save(float soc);

/**
 * @brief   Result of the last SOC save.
 * @return  EEP_WL_PENDING = still writing, EEP_WL_OK = saved and verified, other = failed.
 */
eep_wl_result_t soc_eep_poll(void);

/**
 * @brief   SOC log counters for the watch window.
 * @return  Failed SOC saves since power-up.
 */
Uint16 soc_eep_fail_count(void);

/* -- Charged energy log -- */
/**
 * @brief   Find the newest energy record. Call once at start-up, after eep_scan_init().
 * @param   wh  Out: stored charged energy in Wh, only written when found.
 * @return  1 = found in the log, 0 = log empty (first boot with this firmware).
 */
Uint16 energy_eep_load(Uint32 *wh);

/**
 * @brief   First boot with this firmware: store the energy read from the old addresses. Blocking.
 * @param   wh  Charged energy in Wh.
 * @return  EEP_WL_OK or an error.
 */
eep_wl_result_t energy_eep_migrate(Uint32 wh);

/**
 * @brief   Start an energy save (queue the next record). Non-blocking, main loop only.
 * @param   wh  Charged energy in Wh.
 * @return  EEP_WL_OK = queued; EEP_WL_BUSY = the previous save is not finished; other = not saved.
 */
eep_wl_result_t energy_eep_save(Uint32 wh);

/**
 * @brief   Result of the last energy save.
 * @return  EEP_WL_PENDING = still writing, EEP_WL_OK = saved and verified, other = failed.
 */
eep_wl_result_t energy_eep_poll(void);

/**
 * @brief   Failed energy saves since power-up (watch window).
 * @return  Count.
 */
Uint16 energy_eep_fail_count(void);

/* -- EEPROM health bytes (0x35 page 6) -- */
/**
 * @brief   Build the health flags byte (byte 3).
 * @return  Flags, see the file description.
 */
Uint8 eep_health_flags(void);

/**
 * @brief   Fill the 5 health bytes of 0x35 page 6.
 * @param   out  Destination: &sendData[3]; out[0..4] are written, one byte per element.
 */
void eep_health_fill(Uint16 *out);

#endif /* EEPROM_DATA_H_ */
