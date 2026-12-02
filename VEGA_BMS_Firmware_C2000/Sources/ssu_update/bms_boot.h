/*
 * bms_boot.h - master-side driver for the ATtiny824 BMS board over RS485
 *
 *   - decode the BMS application frames and the bootloader status frame
 *   - check whether the BMS is in its bootloader
 *   - put the BMS into the bootloader and flash a new application image
 *
 * Written for the TMS320F28069 (C2000, TI C28x compiler), where a "char" is
 * 16 bits and there is no uint8_t: every byte is carried in a uint16_t and only
 * its low 8 bits are used. The code is plain C99 and also builds on any other
 * MCU or PC compiler.
 *
 * The library does not touch hardware. You provide 4 small functions (the HAL,
 * see BMSB_Hal below) for your SCI, RS485 driver-enable GPIO and millisecond
 * timer. See BMS_BOOT_README.md for the full integration guide.
 */
#ifndef BMS_BOOT_H
#define BMS_BOOT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------ constants */
#define BMSB_BAUD               115200UL
#define BMSB_APP_START          0x0200u   /* first application byte address  */
#define BMSB_FLASH_END          0x2000u   /* 8 KB flash                      */
#define BMSB_PAGE_SIZE          64u       /* bytes per flash page            */
#define BMSB_FRAME_LEN          8u        /* app + status frame length       */

/* Application frame "function codes" (frame bytes 0..1) */
#define BMSB_FC_BUS_VOLTAGE     0u        /* V */
#define BMSB_FC_CURRENT         1u        /* A */
#define BMSB_FC_POWER           2u        /* W */
#define BMSB_FC_ENERGY          3u        /* J */
#define BMSB_FC_CHARGE          4u        /* C */
#define BMSB_FC_BOOTLOADER      0xB007u   /* bootloader status frame         */

/* ------------------------------------------------------------------ results */
typedef enum {
    BMSB_OK = 0,
    BMSB_ERR_NO_BOOTLOADER,   /* no answer from the bootloader (timeout)     */
    BMSB_ERR_SIGNATURE,       /* chip is not an ATtiny824                    */
    BMSB_ERR_IMAGE,           /* image invalid (address, size, CRC)          */
    BMSB_ERR_LINK,            /* bad/missing reply while flashing            */
    BMSB_ERR_VERIFY           /* read-back does not match the image          */
} BMSB_Result;

/* Minimum quiet time on the bus before the master starts a command, measured
 * from the last byte it received. The bootloader throws away everything that
 * arrives in the first 150 us after it releases the bus (the stray byte of an
 * unbiased RS485 line); a command byte arriving earlier would be lost too. */
#define BMSB_TX_GAP_US          250u

/* ------------------------------------------------------------------ HAL
 * Implement these for your board (example for F28069 SCI-A in the README).
 *
 *  send()      Wait BMSB_TX_GAP_US first, then transmit len bytes (low 8 bits
 *              of each word) and RETURN ONLY WHEN THE LAST STOP BIT HAS LEFT
 *              the SCI (TXEMPTY), with the RS485 driver released (DE low)
 *              within 50 us after that. The BMS starts answering 100 us after
 *              the last byte. A stray byte from our own bus release may still
 *              arrive before the answer: command() skips it.
 *  recv()      Return the next received byte (0..255), or -1 if nothing
 *              arrives within timeout_ms milliseconds.
 *  rx_flush()  Throw away everything already received (SCI FIFO / buffer).
 *  millis()    Free-running millisecond counter (wraps at 2^32).
 *  kick()      Optional (may be NULL): called during long operations, e.g. to
 *              service the master's own watchdog.                         */
typedef struct {
    void     (*send)(const uint16_t *buf, uint16_t len);
    int16_t  (*recv)(uint32_t timeout_ms);
    void     (*rx_flush)(void);
    uint32_t (*millis)(void);
    void     (*kick)(void);
} BMSB_Hal;

/* Progress callback for BMSB_flash(): phase 1 = write, 2 = verify, 3 = final page.
 * done/total are pages. May be NULL. */
typedef void (*BMSB_Progress)(uint16_t phase, uint16_t done, uint16_t total);

/* Application image (generated from the .hex by hex2c.py) */
typedef struct {
    const uint16_t *data;     /* one byte per word, data[0] = byte at start  */
    uint16_t        start;    /* must be BMSB_APP_START (0x0200)             */
    uint16_t        size;     /* bytes, multiple of BMSB_PAGE_SIZE           */
    uint16_t        crc16;    /* Modbus CRC-16 of all size bytes             */
} BMSB_Image;

/* Decoded 8-byte frame */
typedef struct {
    uint16_t func;            /* 0..4 = measurement, 0xB007 = bootloader     */
    float    value;           /* measurement (func 0..4)                     */
    uint16_t boot_version;    /* bootloader version (func 0xB007)            */
} BMSB_Frame;

/* ------------------------------------------------------------------ API */

/* Register the HAL. Call once before anything else. */
void BMSB_init(const BMSB_Hal *hal);

/* Modbus CRC-16 (poly 0xA001, init 0xFFFF) over len bytes. */
uint16_t BMSB_crc16(const uint16_t *buf, uint16_t len);

/* Decode one received 8-byte frame (application or bootloader status frame).
 * Returns 1 if the CRC is valid and the frame was decoded, 0 otherwise.
 * Use it in your normal RS485 receive code: func == BMSB_FC_BOOTLOADER means
 * the BMS has just entered its bootloader (reset, crash or no application). */
int16_t BMSB_decodeFrame(const uint16_t frame[BMSB_FRAME_LEN], BMSB_Frame *out);

/* Ask "are you in the bootloader?" (STK500 GET_SYNC). Returns 1 = yes, 0 = no
 * answer (application running, or no BMS). Takes up to ~100 ms. Do not call it
 * while the application is sending frames you need - its frames are ignored. */
int16_t BMSB_isInBootloader(void);

/* Send the "enter bootloader" command (AA C5 B0 07) to a running application
 * and wait up to timeout_ms for the bootloader to answer.
 * If the application cannot answer (crashed, no command support) power-cycle
 * the BMS during this wait - the bootloader listens ~2 s after power-on. */
BMSB_Result BMSB_enterBootloader(uint32_t timeout_ms);

/* Flash img: erase page 0x0200, write + verify all other pages, write + verify
 * page 0x0200 last, then start the application. Blocking, ~2-3 s for 4 KB.
 * Call BMSB_enterBootloader() first. If it fails part-way the BMS stays in
 * the bootloader (no valid application) - just call it again. */
BMSB_Result BMSB_flash(const BMSB_Image *img, BMSB_Progress progress);

/* Convenience: BMSB_enterBootloader(timeout_ms) + BMSB_flash(img, progress). */
BMSB_Result BMSB_update(const BMSB_Image *img, uint32_t timeout_ms, BMSB_Progress progress);

#ifdef __cplusplus
}
#endif
#endif /* BMS_BOOT_H */
