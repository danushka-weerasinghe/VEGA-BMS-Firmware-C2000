/*
 * ssu_can_update.h - shunt (ATtiny824-SSU) firmware update through the BMS:
 *
 *     OBD tool --CAN--> F28069 BMS (image kept in RAM, checked) --RS485--> ATtiny824
 *
 * The shunt keeps running its old application until a COMPLETE image with a
 * correct CRC is in the F28069 RAM AND the OBD tool sends APPLY. A broken CAN
 * transfer never touches the shunt. A broken RS485 flash leaves the shunt in
 * its bootloader, and APPLY can simply be sent again (the image is still in RAM).
 *
 * This file is hardware independent (plain C, also builds on a PC for tests).
 * The VEGA BMS glue (eCAN mailboxes, SCI-A, GPIO42, timer) is ssu_port_vega_bms.c.
 *
 * ==============================================================================
 * CAN protocol  (29-bit IDs, OBD tool convention: TYPE<<16 | DEST<<8 | SRC)
 *   DEST = 0x7C (shunt via BMS, new address), SRC = 0x84 (OBD tool)
 *   All 16-bit values little-endian (low byte first). Bytes not listed = 0.
 *
 *   OBD -> BMS         ID        data
 *   01 HANDSHAKE   0x017C84      (any)
 *   02 START       0x027C84      sizeL sizeH crcL crcH
 *   04 DATA        0x047C84      offL offH d0 d1 d2 d3 d4 d5   (DLC 8)
 *                  A frame never crosses a 64-byte page boundary: per page the
 *                  offsets are p+0, p+6 ... p+54 (6 bytes) and p+60 (4 bytes + 2
 *                  padding). Bytes past the page end / image end are padding.
 *   05 END         0x057C84      (any)
 *   03 APPLY       0x037C84      crcL crcH     (must repeat the START CRC)
 *
 *   BMS -> OBD  ACK 0x067C84     FF code type i0 i1 i2 i3 i4       (DLC 8)
 *       code : SSU_OK (0) = ACK, anything else = NACK, see SSU_Code
 *       type : the request type this answers (01..05)
 *       info : HANDSHAKE  i0 state, i1/i2 next offset, i3 protocol version, i4 last result
 *              START      i0/i1 maximum image size (7680)
 *              DATA       i0/i1 next offset expected (sent after every 64 bytes,
 *                         after the last byte, and once on a wrong offset)
 *              END        i0/i1 CRC computed by the BMS
 *              APPLY      i0 = 0 accepted (flashing starts) / i0 = 1 final result
 *   BMS -> OBD  PROGRESS 0x077C84  phase percent done total       (DLC 8, while flashing)
 *       phase: 1 write pages, 2 verify pages, 3 first page (last step)
 *
 *   image : application bytes for shunt address 0x0200.., padded with 0xFF to a
 *           multiple of 64, size 64..7680 (exactly the image inside the .bin package
 *           made by make_shunt_pkg.py)
 *   crc   : Modbus CRC-16 (poly 0xA001, init 0xFFFF) over all size bytes
 * ==============================================================================
 */
#ifndef SSU_CAN_UPDATE_H
#define SSU_CAN_UPDATE_H

#include <stdint.h>
#include "bms_boot.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SSU_CAN_DEST            0x7Cu      /* shunt address on the OBD convention */
#define SSU_CAN_SRC             0x84u      /* OBD tool                            */
#define SSU_CAN_ID(type)        (((uint32_t)(type) << 16) | ((uint32_t)SSU_CAN_DEST << 8) | SSU_CAN_SRC)

#define SSU_T_HANDSHAKE         0x01u
#define SSU_T_START             0x02u
#define SSU_T_APPLY             0x03u
#define SSU_T_DATA              0x04u
#define SSU_T_END               0x05u
#define SSU_T_ACK               0x06u      /* BMS -> OBD */
#define SSU_T_PROGRESS          0x07u      /* BMS -> OBD */

#define SSU_ID_ACK              SSU_CAN_ID(SSU_T_ACK)        /* 0x067C84 */
#define SSU_ID_PROGRESS         SSU_CAN_ID(SSU_T_PROGRESS)   /* 0x077C84 */

#define SSU_PROTOCOL_VERSION    1u
#define SSU_MAX_IMAGE           (BMSB_FLASH_END - BMSB_APP_START)   /* 7680 bytes */
#define SSU_DATA_PER_FRAME      6u
#define SSU_RX_QUEUE            32u        /* CAN frames buffered between ISR and task */
#define SSU_BOOT_TIMEOUT_MS     3000u      /* wait for the shunt bootloader to answer  */

/* ACK/NACK code (byte 1 of 0x067C84) */
typedef enum {
    SSU_OK = 0,
    SSU_E_STATE     = 0x01,   /* request not allowed now (see state)            */
    SSU_E_SIZE      = 0x02,   /* size 0, not a multiple of 64, or > 7680        */
    SSU_E_OFFSET    = 0x03,   /* DATA offset not the expected one: resend from
                                 the "next offset" in this NACK                 */
    SSU_E_CRC       = 0x04,   /* END: image CRC wrong / APPLY: CRC does not match */
    SSU_E_LENGTH    = 0x05,   /* frame too short                                */
    SSU_E_BUSY      = 0x06,   /* shunt is being flashed right now               */
    SSU_E_NOT_SAFE  = 0x07,   /* APPLY refused by the BMS safety check
                                 (contactors closed / current flowing)          */
    SSU_E_IMAGE     = 0x08,   /* END: image does not start with an AVR jump     */
    SSU_E_TYPE      = 0x09,   /* unknown request type                           */
    /* APPLY final result: 0x10 + BMSB_Result */
    SSU_E_NO_BOOT   = 0x11,   /* shunt bootloader did not answer                */
    SSU_E_SIGNATURE = 0x12,   /* not an ATtiny824                               */
    SSU_E_REJECTED  = 0x13,   /* image rejected by the flash driver             */
    SSU_E_LINK      = 0x14,   /* RS485 error while flashing (shunt stays in its
                                 bootloader - send APPLY again)                 */
    SSU_E_VERIFY    = 0x15    /* read-back mismatch (shunt stays in bootloader) */
} SSU_Code;

/* state (HANDSHAKE info byte 0) */
typedef enum {
    SSU_S_IDLE = 0,           /* no image                                       */
    SSU_S_RECEIVING,          /* START accepted, DATA expected                  */
    SSU_S_READY,              /* complete image in RAM, CRC OK, waiting for APPLY */
    SSU_S_FLASHING,           /* shunt being flashed over RS485                 */
    SSU_S_DONE,               /* shunt updated, new application started         */
    SSU_S_FAILED              /* last APPLY failed, image still in RAM          */
} SSU_State;

/* Send one CAN frame (29-bit id, data[i] low 8 bits = byte i, dlc 8). */
typedef void (*SSU_CanSend)(uint32_t id, const uint16_t *data, uint16_t dlc);

/* Safety check before APPLY: return 1 if the shunt may be flashed now
 * (current measurement stops for ~5 s), 0 to refuse with SSU_E_NOT_SAFE.
 * May be NULL (always allowed). */
typedef int16_t (*SSU_SafeCheck)(void);

/* Called right before / right after the blocking RS485 flash (may be NULL):
 * the port uses it to take SCI-A away from the BMS's own shunt receive
 * interrupt and to give it back. */
typedef void (*SSU_Hook)(void);

typedef struct {
    SSU_CanSend   can_send;      /* required                                   */
    SSU_SafeCheck safe_to_flash; /* optional                                   */
    SSU_Hook      before_flash;  /* optional                                   */
    SSU_Hook      after_flash;   /* optional                                   */
} SSU_Config;

/* Call once, after BMSB_init(). cfg must stay valid (static/const). */
void SSU_init(const SSU_Config *cfg);

/* Call for every received CAN frame; frames with other IDs are ignored.
 * Safe from the CAN receive interrupt: it only copies into a queue. */
void SSU_onCanRx(uint32_t id, const uint16_t *data, uint16_t dlc);

/* Call from the main loop. All protocol work happens here; APPLY blocks here
 * for ~3-6 s (RS485 flash), never inside an interrupt. */
void SSU_task(void);

/* Current SSU_State; 1 from SSU_isBusy() while the shunt is being flashed. */
uint16_t SSU_state(void);
uint16_t SSU_isBusy(void);

#ifdef __cplusplus
}
#endif
#endif /* SSU_CAN_UPDATE_H */
