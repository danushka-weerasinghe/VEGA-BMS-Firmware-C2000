/*
 * ssu_port_vega_bms.h - VEGA BMS (TMS320F28069) glue for the shunt update.
 *
 * Adds the shunt (ATtiny824-SSU) update to the VEGA BMS firmware WITHOUT
 * changing its drivers. The BMS engineer adds exactly these lines
 * (full instructions: VEGA_BMS_INTEGRATION.md):
 *
 *   Battery_controller.c
 *       #include "ssu_port_vega_bms.h"           with the other includes
 *       SSU_portInit();                          in main(), right after SYS_CONFIG()
 *       SSU_portTask();                          in the main for(;;) loop
 *       SSU_portCanIsrHook();                    FIRST line of ecan1_inta_isr()
 *
 * Files to add to the CCS project: bms_boot.c, ssu_can_update.c, ssu_port_vega_bms.c
 * (and the .h files next to them). The linker file does not change.
 */
#ifndef SSU_PORT_VEGA_BMS_H
#define SSU_PORT_VEGA_BMS_H

#define SSU_LAM_TYPE_BITS 0x00070000UL  /* types 0..7 accepted, filtered in software */
#define SSU_MB_RX 5u
#define SSU_MB_TX 6u

#ifdef __cplusplus
extern "C" {
#endif

/* Mailbox setup (eCAN-A, after ECAN_CONFIG), RS485 driver, update module. */
void SSU_portInit(void);

/* Copy the shunt-update CAN frames out of their mailboxes. Must run at the very
 * top of ecan1_inta_isr(), BEFORE CLEAR_INTERUPT_FLAGS() (which clears every
 * pending mailbox, including these). */
void SSU_portCanIsrHook(void);

/* Protocol work; blocks ~3-6 s while the shunt is flashed (APPLY only). */
void SSU_portTask(void);
void SSU_portCanRx(void);

#ifdef __cplusplus
}
#endif
#endif /* SSU_PORT_VEGA_BMS_H */
