/*
 * ssu_port_vega_bms.c - VEGA BMS (TMS320F28069) glue for the shunt update.
 * See ssu_port_vega_bms.h and VEGA_BMS_INTEGRATION.md.
 *
 * What the BMS firmware already has, and how this file uses it (nothing in
 * the BMS sources is changed):
 *
 *  eCAN-A   250 kbit/s, set up by CAN_Init() + ECAN_CONFIG(); RX interrupt on
 *           ECAN1INTA -> ecan1_inta_isr(). This file adds its OWN mailboxes
 *           (numbers not used by the BMS):
 *               MBOX0        TX  0x067C84  ACK / NACK
 *               MBOX1        TX  0x077C84  progress
 *               MBOX13,8,7,6,5,2  RX  0x0?7C84 (mask on the type byte), a
 *                            6-deep hardware FIFO (overwrite protection on)
 *  SCI-A    115200 8N1, LSPCLK 22.5 MHz, BRR 23 (= 117 188 baud, +1.7 %; the
 *           BMS's own setting, NOT changed), RX FIFO interrupt sciaRxFifoIsr()
 *           reads the shunt frames. While the shunt is flashed this file turns
 *           that interrupt off and drives SCI-A itself, then gives it back.
 *  GPIO42   RS485 driver enable (RS485_DriverEn / RS485_ReceiverEn in
 *           RS485_shunt.h). The BMS sets it up as an output, low = receive
 *           (config_ctrl.h). This file drives it high only while sending to
 *           the shunt bootloader and leaves it low (output) afterwards.
 *  Timer    CpuTimer0, 50 ms period, CpuTimer0.InterruptCount++ in its ISR:
 *           used for a millisecond clock (count * 50 + elapsed part of TIM).
 *  Watchdog disabled by the BMS (DisableDog) - nothing to service.
 */
#include "DSP28x_Project.h"
#include "main_data.h"
#include <RS485_shunt.h>
#include "bms_boot.h"
#include "ssu_can_update.h"
#include "ssu_port_vega_bms.h"

/* ------------------------------------------------------------------ config */
#define SSU_MB_TX_ACK       0u
#define SSU_MB_TX_PROG      1u
static const uint16_t rx_mb[] = { 13u, 8u, 7u, 6u, 5u, 2u };   /* highest first */
#define SSU_RX_MB_COUNT     (sizeof(rx_mb) / sizeof(rx_mb[0]))
#define SSU_RX_MASK         ((1UL << 13) | (1UL << 8) | (1UL << 7) | (1UL << 6) | \
                             (1UL << 5) | (1UL << 2))

#define SSU_CPU_MHZ         90UL          /* SYSCLKOUT, CpuTimer0 clock         */
#define SSU_T0_PERIOD_MS    50UL          /* ConfigCpuTimer(&CpuTimer0, 90, 50000) */

/* Safety check before APPLY (current measurement stops for ~5 s):
 * refuse while the contactors are closed / fast charging, or while more than
 * SSU_MAX_CURRENT_X100 (A x 100, the unit of Current_value) flows.
 * Set SSU_SAFETY_CHECK to 0 to allow APPLY at any time.        -> CONFIRM   */
#define SSU_SAFETY_CHECK        1
#define SSU_MAX_CURRENT_X100    250       /* 2.50 A */

extern enum bms_opMode_enum bms_opMode;   /* Battery_controller.c */
extern int16 Current_value;               /* Battery_controller.c, A x 100 */

/* eCAN MSGID / LAM bits */
#define MSGID_IDE           0x80000000UL
#define MSGID_AME           0x40000000UL
#define LAM_TYPE_BITS       0x00070000UL  /* types 0..7 accepted, filtered in software */

/* ------------------------------------------------------------------ helpers */
static volatile struct MBOX *mbox(uint16_t n)
{
    return &ECanaMboxes.MBOX0 + n;        /* MBOX0..31 are consecutive */
}

static uint32_t millis(void)
{
    uint32_t c1, c2, tim, prd;
    do {
        c1  = CpuTimer0.InterruptCount;
        tim = CpuTimer0Regs.TIM.all;      /* counts down from PRD to 0 */
        prd = CpuTimer0Regs.PRD.all;
        c2  = CpuTimer0.InterruptCount;
    } while (c1 != c2);
    if (tim > prd)
        tim = prd;
    return c1 * SSU_T0_PERIOD_MS + (prd - tim) / (SSU_CPU_MHZ * 1000UL);
}

/* ------------------------------------------------------------------ CAN */
static void can_setup_mbox(uint16_t n, uint32_t msgid, uint16_t rx)
{
    uint32_t bit = 1UL << n;

    ECanaRegs.CANME.all &= ~bit;                    /* disable before MSGID write */
    mbox(n)->MSGID.all   = msgid;
    mbox(n)->MSGCTRL.all = rx ? 0UL : 8UL;          /* TX: DLC 8 */
    mbox(n)->MDL.all     = 0UL;
    mbox(n)->MDH.all     = 0UL;
    if (rx) {
        (&ECanaLAMRegs.LAM0 + n)->all = LAM_TYPE_BITS;   /* LAMI = 0: IDE must match */
        ECanaRegs.CANMD.all  |= bit;                /* receive                    */
        ECanaRegs.CANOPC.all |= bit;                /* full -> next mailbox (FIFO) */
        ECanaRegs.CANMIL.all |= bit;                /* ECAN1INTA, like the BMS RX  */
        ECanaRegs.CANMIM.all |= bit;                /* interrupt on receive        */
    } else {
        ECanaRegs.CANMD.all  &= ~bit;               /* transmit                   */
        ECanaRegs.CANMIM.all &= ~bit;               /* no TX interrupt: polled     */
    }
    ECanaRegs.CANME.all |= bit;
}

static void can_send(uint32_t id, const uint16_t *d, uint16_t dlc)
{
    uint16_t n = (id == SSU_ID_PROGRESS) ? SSU_MB_TX_PROG : SSU_MB_TX_ACK;
    uint32_t bit = 1UL << n;
    uint16_t b[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };
    uint16_t i;
    uint32_t t0;

    for (i = 0; i < dlc && i < 8u; i++)
        b[i] = d[i] & 0xFFu;

    /* the previous frame of this mailbox must be gone (normally it is) */
    t0 = millis();
    while ((ECanaRegs.CANTRS.all & bit) != 0UL) {
        if ((uint32_t)(millis() - t0) > 20UL) {     /* no bus / no ACK on the bus */
            ECanaRegs.CANTRR.all = bit;             /* cancel it                  */
            break;
        }
    }
    ECanaRegs.CANTA.all = bit;                      /* clear our TA (write 1)      */

    mbox(n)->MSGCTRL.all = (uint32_t)(dlc & 0xFu);
    /* byte order as the BMS uses it: MDL.byte.BYTE0 = first byte on the bus */
    mbox(n)->MDL.all = ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) |
                       ((uint32_t)b[2] << 8)  |  (uint32_t)b[3];
    mbox(n)->MDH.all = ((uint32_t)b[4] << 24) | ((uint32_t)b[5] << 16) |
                       ((uint32_t)b[6] << 8)  |  (uint32_t)b[7];
    ECanaRegs.CANTRS.all = bit;                     /* request transmission        */

    /* wait until sent, so ACK and progress frames leave in order */
    t0 = millis();
    while ((ECanaRegs.CANTRS.all & bit) != 0UL) {
        if ((uint32_t)(millis() - t0) > 20UL) {
            ECanaRegs.CANTRR.all = bit;
            break;
        }
    }
}

/* Read every pending update frame, oldest first. Interrupts must be off. */
static void can_drain(void)
{
    uint16_t k, i, d[8];
    uint32_t rmp, mdl, mdh;
    volatile struct MBOX *m;

    for (;;) {
        rmp = ECanaRegs.CANRMP.all & SSU_RX_MASK;
        if (rmp == 0UL)
            return;
        /* the eCAN fills matching mailboxes from the highest number down, so
         * reading from the highest down keeps the arrival order */
        for (k = 0; k < SSU_RX_MB_COUNT; k++) {
            uint16_t n = rx_mb[k];
            uint32_t bit = 1UL << n;
            uint32_t id;
            uint16_t dlc;
            if ((rmp & bit) == 0UL)
                continue;
            m   = mbox(n);
            id  = m->MSGID.all & 0x1FFFFFFFUL;      /* received ID (mask in use) */
            dlc = (uint16_t)(m->MSGCTRL.all & 0xFUL);
            if (dlc > 8u)
                dlc = 8u;                           /* DLC 9..15 means 8 bytes */
            mdl = m->MDL.all;
            mdh = m->MDH.all;
            ECanaRegs.CANRMP.all = bit;             /* release THIS mailbox only */
            for (i = 0; i < 4u; i++) {
                d[i]      = (uint16_t)((mdl >> (24u - 8u * i)) & 0xFFUL);
                d[i + 4u] = (uint16_t)((mdh >> (24u - 8u * i)) & 0xFFUL);
            }
            SSU_onCanRx(id, d, dlc);
        }
    }
}

/* ------------------------------------------------------------------ RS485 HAL */
static uint16_t saved_rxffiena, saved_rxbkintena;

static void de_tx(void) { GpioDataRegs.GPBSET.bit.GPIO42   = 1; }   /* RS485_DriverEn   */
static void de_rx(void) { GpioDataRegs.GPBCLEAR.bit.GPIO42 = 1; }   /* RS485_ReceiverEn */

static void rx_recover(void)
{
    if (SciaRegs.SCIRXST.bit.RXERROR) {             /* framing / overrun / break */
        SciaRegs.SCICTL1.bit.SWRESET = 0;
        SciaRegs.SCICTL1.bit.SWRESET = 1;
    }
    if (SciaRegs.SCIFFRX.bit.RXFFOVF)
        SciaRegs.SCIFFRX.bit.RXFFOVRCLR = 1;
}

static void hal_rx_flush(void)
{
    rx_recover();
    while (SciaRegs.SCIFFRX.bit.RXFFST != 0)
        (void)SciaRegs.SCIRXBUF.all;
}

static void hal_send(const uint16_t *buf, uint16_t len)
{
    uint16_t i, st;

    DELAY_US(BMSB_TX_GAP_US);                       /* bus quiet before a command:
                                                       the shunt bootloader ignores
                                                       bytes in its first 150 us */
    de_tx();
    DELAY_US(5);                                    /* transceiver enable time */
    for (i = 0; i < len; i++) {
        while (SciaRegs.SCIFFTX.bit.TXFFST >= 4) { }    /* 4-deep TX FIFO */
        SciaRegs.SCITXBUF = buf[i] & 0xFFu;
    }
    while (SciaRegs.SCIFFTX.bit.TXFFST != 0) { }

    /* The shunt answers 100 us after our last stop bit: release the line in
     * time and drop the one garbage byte the floating line may produce. No
     * interrupt may delay this part (~110 us max). */
    st = __disable_interrupts();
    while (SciaRegs.SCICTL2.bit.TXEMPTY == 0) { }   /* last stop bit out */
    de_rx();
    DELAY_US(20);
    hal_rx_flush();
    __restore_interrupts(st);
}

static int16_t hal_recv(uint32_t timeout_ms)
{
    uint32_t t0 = millis();
    for (;;) {
        rx_recover();
        if (SciaRegs.SCIFFRX.bit.RXFFST != 0)
            return (int16_t)(SciaRegs.SCIRXBUF.all & 0xFFu);
        if ((uint32_t)(millis() - t0) > timeout_ms)
            return -1;
    }
}

static const BMSB_Hal hal = { hal_send, hal_recv, hal_rx_flush, millis, 0 };

/* Take SCI-A away from sciaRxFifoIsr() and drive it ourselves. */
static void before_flash(void)
{
    saved_rxffiena   = SciaRegs.SCIFFRX.bit.RXFFIENA;
    saved_rxbkintena = SciaRegs.SCICTL2.bit.RXBKINTENA;
    SciaRegs.SCIFFRX.bit.RXFFIENA  = 0;             /* no more shunt RX interrupts */
    SciaRegs.SCICTL2.bit.RXBKINTENA = 0;
    DELAY_US(2000);                                 /* let an already pending one run */

    EALLOW;
    GpioCtrlRegs.GPBMUX1.bit.GPIO42 = 0;            /* GPIO                        */
    GpioDataRegs.GPBCLEAR.bit.GPIO42 = 1;           /* receive                     */
    GpioCtrlRegs.GPBDIR.bit.GPIO42  = 1;            /* output - only while flashing */
    EDIS;

    SciaRegs.SCICTL1.bit.RXENA = 1;
    SciaRegs.SCICTL1.bit.TXENA = 1;
    SciaRegs.SCIFFRX.bit.RXFIFORESET = 0;
    SciaRegs.SCIFFRX.bit.RXFIFORESET = 1;
    hal_rx_flush();
}

/* Give SCI-A back to the BMS, at a gap between two shunt frames so that
 * sciaRxFifoIsr() starts at the beginning of a frame. */
static void after_flash(void)
{
    uint32_t t0, t_quiet;

    de_rx();
    SciaRegs.SCICTL1.bit.TXENA = 0;                 /* as RS485_Write() leaves it  */

    t0 = t_quiet = millis();                        /* wait for >= 5 ms of silence */
    while ((uint32_t)(millis() - t_quiet) < 5UL &&
           (uint32_t)(millis() - t0) < 500UL) {
        rx_recover();
        if (SciaRegs.SCIFFRX.bit.RXFFST != 0) {
            hal_rx_flush();
            t_quiet = millis();
        }
    }

    shunt_rx_reset();                               /* empty the receive window, clear RX errors */
    SciaRegs.SCIFFRX.bit.RXFIFORESET = 0;
    SciaRegs.SCIFFRX.bit.RXFIFORESET = 1;
    SciaRegs.SCIFFRX.bit.RXFFOVRCLR = 1;
    SciaRegs.SCIFFRX.bit.RXFFINTCLR = 1;
    SciaRegs.SCICTL2.bit.RXBKINTENA = saved_rxbkintena;
    SciaRegs.SCIFFRX.bit.RXFFIENA   = saved_rxffiena;
}

static int16_t safe_to_flash(void)
{
#if SSU_SAFETY_CHECK
    int16 i = Current_value;
    if (bms_opMode == contactor_closed || bms_opMode == fast_charging)
        return 0;
    if (i > SSU_MAX_CURRENT_X100 || i < -SSU_MAX_CURRENT_X100)
        return 0;
#endif
    return 1;
}

static const SSU_Config ssu_cfg = { can_send, safe_to_flash, before_flash, after_flash };

/* ------------------------------------------------------------------ API */
void SSU_portInit(void)
{
    uint16_t k, st;
    const uint32_t rx_id = MSGID_IDE | MSGID_AME | SSU_CAN_ID(0);   /* 0x007C84 + mask */

    BMSB_init(&hal);
    SSU_init(&ssu_cfg);

    st = __disable_interrupts();
    EALLOW;
    can_setup_mbox(SSU_MB_TX_ACK,  MSGID_IDE | SSU_ID_ACK, 0);
    can_setup_mbox(SSU_MB_TX_PROG, MSGID_IDE | SSU_ID_PROGRESS, 0);
    for (k = 0; k < SSU_RX_MB_COUNT; k++)
        can_setup_mbox(rx_mb[k], rx_id, 1);
    EDIS;
    __restore_interrupts(st);
}

void SSU_portCanIsrHook(void)
{
    can_drain();            /* already inside the ISR: interrupts are off */
}

void SSU_portTask(void)
{
    uint16_t st = __disable_interrupts();
    can_drain();            /* frames that arrived while the ISR was not running */
    __restore_interrupts(st);
    SSU_task();
}
