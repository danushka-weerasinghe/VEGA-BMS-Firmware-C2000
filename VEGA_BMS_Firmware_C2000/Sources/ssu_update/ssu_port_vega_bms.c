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
#if (SHUNT_FLASH_EN == 1)

/* ------------------------------------------------------------------ config */
#define SSU_RX_MB_COUNT     (sizeof(rx_mb) / sizeof(rx_mb[0]))

#define SSU_CPU_MHZ         90UL          /* SYSCLKOUT, CpuTimer0 clock         */
#define SSU_T0_PERIOD_MS    50UL          /* ConfigCpuTimer(&CpuTimer0, 90, 50000) */

#define TX_SPIN_MAX 100000UL                 /* ~10 ms at 90 MHz; 4 bytes at 115200 take ~0.35 ms */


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

static void can_send(uint32_t id, const uint16_t *d, uint16_t dlc)
{
    const uint32_t bit = 1UL << SSU_MB_TX;
    volatile struct MBOX *m = mbox(SSU_MB_TX);
    uint16_t b[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };
    uint16_t i, st;
    uint32_t t0;
    volatile uint32_t v;

    for (i = 0; i < dlc && i < 8u; i++)
        b[i] = d[i] & 0xFFu;

    t0 = millis();                                  /* the previous frame (or its abort) must be gone */
    while ((ECanaRegs.CANTRS.all & bit) != 0UL) {
        if ((uint32_t)(millis() - t0) > 20UL) {
            ECanaRegs.CANTRR.all = bit;
            break;
        }
    }
    ECanaRegs.CANTA.all = bit; /* clear our TA (write 1) */

    st = __disable_interrupts(); /* ACK or PROGRESS: switch the ID */
    EALLOW;
    v = ECanaRegs.CANME.all;
    v &= ~bit;
    ECanaRegs.CANME.all = v;
    m->MSGID.all = MSGID_IDE | id;
    v = ECanaRegs.CANME.all;
    v |= bit;
    ECanaRegs.CANME.all = v;
    EDIS;
    __restore_interrupts(st);

    m->MSGCTRL.all = (uint32_t) (dlc & 0xFu);
    m->MDL.all = ((uint32_t) b[0] << 24) | ((uint32_t) b[1] << 16)
            | ((uint32_t) b[2] << 8) | (uint32_t) b[3];
    m->MDH.all = ((uint32_t) b[4] << 24) | ((uint32_t) b[5] << 16)
            | ((uint32_t) b[6] << 8) | (uint32_t) b[7];
    ECanaRegs.CANTRS.all = bit; /* request transmission */

    t0 = millis(); /* wait until sent: ACK / PROGRESS stay in order */
    while ((ECanaRegs.CANTRS.all & bit) != 0UL)
    {
        if ((uint32_t) (millis() - t0) > 20UL)
        {
            ECanaRegs.CANTRR.all = bit;
            break;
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
    uint32_t spin;

    DELAY_US(BMSB_TX_GAP_US);                /* bus quiet before a command */
    de_tx();
    DELAY_US(5);                             /* transceiver enable time */
    for (i = 0; i < len; i++) {
        for (spin = 0; SciaRegs.SCIFFTX.bit.TXFFST >= 4; )
            if (++spin > TX_SPIN_MAX) goto tx_fail;
        SciaRegs.SCITXBUF = buf[i] & 0xFFu;
    }
    for (spin = 0; SciaRegs.SCIFFTX.bit.TXFFST != 0; )
        if (++spin > TX_SPIN_MAX) goto tx_fail;

    st = __disable_interrupts();             /* release the line in time for the 100 us answer */
    for (spin = 0; SciaRegs.SCICTL2.bit.TXEMPTY == 0; )
        if (++spin > TX_SPIN_MAX) break;     /* never hang with interrupts off */
    de_rx();
    DELAY_US(20);
    hal_rx_flush();
    __restore_interrupts(st);
    return;

tx_fail:
    de_rx();                                 /* release the bus; BMSB then times out -> result 0x14 LINK */
    hal_rx_flush();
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
    SciaRegs.SCIFFTX.bit.TXFIFOXRESET = 0;
    SciaRegs.SCIFFTX.bit.TXFIFOXRESET = 1;   /* C2000_SCI_int() leaves the TX FIFO held in reset (SCIFFTX = 0xC000) */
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
    SciaRegs.SCIFFTX.bit.TXFIFOXRESET = 0;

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
    BMSB_init(&hal);
    SSU_init(&ssu_cfg);
}


void SSU_portTask(void)
{
    SSU_task();
}

/* Called from ecan1_inta_isr() for CAN_OBJ_5 (interrupts are off there). */
void SSU_portCanRx(void)
{
    volatile struct MBOX *m = &ECanaMboxes.MBOX0 + SSU_MB_RX;
    uint32_t mdl = m->MDL.all, mdh = m->MDH.all;
    uint16_t i, d[8];
    uint16_t dlc = (uint16_t)(m->MSGCTRL.all & 0xFUL);

    if (dlc > 8u)
        dlc = 8u;                                    /* DLC 9..15 means 8 bytes */
    for (i = 0; i < 4u; i++) {
        d[i]      = (uint16_t)((mdl >> (24u - 8u * i)) & 0xFFUL);
        d[i + 4u] = (uint16_t)((mdh >> (24u - 8u * i)) & 0xFFUL);
    }
    SSU_onCanRx(m->MSGID.all & 0x1FFFFFFFUL, d, dlc);  /* only queues; work runs in SSU_task() */
}
#endif /* SHUNT_FLASH_EN */
