#include <stdbool.h>

#include "emon32_samd.h"

#include "board_def.h"
#include "driver_EIC.h"
#include "driver_PORT.h"
#include "emon32.h"

void eicExtIntClrEn(const size_t extint) {
  EIC->INTFLAG.reg  = (1u << extint);
  EIC->INTENSET.reg = (1u << extint);
}

void eicExtIntDis(const size_t extint) {
  EIC->INTFLAG.reg  = (1u << extint);
  EIC->INTENCLR.reg = (1u << extint);
}

void eicEnable(void) {
  EIC->CTRL.reg = EIC_CTRL_ENABLE;
  while (EIC->STATUS.reg & EIC_STATUS_SYNCBUSY)
    ;

  NVIC_EnableIRQ(EIC_IRQn);
}

void eicSetup(void) {
  /* EIC APB clock is unmasked on reset (16.8.8)
   * GCLK required for edge detection */
  GCLK->CLKCTRL.reg = GCLK_CLKCTRL_ID(EIC_GCLK_ID) |
                      GCLK_CLKCTRL_GEN(GCLK_PERIPH) | GCLK_CLKCTRL_CLKEN;

  /* EXTINT[0] is DISABLE_EXTn; EXTINT[14] is RFM IRQ */
  portPinMux(GRP_RFM_INTF, PIN_RFM_IRQ, PMUX_RFM_IRQ);
  portPinMux(GRP_DISABLE_EXTn, PIN_DISABLE_EXTn, PORT_PMUX_PMUXE_A);

  /* CONFIG[0] is EXTINT0..7; CONFIG[1] is EXTINT8..15 */
  EIC->CONFIG[0].reg = (EIC_CONFIG_FILTEN0 | EIC_CONFIG_SENSE0_FALL);
  EIC->CONFIG[1].reg = (EIC_CONFIG_FILTEN6 | EIC_CONFIG_SENSE6_HIGH);
  EIC->INTENSET.reg  = EIC_INTENSET_EXTINT0 | EIC_INTENSET_EXTINT14;
}

void irq_handler_eic(void) {
  if (EIC->INTFLAG.reg & EIC_INTFLAG_EXTINT0) {
    EIC->INTFLAG.reg = EIC_INTFLAG_EXTINT0;
    if (!portPinValue(GRP_DISABLE_EXTn, PIN_DISABLE_EXTn)) {
      /* Disable asynchronously so any onging transactions can complete */
      emon32EventSet(EVT_EXT_DISABLE);
    }
  }

  /* RFM69's interrupt will remain asserted until FIFO is empty; re-enable the
   * interrupt from the asynchronously called handler. */
  if (EIC->INTFLAG.reg & EIC_INTFLAG_EXTINT14) {
    EIC->INTENCLR.reg = EIC_INTENCLR_EXTINT14;
    EIC->INTFLAG.reg  = EIC_INTFLAG_EXTINT14;
    emon32EventSet(EVT_RFM_RX);
  }
}
