#include "Watchdog.h"

/*!
  \brief Start the watchdog with a timeout of 128 cycles of a 1.024 kHz clock = 125 ms

  The clock is the internal ultra low power oscillator, which keeps running if the main clock fails
*/
void watchdog_init(void) {
  // Generic clock generator 2: 32.768 kHz / 2^(4 + 1) = 1.024 kHz
  GCLK->GENDIV.reg = GCLK_GENDIV_ID(2) | GCLK_GENDIV_DIV(4);
  GCLK->GENCTRL.reg = GCLK_GENCTRL_ID(2) |
                      GCLK_GENCTRL_SRC_OSCULP32K |
                      GCLK_GENCTRL_DIVSEL |
                      GCLK_GENCTRL_GENEN;
  while (GCLK->STATUS.bit.SYNCBUSY);
  GCLK->CLKCTRL.reg = GCLK_CLKCTRL_ID_WDT |
                      GCLK_CLKCTRL_GEN_GCLK2 |
                      GCLK_CLKCTRL_CLKEN;
  while (GCLK->STATUS.bit.SYNCBUSY);

  WDT->CTRL.reg = 0; // Configuration is only writable while disabled
  while (WDT->STATUS.bit.SYNCBUSY);
  WDT->CONFIG.reg = WDT_CONFIG_PER_128;
  WDT->CTRL.reg = WDT_CTRL_ENABLE;
  while (WDT->STATUS.bit.SYNCBUSY);
}

/*!
  \brief Restart the timeout. Call once per main loop pass, and nowhere else
*/
void watchdog_feed(void) {
  // A clear takes a few watchdog clock cycles; writing again before that would stall the CPU
  if (!WDT->STATUS.bit.SYNCBUSY) {
    WDT->CLEAR.reg = WDT_CLEAR_CLEAR_KEY;
  }
}
