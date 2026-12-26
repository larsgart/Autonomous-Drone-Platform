/*!
  \file Watchdog.h
  \brief Hardware watchdog

  Resets the XIAO if the main loop stops running. Without it the motors would keep their last
  speed, because the pulses come from an interrupt. After the reset the bridge is disarmed.

  This is separate from the motor command watchdog in main.cpp, which needs the main loop to run
*/
#ifndef WATCHDOG_H
#define WATCHDOG_H

#include <Arduino.h>

#ifdef __cplusplus
extern "C" {
#endif

void watchdog_init(void);
void watchdog_feed(void);

#ifdef __cplusplus
}
#endif

#endif
