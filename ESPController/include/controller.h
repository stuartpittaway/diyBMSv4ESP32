#ifndef DIYBMS_CONTROLLER_H_
#define DIYBMS_CONTROLLER_H_

// Shared state and functions which live in main.cpp, used by the files split out from it

#include <Arduino.h>
#include "defines.h"
#include "HAL_ESP32.h"
#include "Rules.h"

extern HAL_ESP32 hal;
extern Rules rules;
extern diybms_eeprom_settings mysettings;
extern avrprogramsettings _avrsettings;
extern ControllerState _controller_state;
extern RelayState previousRelayState[RELAY_TOTAL];

extern TaskHandle_t updatetftdisplay_task_handle;
extern TaskHandle_t rs485_rx_task_handle;
extern TaskHandle_t service_rs485_transmit_q_task_handle;

void SetControllerState(ControllerState newState);
void wake_up_tft(bool force);

#endif
