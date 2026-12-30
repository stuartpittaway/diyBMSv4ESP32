#ifndef DIYBMS_CURRENT_MONITOR_H_
#define DIYBMS_CURRENT_MONITOR_H_

#include <Arduino.h>
#include "defines.h"
#include "CurrentMonitorINA229.h"

// Onboard (INA229) current monitor
extern CurrentMonitorINA229 currentmon_internal;
// Latest readings from whichever current monitor is in use - see SharedDataLock
extern currentmonitoring_struct currentMonitor;

// Estimated time (seconds) to reach 100%, 20% and 10% state of charge
extern uint32_t time100;
extern uint32_t time20;
extern uint32_t time10;

void ResetCurrentMonitorReadings();

bool CurrentMonitorSetSOC(float newSOC);
bool CurrentMonitorResetDailyAmpHourCounters();
void CurrentMonitorSetBasicSettings(uint16_t shuntmv, uint16_t shuntmaxcur, uint16_t batterycapacity, float fullchargevolt, float tailcurrent, float chargeefficiency);
void CurrentMonitorSetAdvancedSettings(currentmonitoring_struct newvalues);
void CurrentMonitorSetRelaySettingsInternal(const currentmonitoring_struct &newvalues);
void CurrentMonitorSetRelaySettingsExternal(const currentmonitoring_struct &newvalues);

// Called by the RS485 tasks when new readings are available
void ProcessDIYBMSCurrentMonitorRegisterReply(const uint8_t *frame, uint8_t length);
void ProcessDIYBMSCurrentMonitorInternal();
#ifdef FAKE_CELL_DATA
void ProcessFakeCurrentMonitor();
#endif

#endif
