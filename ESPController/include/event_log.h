#ifndef EVENT_LOG_H_
#define EVENT_LOG_H_

#pragma once

#include <stdint.h>
#include <limits.h>
#include <esp_http_server.h>

// A small log of state changes (not values sampled on a timer): which rule triggered or
// cleared and when, relay changes, errors/warnings appearing and going away, charge mode changes.
//
// Held as a fixed size ring buffer in RTC memory, the oldest entries are overwritten.
// It survives a software restart, an OTA update, a crash or a watchdog reset (protected by a
// magic number and a CRC), but is lost when the power is removed.
enum class EventType : uint8_t
{
  RuleTriggered = 1,
  RuleCleared = 2,
  RelayChanged = 3,
  ErrorSet = 4,
  ErrorCleared = 5,
  WarningSet = 6,
  WarningCleared = 7,
  ChargeModeChanged = 8,
  LogCleared = 9,
  // id = esp_reset_reason_t, value = start number since the log was created
  ControllerStart = 10
};

// Why a rule changed state, stored in EventEntry.arg for RuleTriggered/RuleCleared
enum class RuleChangeReason : uint8_t
{
  // Trigger value or hysteresis value was crossed
  Threshold = 0,
  // Forced off because there were no valid readings (modules missing/zero volt, no current
  // monitor readings, no external temperature sensor)
  NoValidData = 1,
  // All rules were reset, e.g. from the web page
  Reset = 2
};

// Stored in EventEntry.measured when there is no measured value (e.g. emergency stop, BMS error)
static constexpr int32_t EVENT_NO_MEASUREMENT = INT32_MIN;

// EventEntry.cause when no rule decided the relay state
static constexpr uint8_t EVENT_NO_RULE = 0xFF;

// 24 bytes
struct EventEntry
{
  // Seconds since 1970 (UTC) as reported by the controller clock at the time.  Not corrected
  // if the clock was not yet set by NTP, so early entries may carry a 1970 date: start and
  // uptime below still tell when they happened.
  uint32_t time;
  // Seconds since the controller started
  uint32_t uptime;
  // Start number the entry belongs to (low 16 bits of the start counter)
  uint16_t start;
  EventType type;
  // Rule number, relay number (zero based), error/warning code or new charge mode
  uint8_t id;
  // Relay: 1=on 0=off 2=pulsed (pulse relay).  Charge mode: previous mode.  Rules: RuleChangeReason
  uint8_t arg;
  // Relay: number of the rule that decided the new state, EVENT_NO_RULE = the default state
  // from the relay settings (no rule active for this relay)
  uint8_t cause;
  uint8_t spare[2];
  // Rules: the threshold (trigger value when triggered, hysteresis value when cleared)
  int32_t value;
  // Rules: the measured value that crossed the threshold (same unit as the threshold),
  // EVENT_NO_MEASUREMENT if there is none
  int32_t measured;
};

class EventLog
{
public:
  static const uint16_t CAPACITY = 50;

  // Call once, early in setup().  Keeps the log after a restart if it is intact, creates a new
  // one after a power loss, then adds a ControllerStart entry with the reset reason.
  void Init();

  // Safe to call from any task, never blocks.  Ignored until Init() has been called.
  void Add(EventType type, uint8_t id, uint8_t arg = 0, int32_t value = 0, int32_t measured = EVENT_NO_MEASUREMENT,
           uint8_t cause = EVENT_NO_RULE);

  // Compare the active error (or warning) codes with the previous call and record each code
  // that appeared (ErrorSet/WarningSet) or went away (ErrorCleared/WarningCleared).
  // Bit n of activeMask = code n is active.  The previous codes are kept with the log, so a
  // restart does not record codes again that were already active before it.
  // Only call from one task.
  void RecordErrors(uint32_t activeMask);
  void RecordWarnings(uint32_t activeMask);

  // Remove all events, a LogCleared entry is then added
  void Clear();

  // Output the events as JSON, newest first
  esp_err_t GenerateJSON(httpd_req_t *req, char buffer[], int bufferLenMax);
};

extern EventLog eventlog;

#endif
