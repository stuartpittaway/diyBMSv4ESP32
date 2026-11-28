#ifndef EVENT_LOG_H_
#define EVENT_LOG_H_

#pragma once

#include <stdint.h>
#include <esp_http_server.h>

// A small log of state changes (not values sampled on a timer): which rule triggered or
// cleared and when, relay changes, errors/warnings appearing and going away, charge mode changes.
//
// Held in ordinary RAM as a fixed size ring buffer, the oldest entries are overwritten.
// It is lost on reboot by design.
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
  LogCleared = 9
};

// 12 bytes
struct EventEntry
{
  // Seconds since 1970 (UTC) as reported by the controller clock at the time.  Not corrected
  // if the clock was not yet set by NTP, so early entries may carry a 1970 date.
  uint32_t time;
  EventType type;
  // Rule number, relay number (zero based), error/warning code or new charge mode
  uint8_t id;
  // Relay: 1=on 0=off.  Charge mode: previous mode
  uint8_t arg;
  uint8_t reserved;
  // Rules: the threshold (trigger value when triggered, hysteresis value when cleared)
  int32_t value;
};

class EventLog
{
public:
  static const uint16_t CAPACITY = 50;

  // Safe to call from any task, never blocks
  void Add(EventType type, uint8_t id, uint8_t arg = 0, int32_t value = 0);

  // Remove all events, a LogCleared entry is then added
  void Clear();

  // Output the events as JSON, newest first
  esp_err_t GenerateJSON(httpd_req_t *req, char buffer[], int bufferLenMax);

private:
  EventEntry entries[CAPACITY];
  // Index the next event is written to
  uint16_t head = 0;
  // Number of valid entries, up to CAPACITY
  uint16_t count = 0;
};

extern EventLog eventlog;

#endif
