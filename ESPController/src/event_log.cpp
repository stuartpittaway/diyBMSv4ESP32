#define USE_ESP_IDF_LOG 1
static constexpr const char *const TAG = "diybms-events";

#include <Arduino.h>
#include <time.h>
#include <stdlib.h>
#include <string.h>
#include "event_log.h"
#include "Rules.h"

EventLog eventlog;

// Protects the ring buffer.  Only ever held for a few instructions (one entry in, or one copy out)
static portMUX_TYPE event_log_mux = portMUX_INITIALIZER_UNLOCKED;

void EventLog::Add(EventType type, uint8_t id, uint8_t arg, int32_t value)
{
  EventEntry e;
  time_t now;
  time(&now);
  e.time = (uint32_t)now;
  e.type = type;
  e.id = id;
  e.arg = arg;
  e.reserved = 0;
  e.value = value;

  portENTER_CRITICAL(&event_log_mux);
  entries[head] = e;
  head = (head + 1) % CAPACITY;
  if (count < CAPACITY)
  {
    count++;
  }
  portEXIT_CRITICAL(&event_log_mux);
}

void EventLog::Clear()
{
  portENTER_CRITICAL(&event_log_mux);
  head = 0;
  count = 0;
  portEXIT_CRITICAL(&event_log_mux);

  Add(EventType::LogCleared, 0);
}

// Name for the event, from the same tables the rest of the firmware uses
static const char *EventName(const EventEntry &e)
{
  switch (e.type)
  {
  case EventType::RuleTriggered:
  case EventType::RuleCleared:
    if (e.id <= MAXIMUM_RuleNumber)
      return Rules::RuleTextDescription.at(e.id);
    break;
  case EventType::ErrorSet:
  case EventType::ErrorCleared:
    if (e.id <= MAXIMUM_InternalErrorCode)
      return Rules::InternalErrorCodeDescription.at(e.id);
    break;
  case EventType::WarningSet:
  case EventType::WarningCleared:
    if (e.id <= MAXIMUM_InternalWarningCode)
      return Rules::InternalWarningCodeDescription.at(e.id);
    break;
  default:
    break;
  }
  return "";
}

esp_err_t EventLog::GenerateJSON(httpd_req_t *req, char buffer[], int bufferLenMax)
{
  // Take a copy so the lock is held for as short a time as possible
  auto copy = (EventEntry *)malloc(CAPACITY * sizeof(EventEntry));
  if (copy == nullptr)
  {
    return httpd_resp_send_500(req);
  }

  uint16_t n;
  portENTER_CRITICAL(&event_log_mux);
  n = count;
  // Oldest entry first
  uint16_t first = (head + CAPACITY - count) % CAPACITY;
  for (uint16_t i = 0; i < n; i++)
  {
    copy[i] = entries[(first + i) % CAPACITY];
  }
  portEXIT_CRITICAL(&event_log_mux);

  int used = snprintf(buffer, bufferLenMax, "{\"events\":[");
  httpd_resp_send_chunk(req, buffer, used);
  used = 0;

  // Newest first
  for (int i = (int)n - 1; i >= 0; i--)
  {
    const EventEntry &e = copy[i];
    used += snprintf(&buffer[used], bufferLenMax - used,
                     "%s{\"t\":%u,\"ty\":%u,\"id\":%u,\"a\":%u,\"v\":%d,\"n\":\"%s\"}",
                     (i == (int)n - 1) ? "" : ",",
                     (unsigned)e.time, (unsigned)e.type, (unsigned)e.id, (unsigned)e.arg, (int)e.value, EventName(e));

    // Send what we have once there is not room for another entry
    if (used > bufferLenMax - 160)
    {
      httpd_resp_send_chunk(req, buffer, used);
      used = 0;
    }
  }

  used += snprintf(&buffer[used], bufferLenMax - used, "]}");
  httpd_resp_send_chunk(req, buffer, used);
  free(copy);

  // Zero length chunk indicates the end
  return httpd_resp_send_chunk(req, buffer, 0);
}
