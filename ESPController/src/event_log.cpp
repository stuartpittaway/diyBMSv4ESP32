#define USE_ESP_IDF_LOG 1
static constexpr const char *const TAG = "diybms-events";

#include <Arduino.h>
#include <time.h>
#include <stdlib.h>
#include <string.h>
#include <stddef.h>
#include <esp_attr.h>
#include <esp_system.h>
#include <esp_rom_crc.h>
#include <esp_timer.h>
#include "event_log.h"
#include "Rules.h"

EventLog eventlog;

// Largest JSON text of one event, about 150 bytes are used today
static constexpr int EVENT_JSON_ENTRY_MAX = 256;

static_assert(sizeof(EventEntry) == 24, "EventEntry layout changed, check the padding and the comment in event_log.h");

// Everything that has to survive a restart lives in RTC memory.  RTC_NOINIT_ATTR is not
// cleared at start up, so a power loss leaves random data: magic and CRC catch that.
struct EventLogData
{
  uint32_t magic;
  // Index the next event is written to
  uint16_t head;
  // Number of valid entries, up to CAPACITY
  uint16_t count;
  // Counts up with every start, since the log was created
  uint32_t starts;
  // Error and warning codes active at the last RecordErrors()/RecordWarnings(), bit n = code n
  uint32_t errorMask;
  uint32_t warningMask;
  EventEntry entries[EventLog::CAPACITY];
  // Over all of the above
  uint32_t crc;
};

// The size of the whole log is part of the magic, so a firmware with a different layout
// (e.g. another CAPACITY or entry size) starts a new log instead of misreading the old one.
// Change the base value when the layout changes but the size stays the same.
static constexpr uint32_t EVENT_LOG_MAGIC = 0x45564C32 ^ ((uint32_t)sizeof(EventLogData) << 16);

static RTC_NOINIT_ATTR EventLogData s_log;

// Set by Init(), ordinary RAM so it is false at every start
static bool s_ready = false;

// Protects the ring buffer.  Held for one entry in (including a CRC over the whole log, about 1.2 KB)
// or one copy out, so keep it short and do not call Add() from a hot path or an ISR
static portMUX_TYPE event_log_mux = portMUX_INITIALIZER_UNLOCKED;

static uint32_t LogCrc()
{
  return esp_rom_crc32_le(0, (const uint8_t *)&s_log, offsetof(EventLogData, crc));
}

void EventLog::Init()
{
  const esp_reset_reason_t reason = esp_reset_reason();

  portENTER_CRITICAL(&event_log_mux);
  const bool intact = reason != ESP_RST_POWERON && s_log.magic == EVENT_LOG_MAGIC &&
                      s_log.head < CAPACITY && s_log.count <= CAPACITY && s_log.crc == LogCrc();
  if (!intact)
  {
    memset(&s_log, 0, sizeof(s_log));
    s_log.magic = EVENT_LOG_MAGIC;
  }
  s_log.starts++;
  s_log.crc = LogCrc();
  const uint32_t starts = s_log.starts;
  s_ready = true;
  portEXIT_CRITICAL(&event_log_mux);

  ESP_LOGI(TAG, "Event log %s, %u entries, start %u, reset reason %u", intact ? "kept" : "created",
           s_log.count, starts, (unsigned)reason);

  Add(EventType::ControllerStart, (uint8_t)reason, 0, (int32_t)starts);
}

void EventLog::Add(EventType type, uint8_t id, uint8_t arg, int32_t value, int32_t measured, uint8_t cause)
{
  if (!s_ready)
  {
    return;
  }

  EventEntry e;
  time_t now;
  time(&now);
  e.time = (uint32_t)now;
  e.uptime = (uint32_t)(esp_timer_get_time() / 1000000LL);
  e.type = type;
  e.id = id;
  e.arg = arg;
  e.cause = cause;
  e.spare[0] = 0;
  e.spare[1] = 0;
  e.value = value;
  e.measured = measured;

  portENTER_CRITICAL(&event_log_mux);
  e.start = (uint16_t)s_log.starts;
  s_log.entries[s_log.head] = e;
  s_log.head = (s_log.head + 1) % CAPACITY;
  if (s_log.count < CAPACITY)
  {
    s_log.count++;
  }
  s_log.crc = LogCrc();
  portEXIT_CRITICAL(&event_log_mux);
}

// Swap in the new mask and record each bit that changed.  Called on every rules run (every
// 3 seconds), so the RTC data and its CRC are only written when the mask really changed.
static void RecordMask(uint32_t &stored, uint32_t activeMask, EventType setType, EventType clearedType)
{
  // Only rules_task writes the masks, so reading without the lock is safe here
  const uint32_t previous = stored;
  if (previous == activeMask)
  {
    return;
  }

  portENTER_CRITICAL(&event_log_mux);
  stored = activeMask;
  s_log.crc = LogCrc();
  portEXIT_CRITICAL(&event_log_mux);

  const uint32_t changed = previous ^ activeMask;
  for (uint8_t code = 0; code < 32; code++)
  {
    if (changed & (1UL << code))
    {
      eventlog.Add((activeMask & (1UL << code)) ? setType : clearedType, code);
    }
  }
}

void EventLog::RecordErrors(uint32_t activeMask)
{
  if (s_ready)
  {
    RecordMask(s_log.errorMask, activeMask, EventType::ErrorSet, EventType::ErrorCleared);
  }
}

void EventLog::RecordWarnings(uint32_t activeMask)
{
  if (s_ready)
  {
    RecordMask(s_log.warningMask, activeMask, EventType::WarningSet, EventType::WarningCleared);
  }
}

void EventLog::Clear()
{
  portENTER_CRITICAL(&event_log_mux);
  s_log.head = 0;
  s_log.count = 0;
  s_log.crc = LogCrc();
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
  case EventType::RelayChanged:
    // The rule that switched the relay, empty for the default state
    if (e.cause <= MAXIMUM_RuleNumber)
      return Rules::RuleTextDescription.at(e.cause);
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
  n = s_log.count;
  // Oldest entry first
  uint16_t first = (s_log.head + CAPACITY - s_log.count) % CAPACITY;
  for (uint16_t i = 0; i < n; i++)
  {
    copy[i] = s_log.entries[(first + i) % CAPACITY];
  }
  portEXIT_CRITICAL(&event_log_mux);

  int used = snprintf(buffer, bufferLenMax, "{\"events\":[");
  httpd_resp_send_chunk(req, buffer, used);
  used = 0;

  // Newest first.  Each entry is formatted into its own small buffer first, so a long entry can
  // never write past the end of the response buffer, whatever fields or names are added later.
  for (int i = (int)n - 1; i >= 0; i--)
  {
    const EventEntry &e = copy[i];
    char entry[EVENT_JSON_ENTRY_MAX];
    int len = snprintf(entry, sizeof(entry),
                       "%s{\"t\":%u,\"s\":%u,\"up\":%u,\"ty\":%u,\"id\":%u,\"a\":%u,\"v\":%d,\"n\":\"%s\"",
                       (i == (int)n - 1) ? "" : ",",
                       (unsigned)e.time, (unsigned)e.start, (unsigned)e.uptime, (unsigned)e.type, (unsigned)e.id,
                       (unsigned)e.arg, (int)e.value, EventName(e));
    // Measured value, left out when there is none
    if (e.measured != EVENT_NO_MEASUREMENT && len < (int)sizeof(entry))
    {
      len += snprintf(&entry[len], sizeof(entry) - len, ",\"m\":%d", (int)e.measured);
    }
    // Relay: number of the rule that switched it, so the web page can show its own (translated) name
    if (e.type == EventType::RelayChanged && e.cause != EVENT_NO_RULE && len < (int)sizeof(entry))
    {
      len += snprintf(&entry[len], sizeof(entry) - len, ",\"c\":%u", (unsigned)e.cause);
    }
    if (len < (int)sizeof(entry))
    {
      len += snprintf(&entry[len], sizeof(entry) - len, "}");
    }

    if (len >= (int)sizeof(entry))
    {
      // Cannot happen with the current fields (about 150 bytes at most), but never send broken JSON
      ESP_LOGE(TAG, "Event entry too long for JSON (%d bytes)", len);
      len = snprintf(entry, sizeof(entry), "%s{\"t\":%u,\"ty\":%u,\"id\":%u,\"a\":%u,\"v\":0,\"n\":\"\"}",
                     (i == (int)n - 1) ? "" : ",", (unsigned)e.time, (unsigned)e.type, (unsigned)e.id,
                     (unsigned)e.arg);
    }

    // Send what we have when the entry and the closing "]}" would not fit any more
    if (used + len + 3 > bufferLenMax)
    {
      httpd_resp_send_chunk(req, buffer, used);
      used = 0;
    }
    memcpy(&buffer[used], entry, len);
    used += len;
  }

  used += snprintf(&buffer[used], bufferLenMax - used, "]}");
  httpd_resp_send_chunk(req, buffer, used);
  free(copy);

  // Zero length chunk indicates the end
  return httpd_resp_send_chunk(req, buffer, 0);
}
