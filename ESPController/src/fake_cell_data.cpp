/*
Simulated cell module string for testing, only compiled when FAKE_CELL_DATA is defined.

Answers controller requests the way a string of healthy, resting LiFePO4 cell modules would:
  - the whole pack drifts slowly between about 3.28V and 3.36V per cell
  - every cell sits 0-25mV above the lowest, so the spread never exceeds 25mV
  - temperatures are a few degrees either side of room temperature
  - every reply arrives FAKE_SERIAL_ROUND_TRIP_MS after the request was "sent"

Not simulated: writing module settings (the request is acknowledged, but the
simulated modules always report the controller's own bypass settings).
*/

#ifdef FAKE_CELL_DATA

#define USE_ESP_IDF_LOG 1
static constexpr const char *const TAG = "diybms-fake";

#include <Arduino.h>
#include <math.h>
#include "defines.h"
#include "settings.h"
#include "crc16.h"
#include "PacketReceiveProcessor.h"
#include "fake_cell_data.h"
#include <esp_system.h>

#warning "FAKE_CELL_DATA is defined: this firmware generates simulated cell data and must NOT be used on a real battery"

extern uint8_t TotalNumberOfCells();
extern diybms_eeprom_settings mysettings;
extern QueueHandle_t reply_q_handle;
extern PacketReceiveProcessor receiveProc;

// Centre of the simulated drift and its size (mV), LiFePO4 is very flat between 3.28V and 3.36V
static constexpr float FAKE_CENTRE_MV = 3320.0F;
static constexpr float FAKE_DRIFT_MV = 40.0F;
// Seconds for one full drift cycle
static constexpr float FAKE_DRIFT_PERIOD_SECONDS = 600.0F;
// Largest difference between the highest and lowest cell
static constexpr uint16_t FAKE_MAX_SPREAD_MV = 25;

struct FakePending
{
  PacketStruct packet;
  TickType_t dueTick;
};

static QueueHandle_t fake_request_q = nullptr;

// Small, repeatable pseudo random number (so each cell keeps its own character)
static uint32_t hash32(uint32_t x)
{
  x ^= x >> 16;
  x *= 0x7feb352dU;
  x ^= x >> 15;
  x *= 0x846ca68bU;
  x ^= x >> 16;
  return x;
}

// Voltage of a cell right now: shared slow drift + fixed offset of 0..24mV + 0/1mV flicker
// so the highest and lowest cell never differ by more than FAKE_MAX_SPREAD_MV.
static uint16_t FakeCellVoltage(uint8_t cell)
{
  const float seconds = (float)millis() / 1000.0F;
  const uint16_t drift = (uint16_t)(FAKE_CENTRE_MV + FAKE_DRIFT_MV * sinf(2.0F * (float)M_PI * seconds / FAKE_DRIFT_PERIOD_SECONDS));
  const uint16_t fixedOffset = (uint16_t)(hash32(cell + 1) % FAKE_MAX_SPREAD_MV);
  const uint16_t flicker = (uint16_t)(hash32(((uint32_t)(millis() / 1000) << 8) + cell) & 1);
  return drift + fixedOffset + flicker;
}

static uint8_t FakeInternalTemp(uint8_t cell) { return (uint8_t)(20 + (hash32(cell + 100) % 8)); }
static uint8_t FakeExternalTemp(uint8_t cell) { return (uint8_t)(18 + (hash32(cell + 200) % 7)); }

// Fill in the reply for a request, as the modules in the string would
static void BuildReply(PacketStruct &p, const uint8_t totalModules)
{
  const uint8_t start = p.start_address;
  const uint8_t command = p.command & 0x0F;

  // Modules only answer for addresses that exist
  if (start >= totalModules)
  {
    // Nothing in the string processed the request, it comes back unchanged
    p.hops = totalModules;
    return;
  }

  // A packet carries at most maximum_cell_modules_per_packet modules
  uint8_t end = p.end_address;
  if (end >= totalModules)
    end = totalModules - 1;
  if (end - start >= maximum_cell_modules_per_packet)
    end = start + maximum_cell_modules_per_packet - 1;

  // Bit 7 = processed by a module, hops = number of modules the packet passed through
  p.command = command | 0x80;
  p.hops = totalModules;

  switch (command)
  {
  case COMMAND::ReadVoltageAndStatus:
    for (uint8_t m = start; m <= end; m++)
      p.moduledata[m - start] = FakeCellVoltage(m) & 0x1FFF;
    break;

  case COMMAND::ReadTemperature:
    for (uint8_t m = start; m <= end; m++)
      p.moduledata[m - start] = (uint16_t)((FakeInternalTemp(m) + 40) << 8) | (uint16_t)(FakeExternalTemp(m) + 40);
    break;

  case COMMAND::ReadBadPacketCounter:
  case COMMAND::ReadBalancePowerPWM:
  case COMMAND::ReadBalanceCurrentCounter:
    for (uint8_t m = start; m <= end; m++)
      p.moduledata[m - start] = 0;
    break;

  case COMMAND::ReadPacketReceivedCounter:
    for (uint8_t m = start; m <= end; m++)
      p.moduledata[m - start] = (uint16_t)(millis() / 1000);
    break;

  case COMMAND::ReadSettings:
  {
    FLOATUNION_t f;
    f.number = 4.40F; // LoadResistance
    p.moduledata[0] = f.word[0];
    p.moduledata[1] = f.word[1];
    f.number = 1.0F; // Calibration
    p.moduledata[2] = f.word[0];
    p.moduledata[3] = f.word[1];
    f.number = 2.0F; // mVPerADC
    p.moduledata[4] = f.word[0];
    p.moduledata[5] = f.word[1];
    // Match the controller so no mismatch warnings are raised
    p.moduledata[6] = mysettings.BypassOverTempShutdown;
    p.moduledata[7] = mysettings.BypassThresholdmV;
    p.moduledata[8] = 3950;    // Internal B coefficient
    p.moduledata[9] = 3950;    // External B coefficient
    p.moduledata[10] = 490;    // Board version
    p.moduledata[11] = 0;      // Code year/week
    p.moduledata[12] = 0;
    p.moduledata[13] = 0;
    p.moduledata[14] = 0;      // Code version (high)
    p.moduledata[15] = 0xFA4E; // Code version (low)
    break;
  }

  case COMMAND::ReadAdditionalSettings:
    p.moduledata[0] = 0; // Fan switch on temperature
    p.moduledata[1] = 0; // Relay min mV
    p.moduledata[2] = 0; // Relay range mV
    p.moduledata[3] = 0; // Parasite voltage mV
    p.moduledata[4] = 0; // Run away cell minimum mV
    p.moduledata[5] = 0; // Run away cell differential mV
    break;

  default:
    // Identify, resets, writes and Timing are acknowledged unchanged
    break;
  }
}

static void fake_serial_task(void *)
{
  for (;;)
  {
    FakePending item;
    if (xQueueReceive(fake_request_q, &item, portMAX_DELAY) != pdPASS)
      continue;

    // Wait out the simulated round trip
    const TickType_t now = xTaskGetTickCount();
    if ((int32_t)(item.dueTick - now) > 0)
      vTaskDelay(item.dueTick - now);

    const uint8_t total = TotalNumberOfCells();
    if (total == 0)
      continue;

    PacketStruct &p = item.packet;
    BuildReply(p, total);

    if ((p.command & 0x0F) == COMMAND::Timing)
    {
      // Same as the real receive handler, stamp the time the reply arrived
      const uint32_t t = millis();
      p.moduledata[2] = (t & 0xFFFF0000) >> 16;
      p.moduledata[3] = t & 0x0000FFFF;
    }

    p.crc = CRC16::CalculateArray((uint8_t *)&p, sizeof(PacketStruct) - 2);

    if (xQueueSendToBack(reply_q_handle, &p, pdMS_TO_TICKS(100)) != pdPASS)
    {
      ESP_LOGE(TAG, "Reply Q full");
    }
  }
}

void FakeSerial_Start()
{
  ESP_LOGW(TAG, "*** FAKE CELL DATA ENABLED - simulating %u cell modules, %ums round trip ***", TotalNumberOfCells(), (unsigned)FAKE_SERIAL_ROUND_TRIP_MS);

  // Start the comms watchdog healthy, boot (wifi etc) can take longer than its timeout
  receiveProc.packetLastReceivedMillisecond = (uint32_t)millis();

  fake_request_q = xQueueCreate(8, sizeof(FakePending));
  assert(fake_request_q);
  xTaskCreate(fake_serial_task, "fakeser", 3072, nullptr, 1, nullptr);
}

void FakeSerial_Transmit(const PacketStruct *request)
{
  FakePending item;
  memcpy(&item.packet, request, sizeof(PacketStruct));
  item.dueTick = xTaskGetTickCount() + pdMS_TO_TICKS(FAKE_SERIAL_ROUND_TRIP_MS);

  // Never drop a request, a missing reply would show as an out of sequence error
  if (xQueueSendToBack(fake_request_q, &item, pdMS_TO_TICKS(2000)) != pdPASS)
  {
    ESP_LOGE(TAG, "Fake request Q full, request dropped");
  }
}

uint32_t FakeCanbus_TxDelayMs()
{
  return FAKE_CAN_TX_DELAY_MS + (FAKE_CAN_TX_JITTER_MS > 0 ? (esp_random() % (FAKE_CAN_TX_JITTER_MS + 1)) : 0);
}

void FakeCanbus_NextReceived(twai_message_t *message)
{
  static uint8_t step = 0;

  memset(message, 0, sizeof(twai_message_t));
  message->data_length_code = 8;

  if (mysettings.protocol == ProtocolEmulation::CANBUS_PYLONFORCEH2)
  {
    // The inverter alternates asking for the equipment information and the ensemble information
    message->flags = TWAI_MSG_FLAG_EXTD;
    message->identifier = 0x4200;
    message->data[0] = (step++ & 1) ? 0x00 : 0x02;
  }
  else
  {
    // The inverter sends a 305 keep alive every second or so
    message->identifier = 0x305;
  }
}

#endif
