/*
CAN bus transmit and receive tasks, the messages are built by the protocol specific files
*/

#define USE_ESP_IDF_LOG 1
static constexpr const char *const TAG = "diybms-can";

#include "canbus.h"
#include "controller.h"
#include "fake_cell_data.h"
#include "pylon_canbus.h"
#include "pylonforce_canbus.h"
#include "victron_canbus.h"
#include "driver/twai.h"

uint32_t canbus_messages_received = 0;
uint32_t canbus_messages_received_error = 0;
uint32_t canbus_messages_sent = 0;
uint32_t canbus_messages_failed_sent = 0;
int64_t canbus_last_305_message_time = 0;

/// ESP32 CAN bus status strings, used for periodic status reporting
static const char *ESP32_TWAI_STATUS_STRINGS[] = {
    "STOPPED",               // CAN_STATE_STOPPED
    "RUNNING",               // CAN_STATE_RUNNING
    "OFF / RECOVERY NEEDED", // CAN_STATE_BUS_OFF
    "RECOVERY UNDERWAY"      // CAN_STATE_RECOVERING
};

void _send_canbus_message(const uint32_t identifier, const uint8_t *buffer, const uint8_t length, const uint32_t flags)
{
  twai_message_t message;
  message.identifier = identifier;
  message.flags = flags;
  message.data_length_code = length;

  memcpy(&message.data, buffer, length);

#ifdef FAKE_CELL_DATA
  // Demo mode: no frame is sent, just block for a little while like the real driver does
  vTaskDelay(pdMS_TO_TICKS(FakeCanbus_TxDelayMs()));
  canbus_messages_sent++;
  return;
#endif

  // If there is a bus error, we attempt to recover it later, transmitted messages are lost, but this
  // isn't a problem, as they are repeated every few seconds.
  esp_err_t result = twai_transmit(&message, pdMS_TO_TICKS(250));

  if (result == ESP_OK)
  {
    // Everything normal/good
    // ESP_LOGD(TAG, "Sent CAN message 0x%x", identifier);
    // ESP_LOG_BUFFER_HEX_LEVEL(TAG, &message, sizeof(twai_message_t), esp_log_level_t::ESP_LOG_DEBUG);
    canbus_messages_sent++;
    return;
  }

  // Something failed....
  ESP_LOGE(TAG, "Failed to queue CANBUS message (0x%x)", result);
  canbus_messages_failed_sent++;

  twai_status_info_t status;
  twai_get_status_info(&status);

  ESP_LOGI(TAG, "CAN STATUS: rx-q:%d, tx-q:%d, rx-err:%d, tx-err:%d, arb-lost:%d, bus-err:%d, state: %s",
           status.msgs_to_rx, status.msgs_to_tx,
           status.rx_error_counter, status.tx_error_counter,
           status.arb_lost_count,
           status.bus_error_count,
           ESP32_TWAI_STATUS_STRINGS[status.state]);

  if (status.state == twai_state_t::TWAI_STATE_BUS_OFF)
  {
    // When the bus is OFF we need to initiate recovery, transmit is not possible when in this state.
    // Recovery appears to force it into STOPPED state
    ESP_LOGW(TAG, "Initiating recovery");
    twai_initiate_recovery();
  }
  else if (status.state == twai_state_t::TWAI_STATE_STOPPED)
  {
    // bus has stopped - restart it
    esp_err_t startresult = twai_start();
    ESP_LOGI(TAG, "Starting CANBUS %s", esp_err_to_name(startresult));
  }
  else if (status.state == twai_state_t::TWAI_STATE_RECOVERING)
  {
    // when the bus is in recovery mode transmit is not possible, so wait...
    vTaskDelay(pdMS_TO_TICKS(250));
  }
}

void send_canbus_message(const uint32_t identifier, const uint8_t *buffer, const uint8_t length)
{
  _send_canbus_message(identifier, buffer, length, TWAI_MSG_FLAG_NONE);
}
void send_ext_canbus_message(const uint32_t identifier, const uint8_t *buffer, const uint8_t length)
{
  _send_canbus_message(identifier, buffer, length, TWAI_MSG_FLAG_EXTD);
}

[[noreturn]] void canbus_tx(void *)
{
  for (;;)
  {
    // Delay 1 second
    vTaskDelay(pdMS_TO_TICKS(1000));

    if (mysettings.protocol == ProtocolEmulation::CANBUS_PYLONTECH)
    {
      // Pylon Tech Battery Emulation
      // https://github.com/PaulSturbo/DIY-BMS-CAN/blob/main/SEPLOS%20BMS%20CAN%20Protocoll%20V1.0.pdf
      // https://www.setfirelabs.com/green-energy/pylontech-can-reading-can-replication
      // https://github.com/juamiso/PYLON_EMU
      // https://www.studocu.com/row/document/abasyn-university/electronics-engineering/can-bus-protocol-pylon-low-voltage-v1/17205338

      /*
      PYLON TECH battery transmits these values....

      CAN ID – followed by 2 to 8 bytes of data:
      0x351 – 14 02 74 0E 74 0E CC 01 – Battery voltage + current limits
      0x355 – 1A 00 64 00 – State of Health (SOH) / State of Charge (SOC)
      0x356 – 4e 13 02 03 04 05 – Voltage / Current / Temp
      0x359 – 00 00 00 00 0A 50 4E – Protection & Alarm flags
      0x35C – C0 00 – Battery charge request flags
      0x35E – 50 59 4C 4F 4E 20 20 20 – Manufacturer name (“PYLON “)

      If you are watching the bus, you will also see a 0x305 ID message which is output by the inverter once per second.
*/
      pylon_message_351();
      vTaskDelay(pdMS_TO_TICKS(20));

      if (_controller_state == ControllerState::Running)
      {
        pylon_message_355();
        vTaskDelay(pdMS_TO_TICKS(20));
        pylon_message_356();
        vTaskDelay(pdMS_TO_TICKS(20));
      }
      pylon_message_359();
      vTaskDelay(pdMS_TO_TICKS(20));
      pylon_message_35c();
      vTaskDelay(pdMS_TO_TICKS(20));
      pylon_message_35e();
      // Delay a little whilst sending packets to give ESP32 some breathing room and not flood the CANBUS
      // vTaskDelay(pdMS_TO_TICKS(100));
    }
    else if (mysettings.protocol == ProtocolEmulation::CANBUS_PYLONFORCEH2)
    {
      pylonforce_handle_tx();
    }
    else if (mysettings.protocol == ProtocolEmulation::CANBUS_VICTRON)
    {
      // minimum CAN-IDs required for the core functionality are 0x351, 0x355, 0x356 and 0x35A.

      // 351 message must be sent at least every 3 seconds - or Victron will stop charge/discharge
      victron_message_351();

      // Delay a little whilst sending packets to give ESP32 some breathing room and not flood the CANBUS
      vTaskDelay(pdMS_TO_TICKS(100));

      // Advertise the diyBMS name on CANBUS
      victron_message_370_371();
      victron_message_35e();
      victron_message_35a();
      victron_message_372();
      victron_message_35f();

      vTaskDelay(pdMS_TO_TICKS(100));

      if (_controller_state == ControllerState::Running)
      {
        victron_message_355();
        victron_message_356();

        vTaskDelay(pdMS_TO_TICKS(100));

        // Detail about individual cells
        victron_message_373();
        victron_message_374_375_376_377();
      }
    }
  }
}

[[noreturn]] void canbus_rx(void *)
{
  for (;;)
  {
    while (mysettings.protocol == ProtocolEmulation::EMULATION_DISABLED || mysettings.protocol == ProtocolEmulation::RS485_PYLONTECH)
    {
      // Canbus is disbled, sleep until this changes....
      vTaskDelay(pdMS_TO_TICKS(2000));
    }

    // Wait for message to be received, up to 20 seconds
    twai_message_t message;
#ifdef FAKE_CELL_DATA
    // Demo mode: emulate the inverter sending us a message every so often
    vTaskDelay(pdMS_TO_TICKS(FAKE_CAN_RX_INTERVAL_MS));
    FakeCanbus_NextReceived(&message);
    esp_err_t res = ESP_OK;
#else
    esp_err_t res = twai_receive(&message, pdMS_TO_TICKS(20000));
#endif
    if (res == ESP_OK)
    {
      canbus_messages_received++;
      // ESP_LOGD(TAG, "CANBUS received message ID: %0x, DLC: %d, flags: %0x",message.identifier, message.data_length_code, message.flags);

      if (!(message.flags & TWAI_MSG_FLAG_RTR)) // we do not answer to Remote-Transmission-Requests
      {
        //        ESP_LOG_BUFFER_HEXDUMP(TAG, message.data, message.data_length_code, ESP_LOG_DEBUG);
        if (mysettings.protocol == ProtocolEmulation::CANBUS_PYLONFORCEH2)
        {
          pylonforce_handle_rx(&message);
        }
        else
        {
          // Remote inverter should send a 305 message every few seconds
          // for now, keep track of last message.
          // TODO: in future, add timeout/error condition to shut down
          if (message.identifier == 0x305)
          {
            canbus_last_305_message_time = esp_timer_get_time();
          }
        }
      }
    }
    else
    {
      /// ignore the timeout or do something
      ESP_LOGE(TAG, "CANBUS error %s", esp_err_to_name(res));
      canbus_messages_received_error++;
      ESP_LOGI(TAG, "CANBUS error count %u", canbus_messages_received_error);
    }
  }
}
