/*

 ____  ____  _  _  ____  __  __  ___    _  _  __
(  _ \(_  _)( \/ )(  _ \(  \/  )/ __)  ( \/ )/. |
 )(_) )_)(_  \  /  ) _ < )    ( \__ \   \  /(_  _)
(____/(____) (__) (____/(_/\/\_)(___/    \/   (_)

  (c) 2017 to 2022 Stuart Pittaway

  This is the code for the ESP32 controller - it talks to the V4.X cell modules over isolated serial bus

  This code runs on ESP32 DEVKIT-C and compiles with VS CODE and PLATFORM IO environment.

  Unless you are making code changes, please use the pre-compiled version from GITHUB instead.
*/

#if defined(ESP8266)
#error ESP8266 is not supported by this code
#endif

#define USE_ESP_IDF_LOG 1
static constexpr const char *const TAG = "diybms";


#include "esp_log.h"
#include "esp_netif.h"
#include "esp_eth.h"
#include "esp_ota_ops.h"
#include "esp_flash_partitions.h"
#include "esp_partition.h"
#include "nvs_flash.h"
#include "nvs.h"
extern "C"
{
#include "esp_core_dump.h"
}

#include <Arduino.h>

// #define PACKET_LOGGING_RECEIVE
// #define PACKET_LOGGING_SEND
// #define RULES_LOGGING

#include "FS.h"
#include "LittleFS.h"

#include "time.h"
#include <esp_ipc.h>
#include <esp_wifi.h>
#include <esp_bt.h>

// Libraries for SD card
#include "SD.h"
#include "driver/gpio.h"
#include "driver/adc.h"
#include <driver/uart.h>
#include <esp_http_server.h>
#include <esp_sntp.h>
#include <SerialEncoder.h>

#include <ArduinoJson.h>
#include "defines.h"
#include "HAL_ESP32.h"
#include "Rules.h"
#include "settings.h"
#include "avrisp_programmer.h"
#include "tft.h"
#include "influxdb.h"
#include "mqtt.h"
#include "fake_cell_data.h"

#include <SPI.h>
#include "CurrentMonitorINA229.h"

#include "history.h"
#include "event_log.h"

// Parts of the controller which have been split out of this file
#include "controller.h"
#include "wifi_network.h"
#include "sdcard_logging.h"
#include "current_monitor.h"
#include "rs485_modbus.h"
#include "canbus.h"

extern void randomCharacters(char *value, int length);

HAL_ESP32 hal;

volatile bool emergencyStop = false;

History history = History();

// Screen variables in tft.cpp
extern bool _tft_screen_available;
extern uint8_t tftsleep_timer;
extern volatile bool _screen_awake;
extern bool force_tft_wake;
extern TimerHandle_t tftwake_timer;
extern void tftwakeup(TimerHandle_t xTimer);

// HTTPD server handle in webserver.cpp
extern httpd_handle_t _myserver;

// Published rules snapshot, read by every other task (CAN/RS485 inverter, web, MQTT, TFT...)
Rules rules;
// Private working copy, only ever touched by rules_task (via ProcessRules).
// Rule outcomes, charging mode and timers persist here between cycles.
static Rules rules_working;
// Guards "rules" and "currentMonitor" whilst new values are copied in - see SharedDataLock
SemaphoreHandle_t shared_data_mutex = nullptr;

// Task notification bits sent to rules_task to request state changes from other tasks
#define RULES_NOTIFY_RESET_RULES 0x01
#define RULES_NOTIFY_RESET_CHARGEMODE 0x02

extern TaskHandle_t rule_task_handle;

void RequestRulesReset()
{
  if (rule_task_handle != nullptr)
  {
    xTaskNotify(rule_task_handle, RULES_NOTIFY_RESET_RULES, eNotifyAction::eSetBits);
  }
}
void RequestChargingModeReset()
{
  if (rule_task_handle != nullptr)
  {
    xTaskNotify(rule_task_handle, RULES_NOTIFY_RESET_CHARGEMODE, eNotifyAction::eSetBits);
  }
}

diybms_eeprom_settings mysettings;
uint8_t TotalNumberOfCells() { return mysettings.totalNumberOfBanks * mysettings.totalNumberOfSeriesModules; }

RelayState previousRelayState[RELAY_TOTAL];
bool previousRelayPulse[RELAY_TOTAL];

volatile enumInputState InputState[INPUTS_TOTAL];

TimerHandle_t led_off_timer;
TimerHandle_t pulse_relay_off_timer;

TaskHandle_t sdcardlog_task_handle = nullptr;
// One task writes the output status log to the SD card and publishes rule state over MQTT,
// triggered by the OUTPUT_EVENT_ notification bits (see output_events_task)
TaskHandle_t output_events_task_handle = nullptr;
TaskHandle_t avrprog_task_handle = nullptr;
TaskHandle_t enqueue_task_handle = nullptr;
TaskHandle_t transmit_task_handle = nullptr;
TaskHandle_t replyqueue_task_handle = nullptr;
TaskHandle_t lazy_task_handle = nullptr;
TaskHandle_t rule_task_handle = nullptr;

TaskHandle_t updatetftdisplay_task_handle = nullptr;
TaskHandle_t periodic_task_handle = nullptr;
TaskHandle_t interrupt_task_handle = nullptr;
TaskHandle_t rs485_tx_task_handle = nullptr;
TaskHandle_t rs485_rx_task_handle = nullptr;
TaskHandle_t service_rs485_transmit_q_task_handle = nullptr;
TaskHandle_t canbus_tx_task_handle = nullptr;
TaskHandle_t canbus_rx_task_handle = nullptr;

// This large array holds all the information about the modules
CellModuleInfo cmi[maximum_controller_cell_modules];

avrprogramsettings _avrsettings;

QueueHandle_t request_q_handle;
QueueHandle_t reply_q_handle;

#include "crc16.h"
#include "settings.h"

#include "PacketRequestGenerator.h"
#include "PacketReceiveProcessor.h"
#include "webserver.h"

PacketRequestGenerator prg = PacketRequestGenerator();
PacketReceiveProcessor receiveProc = PacketReceiveProcessor();

// Memory to hold in and out serial buffer
uint8_t SerialPacketReceiveBuffer[2 * sizeof(PacketStruct)];

SerialEncoder myPacketSerial;

uint16_t sequence = 0;

ControllerState _controller_state = ControllerState::Unknown;

void LED(uint8_t bits)
{
  hal.Led(bits);
}

void wake_up_tft(bool force)
{
  // Wake up the display
  if (tftwake_timer != nullptr)
  {
    force_tft_wake = force;
    if (xTimerStart(tftwake_timer, pdMS_TO_TICKS(50)) != pdPASS)
    {
      ESP_LOGE(TAG, "TFT wake timer error");
    }
  }
}

[[noreturn]] void avrprog_task(void *param)
{
  for (;;)
  {
    // Wait until this task is triggered
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    wake_up_tft(true);

    // TODO: This needs to be passed into this as a parameter
    avrprogramsettings *s;
    s = (avrprogramsettings *)param;

    ESP_LOGD(TAG, "AVR inprogress=%i", s->inProgress);
    ESP_LOGI(TAG, "AVR setting e=%02X h=%02X l=%02X mcu=%08X file=%s", s->efuse, s->hfuse, s->lfuse, s->mcu, s->filename);

    // Now we load the file into program array, from LITTLEFS (SPIFF)
    if (LittleFS.exists(s->filename))
    {
      File binaryfile = LittleFS.open(s->filename);

      s->programsize = binaryfile.size();

      // Reserve the SPI bus for programming purposes
      if (hal.GetVSPIMutex())
      {
        // This will block for the 6 seconds it takes to program ATTINY841...
        // although AVRISP_PROGRAMMER will call the watchdog to prevent reboots

        auto starttime = millis();

        auto isp = AVRISP_PROGRAMMER(hal.VSPI_Ptr(), GPIO_NUM_0, false, VSPI_SCK);

        ESP_LOGI(TAG, "Programming AVR");

        s->progresult = isp.ProgramAVRDevice(&tftdisplay_avrprogrammer_progress, s->mcu, s->programsize, binaryfile, s->lfuse, s->hfuse, s->efuse);
        s->duration = (uint32_t)(millis() - starttime);

        // Return VSPI to default speed/settings
        hal.ConfigureVSPI();

        hal.ReleaseVSPIMutex();

        if (s->progresult == AVRISP_PROGRAMMER_RESULT::SUCCESS)
        {
          ESP_LOGI(TAG, "Success");
        }
        else
        {
          ESP_LOGE(TAG, "Failed %i", s->progresult);
        }

        binaryfile.close();
      }
      else
      {
        s->progresult = AVRISP_PROGRAMMER_RESULT::OTHER_FAILURE;
        ESP_LOGE(TAG, "Unable to obtain Mutex");
      }
    }
    else
    {
      s->progresult = AVRISP_PROGRAMMER_RESULT::OTHER_FAILURE;
      ESP_LOGE(TAG, "AVR file not found %s", s->filename);
    }

    s->inProgress = false;

    // Refresh the display, after programming is complete
    xTaskNotify(updatetftdisplay_task_handle, 0x00, eNotifyAction::eNoAction);
  } // end for
}

// Switch the LED off (triggered by timer on 100ms delay)
void ledoff(const TimerHandle_t)
{
  LED(RGBLED::OFF);
}

void ProcessTCA6408Input_States(uint8_t v)
{
  // P0=A
  InputState[0] = (v & B00000001) == 0 ? enumInputState::INPUT_LOW : enumInputState::INPUT_HIGH;
  // P1=B
  InputState[1] = (v & B00000010) == 0 ? enumInputState::INPUT_LOW : enumInputState::INPUT_HIGH;
  // P2=C
  InputState[2] = (v & B00000100) == 0 ? enumInputState::INPUT_LOW : enumInputState::INPUT_HIGH;
  // P3=D
  InputState[3] = (v & B00001000) == 0 ? enumInputState::INPUT_LOW : enumInputState::INPUT_HIGH;
}

void ProcessTCA9534Input_States(uint8_t v)
{
  // P4= J13 PIN 1 = WAKE UP TFT FOR DISPLAYS WITHOUT TOUCH
  // Also SW1 on V4.4 boards
  InputState[4] = (v & B00010000) == 0 ? enumInputState::INPUT_LOW : enumInputState::INPUT_HIGH;
  // P6 = spare I/O (on PCB pin)
  // Also SW2 on V4.4 boards
  InputState[5] = (v & B01000000) == 0 ? enumInputState::INPUT_LOW : enumInputState::INPUT_HIGH;
  // P7 = Emergency Stop
  InputState[6] = (v & B10000000) == 0 ? enumInputState::INPUT_LOW : enumInputState::INPUT_HIGH;

  // Emergency Stop (J1) has triggered
  if (InputState[6] == enumInputState::INPUT_LOW)
  {
    emergencyStop = true;
  }

  if (InputState[4] == enumInputState::INPUT_LOW)
  {
    // LEFT BUTTON PUSH
    // Wake screen on pin going low (SW1 on V4.4 boards)
    if (_screen_awake)
    {
      PageBackward();
    }
    else
    {
      wake_up_tft(false);
    }
  }
  if (InputState[5] == enumInputState::INPUT_LOW)
  {
    // RIGHT BUTTON PUSH
    // Wake screen on pin going low (SW1 on V4.4 boards)
    if (_screen_awake)
    {
      PageForward();
    }
    else
    {
      wake_up_tft(false);
    }
  }
}

// Handles interrupt requests raised by ESP32 ISR routines
[[noreturn]] void interrupt_task(void *)
{
  uint32_t ulInterruptStatus;

  for (;;)
  {
    // ULONG_MAX
    xTaskNotifyWait(0, ULONG_MAX, &ulInterruptStatus, portMAX_DELAY);

    if ((ulInterruptStatus & ISRTYPE::TCA6416A) != 0x00)
    {
      ESP_LOGD(TAG, "tca6416a_isr");

      // Emulate both 9534 and 6408 being installed by mimicking the
      // registers and processing the status as needed.
      hal.ReadTCA6416InputRegisters();

      // Read ports
      // The 9534 deals with internal LED outputs and spare IO on J10
      ProcessTCA9534Input_States(hal.LastTCA9534APWRValue());
      // Read ports A/B/C/D inputs (on TCA6408)
      ProcessTCA6408Input_States(hal.LastTCA6408Value());
    }

    if ((ulInterruptStatus & ISRTYPE::TCA6408A) != 0x00)
    {
      ESP_LOGD(TAG, "tca6408_isr");
      // Read ports A/B/C/D inputs (on TCA6408)
      ProcessTCA6408Input_States(hal.ReadTCA6408InputRegisters());
    }

    if ((ulInterruptStatus & ISRTYPE::TCA9534) != 0x00)
    {
      ESP_LOGD(TAG, "tca9534_isr");
      // Read ports
      // The 9534 deals with internal LED outputs and spare IO on J10
      ProcessTCA9534Input_States(hal.ReadTCA9534InputRegisters());
    }
  }
}

void IRAM_ATTR InterruptTrigger(ISRTYPE isrvalue)
{
  if (interrupt_task_handle != nullptr)
  {
    auto wokenTask = pdFALSE;
    xTaskNotifyFromISR(interrupt_task_handle, isrvalue, eNotifyAction::eSetBits, &wokenTask);
    if (wokenTask == pdTRUE)
    {
      portYIELD_FROM_ISR(wokenTask);
    }
  }
}

// Triggered when TCA6416A INT pin goes LOW
// Found on V4.4 controller PCB's onwards
void IRAM_ATTR TCA6416AInterrupt()
{
  InterruptTrigger(ISRTYPE::TCA6416A);
}
// Triggered when TCA6408 INT pin goes LOW
void IRAM_ATTR TCA6408Interrupt()
{
  InterruptTrigger(ISRTYPE::TCA6408A);
}
// Triggered when TCA9534A INT pin goes LOW
void IRAM_ATTR TCA9534AInterrupt()
{
  InterruptTrigger(ISRTYPE::TCA9534);
}

const char *packetType(uint8_t cmd)
{
  switch (cmd)
  {
  case COMMAND::ResetBadPacketCounter:
    return "ResetC";
  case COMMAND::ReadVoltageAndStatus:
    return "RdVolt";
  case COMMAND::Identify:
    return "Ident";
  case COMMAND::ReadTemperature:
    return "RdTemp";
  case COMMAND::ReadBadPacketCounter:
    return "RdBadPkC";
  case COMMAND::ReadSettings:
    return "RdSettin";
  case COMMAND::WriteSettings:
    return "WriteSet";
  case COMMAND::ReadBalancePowerPWM:
    return "RdBalanc";
  case COMMAND::Timing:
    return "Timing";
  case COMMAND::ReadBalanceCurrentCounter:
    return "Current";
  case COMMAND::ReadPacketReceivedCounter:
    return "PktRvd";
  case COMMAND::ResetBalanceCurrentCounter:
    return "ResBal";
  case COMMAND::ReadAdditionalSettings:
    return "RdAddt";
  case COMMAND::WriteAdditionalSettings:
    return "WrAddt";
  default:
    return " ??????   ";
  }
}

void dumpPacketToDebug(char indicator, const PacketStruct *buffer)
{
  // Filter on some commands
  // if ((buffer->command & 0x0F) != COMMAND::Timing)    return;

  ESP_LOGD(TAG, "%c %02X-%02X H:%02X C:%02X SEQ:%04X CRC:%04X %s",
           indicator,
           buffer->start_address,
           buffer->end_address,
           buffer->hops,
           buffer->command,
           buffer->sequence,
           buffer->crc,
           packetType(buffer->command & 0x0F));

  // ESP_LOG_BUFFER_HEX("packet", &(buffer->moduledata[0]), sizeof(buffer->moduledata), ESP_LOG_DEBUG);
}

const char *ControllerStateString(ControllerState value)
{
  switch (value)
  {
  case ControllerState::PowerUp:
    return "PowerUp";
  case ControllerState::NoWifiConfiguration:
    return "NoWIFI";
  case ControllerState::Stabilizing:
    return "Stabilizing";
  case ControllerState::Running:
    return "Running";
  case ControllerState::Unknown:
    return "Unknown";
  }

  return "?";
}

void SetControllerState(ControllerState newState)
{
  if (_controller_state != newState)
  {
    ESP_LOGI(TAG, "** Controller changed state from %s to %s **", ControllerStateString(_controller_state), ControllerStateString(newState));

    _controller_state = newState;

    switch (_controller_state)
    {
    case ControllerState::PowerUp:
      // Purple during start up, don't use the LED as thats not setup at this state
      hal.Led(RGBLED::Purple);
      break;
    case ControllerState::Stabilizing:
      LED(RGBLED::Yellow);
      break;
    case ControllerState::NoWifiConfiguration:
      LED(RGBLED::White);
      break;
    case ControllerState::Running:
      LED(RGBLED::Green);
      break;
    case ControllerState::Unknown:
      // Do nothing
      break;
    }
  }
}

uint16_t minutesSinceMidnight()
{
  struct tm timeinfo;
  // Don't use the default timeout, it blocks for 5 seconds when the clock isn't set (no NTP),
  // which would delay every run of the rules
  if (!getLocalTime(&timeinfo, 1))
  {
    return 0;
  }
  else
  {
    return ((uint16_t)timeinfo.tm_hour * 60) + (uint16_t)timeinfo.tm_min;
  }
}

[[noreturn]] void replyqueue_task(void *)
{
  for (;;)
  {
    if (reply_q_handle != nullptr)
    {
      PacketStruct ps;
      if (xQueueReceive(reply_q_handle, &ps, portMAX_DELAY) == pdPASS)
      {
#if defined(PACKET_LOGGING_RECEIVE)
// Process decoded incoming packet
// dumpPacketToDebug('R', &ps);
#endif

        if (!receiveProc.ProcessReply(&ps))
        {
          // Error blue
          LED(RGBLED::Blue);

          ESP_LOGE(TAG, "Packet Failed");

          // SERIAL_DEBUG.print(F("*FAIL*"));
          // dumpPacketToDebug('F', &ps);
        }
      }
    }
  }
}

void onPacketReceived()
{
  PacketStruct ps;
  memcpy(&ps, SerialPacketReceiveBuffer, sizeof(PacketStruct));

  if ((ps.command & 0x0F) == COMMAND::Timing)
  {
    // Timestamp at the earliest possible moment
    auto t = millis();
    ps.moduledata[2] = (t & 0xFFFF0000) >> 16;
    ps.moduledata[3] = t & (uint32_t)0x0000FFFF;
    // Ensure CRC is correct
    ps.crc = CRC16::CalculateArray((uint8_t *)&ps, sizeof(PacketStruct) - 2);
  }

  if (xQueueSendToBack(reply_q_handle, &ps, (TickType_t)100) != pdPASS)
  {
    ESP_LOGE(TAG, "Reply Q full");
  }

  // ESP_LOGI(TAG,"Reply Q length %i",replyQueue.getCount());
}

[[noreturn]] void transmit_task(void *)
{
  for (;;)
  {
    PacketStruct transmitBuffer;
    if (request_q_handle != nullptr)
    {
      if (xQueueReceive(request_q_handle, &transmitBuffer, portMAX_DELAY) == pdPASS)
      {

        sequence++;
        transmitBuffer.sequence = sequence;

        if (transmitBuffer.command == COMMAND::Timing)
        {
          // Timestamp at the last possible moment
          auto t = millis();
          transmitBuffer.moduledata[0] = (t & 0xFFFF0000) >> 16;
          transmitBuffer.moduledata[1] = t & (uint32_t)0x0000FFFF;
        }

        transmitBuffer.crc = CRC16::CalculateArray((uint8_t *)&transmitBuffer, sizeof(PacketStruct) - 2);
#ifdef FAKE_CELL_DATA
        // Test builds: answer from the simulated module string instead of the serial port
        FakeSerial_Transmit(&transmitBuffer);
#else
        myPacketSerial.sendBuffer((byte *)&transmitBuffer);
#endif

        // Output the packet we just transmitted to debug console
        // #if defined(PACKET_LOGGING_SEND)
        //      dumpPacketToDebug('S', &transmitBuffer);
        // #endif
      }

      // Delay based on comms speed, ensure the first module has time to process and clear the request
      // before sending another packet
      uint16_t delay_ms = 900;

      if (mysettings.baudRate == 10000)
      {
        delay_ms = 350;
      }
      else if (mysettings.baudRate == 9600)
      {
        delay_ms = 450;
      }
      else if (mysettings.baudRate == 5000)
      {
        delay_ms = 700;
      }

      // Delay whilst cell module processes request
      vTaskDelay(pdMS_TO_TICKS(delay_ms));
    }
  }
}

// Runs the rules and populates rule_outcome array with true/false for each rule
// Rules based on module parameters/readings like voltage and temperature
// are only processed once every module has returned at least 1 reading/communication
// ProcessRules builds its results in the private "rules_working" copy, then publishes
// a complete snapshot to the shared "rules" object (see PublishRules).
// Other tasks must never see "rules" part way through being recalculated.
static void PublishRules()
{
  // Copying the object is quick (a few hundred bytes), so readers are never blocked for long
  SharedDataLock lock;
  rules = rules_working;
}

// Record errors and warnings appearing and going away in the event log.  Rule and charge mode
// changes are recorded where they happen (Rules::setRuleStatus / setChargingMode), but the errors
// and warnings are cleared and set again on every rules run, so the event log compares them with
// the previous run (kept across a restart).  Only called from rules_task.
static void RecordErrorAndWarningEvents()
{
  static_assert(MAXIMUM_InternalErrorCode < 32, "error codes must fit in a 32 bit mask");
  static_assert(MAXIMUM_InternalWarningCode < 32, "warning codes must fit in a 32 bit mask");

  uint32_t errors = 0;
  // Index zero is "no error"/"no warning"
  for (uint8_t i = 1; i <= MAXIMUM_InternalErrorCode; i++)
  {
    if (rules_working.ErrorCodes.at(i) != InternalErrorCode::NoError)
    {
      errors |= 1UL << i;
    }
  }

  uint32_t warnings = 0;
  for (uint8_t i = 1; i <= MAXIMUM_InternalWarningCode; i++)
  {
    if (rules_working.WarningCodes.at(i) != InternalWarningCode::NoWarning)
    {
      warnings |= 1UL << i;
    }
  }

  eventlog.RecordErrors(errors);
  eventlog.RecordWarnings(warnings);
}

void ProcessRules()
{
  // Apply any state changes requested by other tasks (e.g. web server) to the working copy
  // Read and clear any pending request bits, without waiting
  uint32_t notifybits = 0;
  xTaskNotifyWait(0, UINT32_MAX, &notifybits, 0);

  if (notifybits & RULES_NOTIFY_RESET_RULES)
  {
    rules_working.resetAllRules();
  }
  if (notifybits & RULES_NOTIFY_RESET_CHARGEMODE)
  {
    rules_working.setChargingMode(ChargingMode::standard);
  }

  // Take a consistent copy of the current monitor readings to use for this whole calculation
  // Static to save stack, this is only ever called from rules_task
  static currentmonitoring_struct cm_snapshot;
  {
    SharedDataLock lock;
    cm_snapshot = currentMonitor;
  }

  rules_working.ClearValues();
  rules_working.ClearWarnings();
  rules_working.ClearErrors();

  // BMSError is decided during this run and applied once, so it only changes (and is only
  // recorded in the event log) when its value really changes
  bool bmsError = false;

  auto totalConfiguredModules = TotalNumberOfCells();
  if (totalConfiguredModules > maximum_controller_cell_modules)
  {
    // System is configured with more than maximum modules - abort!
    rules_working.SetError(InternalErrorCode::TooManyModules);
  }

  if (receiveProc.totalModulesFound > 0 && receiveProc.totalModulesFound != totalConfiguredModules)
  {
    // Found more or less modules than configured for
    rules_working.SetError(InternalErrorCode::ModuleCountMismatch);
  }

  // Communications error...
  if (receiveProc.HasCommsTimedOut())
  {
    rules_working.SetError(InternalErrorCode::CommunicationsError);
    bmsError = true;

    // A module may have been swapped, forget the cached settings so they are read again
    for (uint8_t i = 0; i < maximum_controller_cell_modules; i++)
    {
      cmi[i].settingsCached = false;
      cmi[i].voltageSinceSettings = false;
    }
  }

  if (rules_working.ruleOutcome(Rule::EmergencyStop))
  {
    rules_working.SetError(InternalErrorCode::ErrorEmergencyStop);
  }

  // Raise error is the current shunt stops responding for over 45 seconds
  if (mysettings.currentMonitoringEnabled)
  {
    auto secondsSinceLastMessage = (int64_t)((esp_timer_get_time() - cm_snapshot.timestamp) / 1000000);
    if (secondsSinceLastMessage > 45)
    {
      rules_working.SetError(InternalErrorCode::CommunicationsError);
      bmsError = true;
    }
  }

  rules_working.highestBankRange = 0;
  rules_working.numberOfBalancingModules = 0;
  uint8_t cellid = 0;
  for (uint8_t bank = 0; bank < mysettings.totalNumberOfBanks; bank++)
  {
    for (uint8_t i = 0; i < mysettings.totalNumberOfSeriesModules; i++)
    {
      rules_working.ProcessCell(bank, cellid, &cmi[cellid], mysettings.cellmaxmv);

      if (cmi[cellid].valid && cmi[cellid].settingsCached)
      {

        if (cmi[cellid].BypassThresholdmV != mysettings.BypassThresholdmV)
        {
          rules_working.SetWarning(InternalWarningCode::ModuleInconsistantBypassVoltage);
        }

        if (cmi[cellid].BypassOverTempShutdown != mysettings.BypassOverTempShutdown)
        {
          rules_working.SetWarning(InternalWarningCode::ModuleInconsistantBypassTemperature);
        }

        if (cmi[cellid].inBypass)
        {
          rules_working.numberOfBalancingModules++;
        }

        if (cmi[0].settingsCached && cmi[cellid].CodeVersionNumber != cmi[0].CodeVersionNumber)
        {
          // Do all the modules have the same version of code as module zero?
          rules_working.SetWarning(InternalWarningCode::ModuleInconsistantCodeVersion);
        }

        if (cmi[0].settingsCached && cmi[cellid].BoardVersionNumber != cmi[0].BoardVersionNumber)
        {
          // Do all the modules have the same hardware revision?
          rules_working.SetWarning(InternalWarningCode::ModuleInconsistantBoardRevision);
        }
      }

      cellid++;
    }
    rules_working.ProcessBank(bank);
  }

  rules_working.CalculateChargingMode(&mysettings, &cm_snapshot);
  // Need to call these even if Dynamic is switched off, as it seeds the internal variables with the correct values
  rules_working.CalculateDynamicChargeVoltage(&mysettings, cmi);
  rules_working.CalculateDynamicChargeCurrent(&mysettings);

  if (mysettings.loggingEnabled && !_sd_card_installed && !_avrsettings.programmingModeEnabled)
  {
    rules_working.SetWarning(InternalWarningCode::LoggingEnabledNoSDCard);
  }

  if (_avrsettings.programmingModeEnabled)
  {
    rules_working.SetWarning(InternalWarningCode::AVRProgrammingMode);
  }

  if (rules_working.invalidModuleCount > 0)
  {
    // Some modules are not yet valid
    rules_working.SetError(InternalErrorCode::WaitingForModulesToReply);
  }

  if (_controller_state == ControllerState::Running && rules_working.zeroVoltageModuleCount > 0)
  {
    rules_working.SetError(InternalErrorCode::ZeroVoltModule);
    bmsError = true;
  }

  rules_working.setRuleStatus(Rule::BMSError, bmsError);

  rules_working.RunRules(
      mysettings.rulevalue,
      mysettings.rulehysteresis,
      emergencyStop,
      minutesSinceMidnight(),
      &cm_snapshot);

  if (rules_working.moduleHasExternalTempSensor == false)
  {
    // NoExternalTempSensor
    rules_working.SetWarning(InternalWarningCode::NoExternalTempSensor);
  }

  if (mysettings.protocol != ProtocolEmulation::EMULATION_DISABLED)
  {
    if (!rules_working.IsChargeAllowed(&mysettings))
    {
      // Charge prevented
      rules_working.SetWarning(InternalWarningCode::ChargePrevented);
    }
    if (!rules_working.IsDischargeAllowed(&mysettings))
    {
      // Discharge prevented
      rules_working.SetWarning(InternalWarningCode::DischargePrevented);
    }
  }

  // Calculation complete - make the new results visible to other tasks.
  // Do this before the controller can move into "Running" state, so the inverter
  // tasks never see Running with a stale snapshot.
  PublishRules();

  RecordErrorAndWarningEvents();

  if (_controller_state == ControllerState::Stabilizing)
  {
    // Check for zero volt modules - not a problem whilst we are in stabilizing start up mode
    if (rules_working.zeroVoltageModuleCount == 0 && rules_working.invalidModuleCount == 0)
    {
      // Every module has been read and they all returned a voltage move to running state
      SetControllerState(ControllerState::Running);
    }
  }

  if (rules_working.ruleOutcome(Rule::EmergencyStop))
  {
    // Lowest 3 bits are RGB led GREEN/RED/BLUE
    LED(RGBLED::Red);
  }

  if (rules_working.numberOfActiveErrors > 0 || rules_working.WarningCodes.at(InternalWarningCode::AVRProgrammingMode) != InternalWarningCode::NoWarning)
  {
    // We have active errors, or AVR programming mode is enabled
    ESP_LOGI(TAG, "Active errors=%u", rules_working.numberOfActiveErrors);

    // Wake up the screen, this will also trigger it to update the display
    wake_up_tft(true);
  }
}

void pulse_relay_off(const TimerHandle_t)
{
  bool retry = false;

  for (int8_t y = 0; y < RELAY_TOTAL; y++)
  {
    if (previousRelayPulse[y])
    {
      // We now need to rapidly turn off the relay after a fixed period of time (pulse mode)
      // However we leave the relay and previousRelayState looking like the relay has triggered (it has!)
      // to prevent multiple pulses being sent on each rule refresh
      if (hal.SetOutputState(y, RelayState::RELAY_OFF) == ESP_OK)
      {
        previousRelayPulse[y] = false;
      }
      else
      {
        ESP_LOGE(TAG, "Relay %i pulse off failed, will retry", y);
        retry = true;
      }
    }
  }

  if (retry)
  {
    // Try again after another timer period (never block inside a timer callback)
    if (xTimerStart(pulse_relay_off_timer, 0) != pdPASS)
    {
      ESP_LOGE(TAG, "Pulse timer start error");
    }
    return;
  }

  // Fire task to record state of outputs to SD Card
  xTaskNotify(output_events_task_handle, OUTPUT_EVENT_SDCARD, eSetBits);
}

[[noreturn]] void rules_task(void *)
{
  for (;;)
  {
    // 3 seconds
    vTaskDelay(pdMS_TO_TICKS(3000));

    // Run the rules
    ProcessRules();

    RelayState relay[RELAY_TOTAL];
    // Rule that decided the state of each relay, for the event log
    uint8_t relayCause[RELAY_TOTAL];

    // Set defaults based on configuration
    for (int8_t y = 0; y < RELAY_TOTAL; y++)
    {
      relay[y] = mysettings.rulerelaydefault[y] == RELAY_ON ? RELAY_ON : RELAY_OFF;
      relayCause[y] = EVENT_NO_RULE;
    }

    // Test the rules (in reverse order)
    for (int8_t n = RELAY_RULES - 1; n >= 0; n--)
    {
      if (rules_working.ruleOutcome((Rule)n) == true)
      {
        for (int8_t y = 0; y < RELAY_TOTAL; y++)
        {
          // Dont change relay if its set to ignore/X
          if (mysettings.rulerelaystate[n][y] != RELAY_X)
          {
            // Rules are tested in reverse order, so the lowest rule number wins
            relayCause[y] = (uint8_t)n;
            if (mysettings.rulerelaystate[n][y] == RELAY_ON)
            {
              relay[y] = RELAY_ON;
            }
            else
            {
              relay[y] = RELAY_OFF;
            }
          }
        }
      }
    }

    uint8_t changes = 0;
    bool firePulse = false;
    for (int8_t n = 0; n < RELAY_TOTAL; n++)
    {
      if (previousRelayState[n] != relay[n])
      {
        ESP_LOGI(TAG, "Set relay %i=%i", n, relay[n] == RelayState::RELAY_ON ? 1 : 0);

        // This would be better if we worked out the bit pattern first and then just submitted that as a single i2c read/write transaction
        const bool relayWritten = hal.SetOutputState(n, relay[n]) == ESP_OK;

        if (mysettings.relaytype[n] == RELAY_PULSE)
        {
          // Even if the write reported a failure the relay may have switched, so always end the pulse
          previousRelayPulse[n] = true;
          firePulse = true;
          ESP_LOGI(TAG, "Relay %i PULSED", n);
        }

        if (!relayWritten)
        {
          // Leave previousRelayState alone, so this is tried again on the next loop
          ESP_LOGE(TAG, "Relay %i write failed, will retry", n);
          continue;
        }

        changes++;

        // Record the previous state of the relay, to use on the next loop to prevent chatter
        previousRelayState[n] = relay[n];

        if (mysettings.relaytype[n] != RELAY_PULSE)
        {
          eventlog.Add(EventType::RelayChanged, n, relay[n] == RelayState::RELAY_ON ? 1 : 0, 0,
                       EVENT_NO_MEASUREMENT, relayCause[n]);
        }
        else if (relay[n] == RelayState::RELAY_ON)
        {
          // A pulse relay only gives a short pulse when it changes to on, pulse_relay_off()
          // switches the output off again a moment later.  The change back to off does nothing
          // at the output, so it is not recorded.
          eventlog.Add(EventType::RelayChanged, n, 2, 0, EVENT_NO_MEASUREMENT, relayCause[n]);
        }
      }
    }

    if (firePulse)
    {
      // Fire timer to switch off relay in a few ms
      if (xTimerStart(pulse_relay_off_timer, 10) != pdPASS)
      {
        ESP_LOGE(TAG, "Pulse timer start error");
      }
    }

    if (changes)
    {
      // Fire task to record state of outputs to SD Card
      xTaskNotify(output_events_task_handle, OUTPUT_EVENT_SDCARD, eSetBits);
    }

    if (changes || rules_working.anyRuleTriggered())
    {
      // A rule is TRUE or relay state has changed, so MQTT report it...
      xTaskNotify(output_events_task_handle, OUTPUT_EVENT_MQTT_RULES, eSetBits);
    }
  }
}

// This task periodically adds requests to the queue
// to schedule reading data from the cell modules
// The actual serial comms is handled by the transmit task
[[noreturn]] void enqueue_task(void *)
{
  for (;;)
  {
    vTaskDelay(pdMS_TO_TICKS(mysettings.interpacketgap));

    LED(RGBLED::Green);

    // Fire timer to switch off LED in a few ms
    if (xTimerStart(led_off_timer, 5) != pdPASS)
    {
      ESP_LOGE(TAG, "Timer start error");
    }

    uint16_t i = 0;
    auto max = TotalNumberOfCells();
    uint8_t startmodule = 0;

    while (i < max)
    {
      uint8_t endmodule = (startmodule + maximum_cell_modules_per_packet) - 1;

      // Limit to number of modules we have configured
      if (endmodule > max)
      {
        endmodule = max - 1;
      }

      // Request voltage, but if queue is full, sleep and try again (other threads will reduce the queue)
      prg.sendCellVoltageRequest(startmodule, endmodule);
      // Same for temperature
      prg.sendCellTemperatureRequest(startmodule, endmodule);

      // If any module is in bypass then request PWM reading for whole bank
      for (uint8_t m = startmodule; m <= endmodule; m++)
      {
        if (cmi[m].inBypass)
        {
          prg.sendReadBalancePowerRequest(startmodule, endmodule);
          // We only need 1 reading for whole bank
          break;
        }
      }

      // Move to the next bank
      startmodule = endmodule + 1;
      i += maximum_cell_modules_per_packet;
    }
  }
}

[[noreturn]] void periodic_task(void *)
{
  uint8_t countdown_influx = mysettings.influxdb_loggingFreqSeconds;
  uint8_t countdown_mqtt1 = 5;
  uint8_t countdown_mqtt2 = 25;

  for (;;)
  {
    // Delay 1 second
    vTaskDelay(pdMS_TO_TICKS(1000));

    countdown_influx--;
    countdown_mqtt1--;
    countdown_mqtt2--;

    if (tftsleep_timer > 0)
    {
      // Timer can get to 0
      tftsleep_timer--;

      IncreaseDelayCounter();
    }

    // ESP_LOGI(TAG, "mqtt1=%u, mqtt2=%u, influx=%u, tftsleep=%u",countdown_mqtt1,countdown_mqtt2,countdown_influx,tftsleep_timer);

    // 5 seconds
    if (countdown_mqtt1 == 0)
    {
      mqtt1(&currentMonitor, &rules);
      countdown_mqtt1 = 5;
    }

    // 25 seconds
    if (countdown_mqtt2 == 0)
    {
      mqtt2(&receiveProc, &prg, prg.queueLength(), &rules);

      // Trigger mqtt3 as well (on a periodic schedule)
      xTaskNotify(output_events_task_handle, OUTPUT_EVENT_MQTT_RULES, eSetBits);

      countdown_mqtt2 = 25;
    }

    // Influxdb - Variable interval
    if (countdown_influx == 0)
    {
      countdown_influx = mysettings.influxdb_loggingFreqSeconds;

      if (mysettings.influxdb_enabled && wifi_isconnected && rules.invalidModuleCount == 0 && _controller_state == ControllerState::Running && rules.ruleOutcome(Rule::BMSError) == false)
      {
        ESP_LOGI(TAG, "Influx task");
        influx_task_action();
      }
    }

    if (_screen_awake && tftsleep_timer == 0 &&
        (WhatScreenToDisplay() != ScreenTemplateToDisplay::Error && WhatScreenToDisplay() != ScreenTemplateToDisplay::AVRProgrammer))
    {
      // Screen off
      tftsleep();
    }
  }
}

void CalculateStateOfHealth(diybms_eeprom_settings *settings)
{
  float batcap_mah = 1000.0F * settings->nominalbatcap;

  // Avoid divide by zero (NaN/infinity) if the capacity or expected cycle count is not set
  if (batcap_mah <= 0.0F || settings->soh_lifetime_battery_cycles == 0)
  {
    ESP_LOGW(TAG, "State of health not calculated, nominal capacity or lifetime cycles is zero");
    settings->soh_estimated_battery_cycles = 0;
    settings->soh_percent = 100.0F;
    return;
  }

  float in = (float)settings->soh_total_milliamphour_in / batcap_mah;
  float out = (float)settings->soh_total_milliamphour_out / batcap_mah;
  // Take worst case number of cycles
  float cycles = max(in, out);

  settings->soh_estimated_battery_cycles = (uint16_t)round(cycles);

  settings->soh_percent = 100.0F - ((100.0F - settings->soh_eol_capacity) * (cycles / (float)settings->soh_lifetime_battery_cycles));

  ESP_LOGI(TAG, "State of health calc %f %, estimated cycles=%f", settings->soh_percent, cycles);
}

// Do activities which are not critical to the system like background loading of config, or updating timing results etc.
[[noreturn]] void lazy_tasks(void *)
{
  int year_day = -1;
  time_t snapshot_time = 0;

  for (;;)
  {
    // TODO: Perhaps this should be based on some improved logic - based on number of modules in system?
    //  Delay 5.5 seconds

    // ESP_LOGI(TAG, "Sleep");
    auto delay_ticks = pdMS_TO_TICKS(5500);
    vTaskDelay(delay_ticks);

    // Task 1
    ESP_LOGI(TAG, "Task 1");
    //  Send a "ping" message through the cells to get a round trip time
    prg.sendTimingRequest();

    // Check if clock has rolled over to next day, this won't fire exactly on midnight
    // but should be within 0-20 seconds of it.
    if (sntp_enabled())
    {
      time_t now;
      time(&now);
      struct tm timeinfo;
      localtime_r(&now, &timeinfo);

      // Wait for SNTP to get a valid date/time
      if (timeinfo.tm_year > 70)
      {
        // Has day rolled over?
        if (year_day != timeinfo.tm_yday)
        {

          mysettings.soh_total_milliamphour_out += currentMonitor.modbus.daily_milliamphour_out;
          mysettings.soh_total_milliamphour_in += currentMonitor.modbus.daily_milliamphour_in;

          SaveConfiguration(&mysettings);

          CalculateStateOfHealth(&mysettings);

          // Reset the current monitor at midnight (ish)
          CurrentMonitorResetDailyAmpHourCounters();

          for (uint8_t i = 0; i < maximum_controller_cell_modules; i++)
          {
            resetModuleMinMaxVoltage(i);
          }
        }
        year_day = timeinfo.tm_yday;

        // Has clock rolled over for snaps?
        if (snapshot_time != 0 && now > snapshot_time)
        {
          char strftime_buf[64];
          strftime(strftime_buf, sizeof(strftime_buf), "%c", &timeinfo);
          ESP_LOGI(TAG, "Snap timer: %s", strftime_buf);

          history.SnapshotHistory(now, &rules, &currentMonitor);
          snapshot_time = 0;
        }

        if (snapshot_time == 0)
        {
          // Calculate the next time to do a snapshot in 30 minutes
          snapshot_time = (now - (now % 1800)) + 1800;
        }
      }
    }

    // Sleep between sections to give the ESP a chance to do other stuff
    vTaskDelay(delay_ticks);

    // Task 2
    ESP_LOGI(TAG, "Task 2");
    //  Find modules that don't have settings cached and request them
    for (uint8_t m = 0; m < TotalNumberOfCells(); m++)
    {
      if (cmi[m].valid)
      {
        if (cmi[m].settingsCached == false)
        {
          // This will block if the queue length is reached
          prg.sendGetSettingsRequest(m);
        }
        else
        {
          if (cmi[m].BoardVersionNumber == 490 && cmi[m].FanSwitchOnTemperature == 0)
          {
            // 490=All in one 16S board, which has additional configuration options
            prg.sendGetAdditionalSettingsRequest(m);
          }
        }
      }
    }

    // Sleep between sections to give the ESP a chance to do other stuff
    vTaskDelay(delay_ticks);

    // Task 3
    //  Send these requests to all banks of modules
    uint8_t i = 0;
    uint8_t max = TotalNumberOfCells();

    uint8_t startmodule = 0;

    while (i < max)
    {
      uint8_t endmodule = (startmodule + maximum_cell_modules_per_packet) - 1;

      // Limit to number of modules we have configured
      if (endmodule > max)
      {
        endmodule = max - 1;
      }

      ESP_LOGD(TAG, "Task 3, s=%i e=%i", startmodule, endmodule);
      prg.sendReadBalanceCurrentCountRequest(startmodule, endmodule);
      prg.sendReadPacketsReceivedRequest(startmodule, endmodule);
      prg.sendReadBadPacketCounter(startmodule, endmodule);

      // Delay per bank/loop
      vTaskDelay(delay_ticks);

      // Move to the next bank
      startmodule = endmodule + 1;
      i += maximum_cell_modules_per_packet;
    } // end while

  } // end for
}

static void tft_interrupt_attach(void *)
{
  attachInterrupt(TOUCH_IRQ, TFTScreenTouchInterrupt, FALLING);
}

struct log_level_t
{
  const char *tag;
  esp_log_level_t level;
};

// Default log levels to use for various components.
const std::array<log_level_t, 29> log_levels =
    {
        log_level_t{.tag = "*", .level = ESP_LOG_DEBUG},
        {.tag = "wifi", .level = ESP_LOG_WARN},
        {.tag = "dhcpc", .level = ESP_LOG_WARN},
        {.tag = "diybms", .level = ESP_LOG_DEBUG},
        {.tag = "diybms-wifi", .level = ESP_LOG_DEBUG},
        {.tag = "diybms-sdcard", .level = ESP_LOG_DEBUG},
        {.tag = "diybms-curmon", .level = ESP_LOG_DEBUG},
        {.tag = "diybms-rs485", .level = ESP_LOG_DEBUG},
        {.tag = "diybms-can", .level = ESP_LOG_DEBUG},
        {.tag = "diybms-avrisp", .level = ESP_LOG_INFO},
        {.tag = "diybms-hal", .level = ESP_LOG_INFO},
        {.tag = "diybms-influxdb", .level = ESP_LOG_INFO},
        {.tag = "diybms-rx", .level = ESP_LOG_INFO},
        {.tag = "diybms-tx", .level = ESP_LOG_INFO},
        {.tag = "diybms-rules", .level = ESP_LOG_DEBUG},
        {.tag = "diybms-softap", .level = ESP_LOG_INFO},
        {.tag = "diybms-tft", .level = ESP_LOG_WARN},
        {.tag = "diybms-victron", .level = ESP_LOG_INFO},
        {.tag = "diybms-webfuncs", .level = ESP_LOG_INFO},
        {.tag = "diybms-webpost", .level = ESP_LOG_INFO},
        {.tag = "diybms-webreq", .level = ESP_LOG_INFO},
        {.tag = "diybms-web", .level = ESP_LOG_INFO},
        {.tag = "diybms-set", .level = ESP_LOG_INFO},
        {.tag = "diybms-mqtt", .level = ESP_LOG_INFO},
        {.tag = "diybms-ctrl", .level = ESP_LOG_INFO},
        {.tag = "diybms-pylon", .level = ESP_LOG_INFO},
        {.tag = "diybms-pyforce", .level = ESP_LOG_INFO},
        {.tag = "curmon", .level = ESP_LOG_INFO},
        {.tag = "diybms-pylon485", .level = ESP_LOG_DEBUG}
      };

// Mark running firmware as ok/valid.
// Believe this is also duplicated into ArduinoESP32 library/runtime
extern "C" void confirmFirmwareIsValid()
{
  const esp_partition_t *running = esp_ota_get_running_partition();
  esp_ota_img_states_t ota_state;
  if (esp_ota_get_state_partition(running, &ota_state) == ESP_OK)
  {
    if (ota_state == ESP_OTA_IMG_PENDING_VERIFY)
    {
      // Validate image some how, then call:
      ESP_LOGI(TAG, "esp_ota_mark_app_valid_cancel_rollback");
      esp_ota_mark_app_valid_cancel_rollback();
      // If needed: esp_ota_mark_app_invalid_rollback_and_reboot();
    }
  }
}

void resumeTasksAfterFirmwareUpdateFailure()
{
  vTaskResume(updatetftdisplay_task_handle);
  vTaskResume(avrprog_task_handle);
  vTaskResume(sdcardlog_task_handle);
  vTaskResume(output_events_task_handle);
  vTaskResume(rs485_tx_task_handle);
  vTaskResume(service_rs485_transmit_q_task_handle);
  vTaskResume(canbus_tx_task_handle);
  vTaskResume(transmit_task_handle);
  vTaskResume(lazy_task_handle);
  vTaskResume(canbus_rx_task_handle);
}
void suspendTasksDuringFirmwareUpdate()
{
  vTaskSuspend(updatetftdisplay_task_handle);
  vTaskSuspend(avrprog_task_handle);
  vTaskSuspend(sdcardlog_task_handle);
  vTaskSuspend(output_events_task_handle);
  vTaskSuspend(rs485_tx_task_handle);
  vTaskSuspend(service_rs485_transmit_q_task_handle);
  vTaskSuspend(canbus_tx_task_handle);
  vTaskSuspend(transmit_task_handle);
  vTaskSuspend(lazy_task_handle);
  vTaskSuspend(canbus_rx_task_handle);
}

void setup()
{
  esp_chip_info_t chip_info;

  // Configure log levels
  for (auto log : log_levels)
  {
    esp_log_level_set(log.tag, log.level);
  }

  esp_chip_info(&chip_info);

  ESP_LOGI(TAG, R"(

               _          __
  _|  o       |_)  |\/|  (_
 (_|  |  \/   |_)  |  |  __)
         /

CONTROLLER - ver:%s commit %s
ESP32 Chip model = %u, Rev %u, Cores=%u, Features=%u)",
           GIT_VERSION, COMMIT_DATE_TIME,
           chip_info.model, chip_info.revision, chip_info.cores, chip_info.features);

  esp_core_dump_init();

  // Before anything can add events: keeps the log of the previous run after a restart/crash
  eventlog.Init();

  BuildHostname();
  hal.ConfigurePins();
  hal.ConfigureI2C(TCA6408Interrupt, TCA9534AInterrupt, TCA6416AInterrupt);
  hal.ConfigureVSPI();

  confirmFirmwareIsValid();

  _avrsettings.inProgress = false;
  _avrsettings.programmingModeEnabled = false;

  // See if we can get a sensible reading from the TFT touch chip XPT2046
  // if we can, then a screen is fitted, so enable it
  // Touch is on VSPI bus
  _tft_screen_available = hal.IsScreenAttached();
  SetControllerState(ControllerState::PowerUp);
  init_tft_display();
  hal.Led(0);

  InitializeNVS();

  if (!LittleFS.begin(false))
  {
    ESP_LOGE(TAG, "LittleFS mount failed, did you upload file system image?");
    hal.Halt(RGBLED::White);
  }

  ESP_LOGI(TAG, "LittleFS mounted, total=%u, used=%u", LittleFS.totalBytes(), LittleFS.usedBytes());

  mountSDCard();

  // consoleConfigurationCheck needs to be after SD card mount, as it attempts to remove wifi.json if it exists
  consoleConfigurationCheck();

  // Retrieve the EEPROM WIFI settings
  bool EepromConfigValid = LoadWiFiConfig();

  // Now compare the WIFI settings with any potential JSON files on the SDCARD (those override)
  if (LoadWiFiConfigFromSDCard(EepromConfigValid))
  {
    // We need to reload the configuration, as it was updated...
    EepromConfigValid = LoadWiFiConfig();
  }

  // Pre configure the array
  memset(&cmi, 0, sizeof(cmi));
  for (uint8_t i = 0; i < maximum_controller_cell_modules; i++)
  {
    clearModuleValues(i);
  }

  history.Clear();

  shared_data_mutex = xSemaphoreCreateMutex();
  assert(shared_data_mutex);

  rules_working.resetAllRules();
  rules = rules_working;

  LoadConfiguration(&mysettings);
  ValidateConfiguration(&mysettings);

  if (strlen(mysettings.homeassist_apikey) == 0)
  {
    // Generate new key
    memset(&mysettings.homeassist_apikey, 0, sizeof(mysettings.homeassist_apikey));
    randomCharacters(mysettings.homeassist_apikey, sizeof(mysettings.homeassist_apikey) - 1);
    saveConfiguration();
  }
  ESP_LOGI(TAG, "homeassist_apikey=%s", mysettings.homeassist_apikey);

  if (!EepromConfigValid)
  {
    // We don't have a valid WIFI configuration, so force terminal based setup
    TerminalBasedWifiSetup();
  }

  // Check and configure internal current monitor (if it exists)
  if (hal.GetVSPIMutex())
  {
    if (currentmon_internal.Initialise(hal.VSPI_Ptr(), INA229_CHIPSELECT))
    {
      ESP_LOGI(TAG, "Onboard/internal current monitoring chip available");

      currentmon_internal.Configure(
          mysettings.currentMonitoring_shuntmv,
          mysettings.currentMonitoring_shuntmaxcur,
          mysettings.currentMonitoring_batterycapacity,
          mysettings.currentMonitoring_fullchargevolt,
          mysettings.currentMonitoring_tailcurrent,
          mysettings.currentMonitoring_chargeefficiency,
          mysettings.currentMonitoring_shuntcal,
          mysettings.currentMonitoring_temperaturelimit,
          mysettings.currentMonitoring_overvoltagelimit,
          mysettings.currentMonitoring_undervoltagelimit,
          mysettings.currentMonitoring_overcurrentlimit,
          mysettings.currentMonitoring_undercurrentlimit,
          mysettings.currentMonitoring_overpowerlimit,
          mysettings.currentMonitoring_shunttempcoefficient,
          mysettings.currentMonitoring_tempcompenabled);

      currentmon_internal.DefaultSOC();

      uint32_t in;
      uint32_t out;
      if (GetStateOfCharge(&in, &out))
      {
        currentmon_internal.SetSOCByMilliAmpCounter(in, out);
      }

      // Time of the last full charge and the most mAh used since then (only saved once a full charge has been seen)
      uint32_t lastFullCharge;
      uint32_t maxUsed;
      if (GetFullChargeInfo(&lastFullCharge, &maxUsed))
      {
        currentmon_internal.SetFullChargeInfo(lastFullCharge, maxUsed);
      }

      currentmon_internal.TakeReadings();

      CalculateStateOfHealth(&mysettings);
    }
    else
    {
      ESP_LOGI(TAG, "Onboard/internal current monitoring chip not installed");
    }
    hal.ReleaseVSPIMutex();
  }

  rules_working.setChargingMode(ChargingMode::standard);
  // No other tasks are running yet, so publish directly
  rules = rules_working;

  // Switch CAN chip TJA1051T/3 ON
  hal.CANBUSEnable(true);
  hal.ConfigureCAN(mysettings.canbusbaud);

  // Serial pins IO2/IO32
  SERIAL_DATA.begin(mysettings.baudRate, SERIAL_8N1, 2, 32); // Serial for comms to modules

  myPacketSerial.begin(&SERIAL_DATA, &onPacketReceived, sizeof(PacketStruct), SerialPacketReceiveBuffer, sizeof(SerialPacketReceiveBuffer));

  SetupRS485();

  // Create queue for transmit, each request could be MAX_SEND_RS485_PACKET_LENGTH bytes long, depth of 3 items
  rs485_transmit_q_handle = xQueueCreate(3, MAX_SEND_RS485_PACKET_LENGTH);
  assert(rs485_transmit_q_handle);

  request_q_handle = xQueueCreate(30, sizeof(PacketStruct));
  assert(request_q_handle);
  prg.setQueueHandle(request_q_handle);

  reply_q_handle = xQueueCreate(4, sizeof(PacketStruct));
  assert(reply_q_handle);

#ifdef FAKE_CELL_DATA
  FakeSerial_Start();
#endif

  led_off_timer = xTimerCreate("LEDOFF", pdMS_TO_TICKS(100), pdFALSE, (void *)1, &ledoff);
  assert(led_off_timer);

  pulse_relay_off_timer = xTimerCreate("PULSE", pdMS_TO_TICKS(250), pdFALSE, (void *)2, &pulse_relay_off);
  assert(pulse_relay_off_timer);

  tftwake_timer = xTimerCreate("TFTWAKE", pdMS_TO_TICKS(50), pdFALSE, (void *)3, &tftwakeup);
  assert(tftwake_timer);

  // Increased tftupd from 2000 to 2450 due to strange bug on rev3 ESP32 chips
  xTaskCreate(updatetftdisplay_task, "tftupd", 2962, nullptr, 0, &updatetftdisplay_task_handle);
  xTaskCreate(avrprog_task, "avrprog", 2450, &_avrsettings, configMAX_PRIORITIES - 3, &avrprog_task_handle);

  // High priority task
  xTaskCreate(interrupt_task, "int", 2050, nullptr, configMAX_PRIORITIES - 1, &interrupt_task_handle);
  xTaskCreate(sdcardlog_task, "sdlog", 3800, nullptr, 0, &sdcardlog_task_handle);
  xTaskCreate(output_events_task, "outev", 3200, nullptr, 0, &output_events_task_handle);

  xTaskCreate(rs485_tx, "485_TX", 3196, nullptr, 1, &rs485_tx_task_handle);
  xTaskCreate(rs485_rx, "485_RX", 2940, nullptr, 1, &rs485_rx_task_handle);
  xTaskCreate(service_rs485_transmit_q, "485_Q", 2750, nullptr, 1, &service_rs485_transmit_q_task_handle);
  xTaskCreate(canbus_tx, "CAN_Tx", 3328, nullptr, 1, &canbus_tx_task_handle);
  xTaskCreate(canbus_rx, "CAN_Rx", 2950, nullptr, 1, &canbus_rx_task_handle);
  xTaskCreate(transmit_task, "Tx", 1950, nullptr, configMAX_PRIORITIES - 3, &transmit_task_handle);
  xTaskCreate(replyqueue_task, "rxq", 3584, nullptr, configMAX_PRIORITIES - 2, &replyqueue_task_handle);
  xTaskCreate(lazy_tasks, "lazyt", 3268, nullptr, 0, &lazy_task_handle);

  // Set relay defaults
  for (auto y = 0; y < RELAY_TOTAL; y++)
  {
    // If the write fails use RELAY_X (unknown), so rules_task sets the relay on its first run
    const bool relayWritten = hal.SetOutputState(y, mysettings.rulerelaydefault[y]) == ESP_OK;
    previousRelayState[y] = relayWritten ? mysettings.rulerelaydefault[y] : RelayState::RELAY_X;
  }
  // Fire task to record state of outputs to SD Card
  xTaskNotify(output_events_task_handle, OUTPUT_EVENT_SDCARD, eSetBits);

  // We have just started...
  SetControllerState(ControllerState::Stabilizing);

  // Only run these after we have wifi...
  xTaskCreate(enqueue_task, "enqueue", 1836, nullptr, configMAX_PRIORITIES / 2, &enqueue_task_handle);
  xTaskCreate(rules_task, "rules", 3400, nullptr, configMAX_PRIORITIES - 5, &rule_task_handle);
  xTaskCreate(periodic_task, "period", 3362, nullptr, 0, &periodic_task_handle);

  // Start the wifi and connect to access point
  wifi_init_sta();

  if (_tft_screen_available)
  {
    ESP_LOGI(TAG, "TFT screen is INSTALLED");
    // Only attach, if device is fitted otherwise false triggers may occur
    // Touch screen IRQ (GPIO_NUM_36) is active LOW (XPT2046 chip)
    ESP_ERROR_CHECK(esp_ipc_call_blocking(PRO_CPU_NUM, tft_interrupt_attach, nullptr));
  }
  else
  {
    ESP_LOGI(TAG, "TFT screen is NOT installed");
  }

  // Force Refresh the TFT display
  wake_up_tft(true);
}

/// @brief Convert an ESP32 core dump stored in FLASH to a JSON object fragment
/// @param doc
void ESPCoreDumpToJSON(JsonObject &doc)
{
  if (esp_core_dump_image_check() == ESP_OK)
  {
    JsonObject core = doc["coredump"].to<JsonObject>();
    // A valid core dump is in FLASH storage

    auto *summary = (esp_core_dump_summary_t *)malloc(sizeof(esp_core_dump_summary_t));
    if (summary)
    {
      if (esp_core_dump_get_summary(summary) == ESP_OK)
      {
        char outputString[16];

        core["exc_task"] = summary->exc_task;
        core["app_elf_sha256"] = (char *)summary->app_elf_sha256;
        core["dumpver"] = summary->core_dump_version;

        ultoa(summary->exc_pc, outputString, 16);
        core["exc_pc"] = outputString;

        ultoa(summary->exc_tcb, outputString, 16);
        core["exc_tcb"] = outputString;

        core["bt_corrupted"] = summary->exc_bt_info.corrupted;
        core["bt_depth"] = summary->exc_bt_info.depth;
        auto backtrace = core["backtrace"].to<JsonArray>();
        for (auto value : summary->exc_bt_info.bt)
        {
          ultoa(value, outputString, 16);
          backtrace.add(outputString);
        }

        ltoa(summary->ex_info.epcx_reg_bits, outputString, 2);
        core["epcx_reg_bits"] = outputString;
        ltoa(summary->ex_info.exc_cause, outputString, 16);
        core["exc_cause"] = outputString;
        ultoa(summary->ex_info.exc_vaddr, outputString, 16);
        core["exc_vaddr"] = outputString;

        auto exc_a = core["exc_a"].to<JsonArray>();
        for (auto value : summary->ex_info.exc_a)
        {
          ultoa(value, outputString, 16);
          exc_a.add(outputString);
        }
        auto epcx = core["epcx"].to<JsonArray>();
        for (auto value : summary->ex_info.epcx)
        {
          ultoa(value, outputString, 16);
          epcx.add(outputString);
        }
      }
    }
    free(summary);
  }
}

/// @brief Generates a JSON document with diagnostic information about the running system
/// @param req
/// @param buffer
/// @param bufferLenMax
/// @return
esp_err_t diagnosticJSON(httpd_req_t *req, char buffer[], int bufferLenMax)
{
  JsonDocument doc;
  JsonObject root = doc.to<JsonObject>();
  JsonObject diag = root["diagnostic"].to<JsonObject>();

  diag["numtasks"] = uxTaskGetNumberOfTasks();
  auto tasks = diag["tasks"].to<JsonArray>();

  // Array of pointers to the task handles we are going to examine
  const std::array<TaskHandle_t *, 16> task_handle_ptrs =
      {&sdcardlog_task_handle, &output_events_task_handle,
       &avrprog_task_handle, &enqueue_task_handle, &transmit_task_handle, &replyqueue_task_handle,
       &lazy_task_handle, &rule_task_handle, &updatetftdisplay_task_handle,
       &periodic_task_handle, &interrupt_task_handle, &rs485_tx_task_handle,
       &rs485_rx_task_handle, &service_rs485_transmit_q_task_handle,
       &canbus_tx_task_handle, &canbus_rx_task_handle};

  // Remember these are pointers to the handle
  for (auto h : task_handle_ptrs)
  {
    if (*h != nullptr)
    {
      JsonObject nested = tasks.add<JsonObject>();
      nested["name"] = pcTaskGetName(*h);
      nested["hwm"] = uxTaskGetStackHighWaterMark(*h);
    }
  };

  // Similar but for tasks we don't own - get handle by name (this is SLOW function call)
  // this is the actual handle value, not a pointer to it
  std::array<TaskHandle_t, 2> task_handles = {
      xTaskGetHandle("loopTask"),
      xTaskGetHandle("httpd")};

  for (auto h : task_handles)
  {
    if (h != nullptr)
    {
      JsonObject nested = tasks.add<JsonObject>();
      nested["name"] = pcTaskGetName(h);
      nested["hwm"] = uxTaskGetStackHighWaterMark(h);
    }
  };

  diag["FreeHeap"] = ESP.getFreeHeap();
  diag["MinFreeHeap"] = ESP.getMinFreeHeap();
  diag["HeapSize"] = ESP.getHeapSize();
  // Biggest single allocation that would succeed now - falls when the heap fragments, even if FreeHeap holds steady
  diag["LargestFreeBlock"] = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
  diag["SdkVersion"] = ESP.getSdkVersion();

  ESPCoreDumpToJSON(diag);

  int bufferused = 0;
  bufferused += serializeJson(doc, buffer, bufferLenMax);
  return httpd_resp_send(req, buffer, bufferused);
}

unsigned long wifitimer = 0;
unsigned long heaptimer = 0;
uint8_t flash_write_soc_timer = 0;

void logActualTime()
{
  if (sntp_enabled())
  {
    char strftime_buf[64];
    formatCurrentDateTime(strftime_buf, sizeof(strftime_buf));
    ESP_LOGI(TAG, "Time now: %s", strftime_buf);
  }
}

void loop()
{
  //vTaskDelete(NULL);  
  delay(250);

  auto currentMillis = millis();

  if (card_action == CardAction::Mount)
  {
    mountSDCard();
  }
  if (card_action == CardAction::Unmount)
  {
    unmountSDCard();
  }

  if (card_action == CardAction::Remount)
  {
    unmountSDCard();
    mountSDCard();
  }

  // on first pass wifitimer is zero
  if (_controller_state != ControllerState::NoWifiConfiguration && currentMillis > wifitimer)
  {
    // Avoid triggering on the very first loop (causes ESP_ERR_WIFI_CONN warning)
    if (wifitimer > 0)
    {
      // Attempt to connect to WiFi every 30 seconds, this caters for when WiFi drops such as AP reboot
      if (wifi_isconnected)
      {
        // Attempt to connect to MQTT if enabled and not already connected
        connectToMqtt();
      }
      else if (wifi_ap_connect_retry_num >= 25)
      {
        // Try to reconnect WIFI every 30 seconds, if we have exhausted the first 25 "quick" attempts
        ESP_LOGI(TAG, "Trying to connect WIFI");
        ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_connect());
      }
    }
    // Wait another 30 seconds
    wifitimer = currentMillis + 30000;
  }

  // Call update to receive, decode and process incoming packets
  myPacketSerial.checkInputStream();

  if (currentMillis > heaptimer)
  {
    // This gets called once per minute...

    logActualTime();
    /*
     total_free_bytes;        Total free bytes in the heap. Equivalent to multi_free_heap_size().
     total_allocated_bytes;   Total bytes allocated to data in the heap.
     largest_free_block;      Size of largest free block in the heap. This is the largest malloc-able size.
     minimum_free_bytes;      Lifetime minimum free heap size. Equivalent to multi_minimum_free_heap_size().
     allocated_blocks;        Number of (variable size) blocks allocated in the heap.
     free_blocks;             Number of (variable size) free blocks in the heap.
     total_blocks;            Total number of (variable size) blocks in the heap.
    */

    multi_heap_info_t heap;
    heap_caps_get_info(&heap, MALLOC_CAP_INTERNAL);

    ESP_LOGD(TAG, "total_free_byte=%u total_allocated_byte=%u largest_free_blk=%u min_free_byte=%u alloc_blk=%u free_blk=%u total_blk=%u",
             heap.total_free_bytes,
             heap.total_allocated_bytes,
             heap.largest_free_block,
             heap.minimum_free_bytes,
             heap.allocated_blocks,
             heap.free_blocks,
             heap.total_blocks);

    // Report again in 60 seconds
    heaptimer = currentMillis + 60000;

    // Once every 10 minutes, store the state of charge into flash, just in case the controller is rebooted and we can restore this value
    // on power up.  10 minutes was chosen so we don't rapidly wear out the internal flash memory with writes.
    flash_write_soc_timer++;
    if (flash_write_soc_timer > 10 && currentmon_internal.calc_state_of_charge() > 1.0F && mysettings.currentMonitoringEnabled && mysettings.currentMonitoringDevice == CurrentMonitorDevice::DIYBMS_CURRENT_MON_INTERNAL)
    {
      flash_write_soc_timer = 0;
      SaveStateOfCharge(currentmon_internal.raw_milliamphour_in(), currentmon_internal.raw_milliamphour_out(),
                        currentmon_internal.full_charge_known(), currentmon_internal.last_full_charge_time(),
                        currentmon_internal.max_milliamphour_used_since_full());
    }
  }
}
