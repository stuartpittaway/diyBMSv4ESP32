/*
Current monitoring: diyBMS external (MODBUS), PZEM-017 and onboard INA229.
The MODBUS communication is in rs485_modbus.cpp
*/

#define USE_ESP_IDF_LOG 1
static constexpr const char *const TAG = "diybms-curmon";

#include "current_monitor.h"
#include "controller.h"
#include "rs485_modbus.h"
#include "settings.h"
#include <cstring>

CurrentMonitorINA229 currentmon_internal = CurrentMonitorINA229();

currentmonitoring_struct currentMonitor;

uint32_t time100 = 0;
uint32_t time20 = 0;
uint32_t time10 = 0;

uint8_t SetMobusRegistersFromFloat(uint8_t *cmd, uint8_t ptr, float value)
{
  // reinterpret the float bits using memcpy to avoid undefined behaviour
  static_assert(sizeof(uint32_t) == sizeof(float), "unexpected float size");

  uint32_t asInt;
  std::memcpy(&asInt, &value, sizeof(asInt));

  // produce same byte order as the previous union-based code
  uint8_t byte0 = asInt & 0xFF;
  uint8_t byte1 = (asInt >> 8) & 0xFF;
  uint8_t byte2 = (asInt >> 16) & 0xFF;
  uint8_t byte3 = (asInt >> 24) & 0xFF;

  // network/modbus order: byte1, byte0, byte3, byte2
  cmd[ptr++] = byte1;
  cmd[ptr++] = byte0;
  cmd[ptr++] = byte3;
  cmd[ptr++] = byte2;

  return ptr;
}

// Clear all current monitor values after its settings change.
// The timestamp is set to now, as zero looks like the monitor stopped responding a long time ago
// and ProcessRules would raise a communications error and BMSError until the next reading arrives.
void ResetCurrentMonitorReadings()
{
  SharedDataLock lock;
  memset(&currentMonitor, 0, sizeof(currentmonitoring_struct));
  currentMonitor.validReadings = false;
  currentMonitor.timestamp = esp_timer_get_time();
}

void PZEM017_SetShuntType(uint8_t modbusAddress, uint16_t shuntMaxCurrent)
{
  // Default 100A
  uint8_t shuntType;

  switch (shuntMaxCurrent)
  {
  case 50:
    shuntType = 1;
    break;
  case 200:
    shuntType = 2;
    break;
  case 300:
    shuntType = 3;
    break;
  default:
    // 100amp
    shuntType = 0;
    break;
  }

  uint8_t cmd[MAX_SEND_RS485_PACKET_LENGTH];
  memset(&cmd, 0, sizeof(cmd));

  cmd[0] = modbusAddress;
  // Function Code 6
  cmd[1] = 0x06;
  // Address of the shunt register (3)
  cmd[3] = 0x03;
  // Value
  cmd[5] = shuntType;

  ESP_LOGD(TAG, "Set PZEM017 max current %uA=%u", shuntMaxCurrent, shuntType);

  // Blocking call
  xQueueSend(rs485_transmit_q_handle, &cmd, portMAX_DELAY);

  // Zero all data
  ResetCurrentMonitorReadings();
}

void PZEM017_SetDeviceAddress(uint8_t newAddress)
{
  // First we force the PZEM device to assume the selected MODBUS address using
  // the special "broadcast" address of 0xF8.  Technically the PZEM devices
  // support multiple devices on same RS485 bus, but DIYBMS doesn't....

  uint8_t cmd[MAX_SEND_RS485_PACKET_LENGTH];
  memset(&cmd, 0, sizeof(cmd));

  // The configuration address (only 1 PZEM device can be connected)
  cmd[0] = 0xf8;
  // Function Code 6
  cmd[1] = 0x06;
  // Register 2
  // cmd[2] = 0;
  cmd[3] = 2;
  // value
  // cmd[4] = 0;
  cmd[5] = newAddress;

  ESP_LOGD(TAG, "Sent PZEM_017 change address");

  // Zero all data
  ResetCurrentMonitorReadings();
  xQueueSend(rs485_transmit_q_handle, &cmd, portMAX_DELAY);
}

void currentMon_ConfigureBasic(uint16_t shuntmv, uint16_t shuntmaxcur, uint16_t batterycapacity, float fullchargevolt, float tailcurrent, float chargeefficiency)
{
  auto chargeeff = (uint16_t)(chargeefficiency * 100.0F);

  uint8_t cmd[MAX_SEND_RS485_PACKET_LENGTH];
  memset(&cmd, 0, sizeof(cmd));

  //	Write Multiple Holding Registers
  uint8_t cmd2[] = {
      // The Slave Address
      mysettings.currentMonitoringModBusAddress,
      // The Function Code 16
      16,
      // Data Address of the first register (zero based so 18 = register 40019)
      0,
      18,
      // number of registers to write
      0,
      8,
      // number of data bytes to follow (2 registers x 2 bytes each = 4 bytes)
      16,
      // value to write to register 40019 |40019|shunt_max_current  (unsigned int16)
      (uint8_t)(shuntmaxcur >> 8),
      (uint8_t)(shuntmaxcur & 0xFF),
      // value to write to register 40020 |40020|shunt_millivolt  (unsigned int16)
      (uint8_t)(shuntmv >> 8),
      (uint8_t)(shuntmv & 0xFF),
      //|40021|Battery Capacity (ah)  (unsigned int16)
      (uint8_t)(batterycapacity >> 8),
      (uint8_t)(batterycapacity & 0xFF),
      //|40022|Fully charged voltage (4 byte double)
      0,
      0,
      0,
      0,
      //|40024|Tail current (Amps) (4 byte double)
      0,
      0,
      0,
      0,
      //|40026|Charge efficiency factor % (unsigned int16) (scale x100 eg. 10000 = 100.00%, 9561 = 95.61%)
      (uint8_t)(chargeeff >> 8),
      (uint8_t)(chargeeff & 0xFF),
  };

  auto ptr = SetMobusRegistersFromFloat(cmd2, 13, fullchargevolt);
  ptr = SetMobusRegistersFromFloat(cmd2, ptr, tailcurrent);

  memcpy(&cmd, &cmd2, sizeof(cmd2));
  xQueueSend(rs485_transmit_q_handle, &cmd, portMAX_DELAY);

  // Zero all data
  // memset(&currentMonitor, 0, sizeof(currentmonitoring_struct));
  currentMonitor.validReadings = false;
}

void currentMon_SetSOC(float newSOC)
{
  auto value = (uint16_t)(newSOC * 100);

  //	Write Multiple Holding Registers
  uint8_t cmd2[] = {
      // The Slave Address
      mysettings.currentMonitoringModBusAddress,
      // The Function Code 16
      16,
      // Data Address of the first register (zero based so 26 = register 40027)
      0,
      26,
      // number of registers to write (1)
      0,
      1,
      // number of data bytes to follow (1 register x 2 bytes each = 2 bytes)
      2,
      // value to write to register |40027|State of charge % (unsigned int16)
      // (scale x100 eg. 10000 = 100.00%, 8012 = 80.12%, 100 = 1.00%)
      (uint8_t)(value >> 8),
      (uint8_t)(value & 0xFF)};

  xQueueSend(rs485_transmit_q_handle, &cmd2, portMAX_DELAY);
}

void currentMon_ResetDailyAmpHourCounters()
{
  //	Write Multiple Holding Registers
  uint8_t cmd2[] = {
      // The Slave Address
      mysettings.currentMonitoringModBusAddress,
      // The Function Code 16
      16,
      // Data Address of the first register (zero based so 11 = register 40012)
      0,
      11,
      // number of registers to write
      0,
      4,
      // number of data bytes to follow (2 registers x 2 bytes each = 4 bytes)
      8,
      // value to write to register 40012/13 |40012| daily milliamphour_out (uint32_t)
      0,
      0,
      0,
      0,
      // value to write to register 40014/15 |40014| daily milliamphour_in (uint32_t)
      0,
      0,
      0,
      0};

  xQueueSend(rs485_transmit_q_handle, &cmd2, portMAX_DELAY);
}

bool CurrentMonitorSetSOC(float newSOC)
{
  if (mysettings.currentMonitoringEnabled == true)
  {
    ESP_LOGI(TAG, "Set SOC");
    if (mysettings.currentMonitoringDevice == CurrentMonitorDevice::DIYBMS_CURRENT_MON_MODBUS)
    {
      currentMon_SetSOC(newSOC);
      return true;
    }

    if (mysettings.currentMonitoringDevice == CurrentMonitorDevice::DIYBMS_CURRENT_MON_INTERNAL)
    {
      auto value = (uint16_t)(newSOC * 100);
      currentmon_internal.SetSOC(value);
      return true;
    }
  }

  return false;
}

bool CurrentMonitorResetDailyAmpHourCounters()
{
  if (mysettings.currentMonitoringEnabled == true)
  {
    ESP_LOGI(TAG, "Reset daily Ah counter");
    if (mysettings.currentMonitoringDevice == CurrentMonitorDevice::DIYBMS_CURRENT_MON_MODBUS)
    {
      currentMon_ResetDailyAmpHourCounters();
      return true;
    }
    if (mysettings.currentMonitoringDevice == CurrentMonitorDevice::DIYBMS_CURRENT_MON_INTERNAL)
    {
      currentmon_internal.ResetDailyAmpHourCounters();
      return true;
    }
  }
  return false;
}

void CurrentMonitorSetBasicSettings(uint16_t shuntmv, uint16_t shuntmaxcur, uint16_t batterycapacity, float fullchargevolt, float tailcurrent, float chargeefficiency)
{

  if (mysettings.currentMonitoringDevice == CurrentMonitorDevice::DIYBMS_CURRENT_MON_MODBUS)
  {
    currentMon_ConfigureBasic(shuntmv, shuntmaxcur, batterycapacity, fullchargevolt, tailcurrent, chargeefficiency);
  }

  if (mysettings.currentMonitoringDevice == CurrentMonitorDevice::DIYBMS_CURRENT_MON_INTERNAL)
  {
    mysettings.currentMonitoring_shuntmv = shuntmv;
    mysettings.currentMonitoring_shuntmaxcur = shuntmaxcur;
    mysettings.currentMonitoring_batterycapacity = batterycapacity;
    mysettings.currentMonitoring_fullchargevolt = (uint16_t)(100.0 * fullchargevolt);
    mysettings.currentMonitoring_tailcurrent = (uint16_t)(100.0 * tailcurrent);
    mysettings.currentMonitoring_chargeefficiency = (uint16_t)(100.0 * chargeefficiency);
    // Reset stored shuntcal to zero to allow automatic calibration
    // this is updated by the CurrentMonitorSetAdvancedSettings call
    mysettings.currentMonitoring_shuntcal = 0;
    ValidateConfiguration(&mysettings);
    SaveConfiguration(&mysettings);

    if (hal.GetVSPIMutex())
    {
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

      hal.ReleaseVSPIMutex();
    }
  }

  if (mysettings.currentMonitoringDevice == CurrentMonitorDevice::PZEM_017)
  {
    PZEM017_SetDeviceAddress(mysettings.currentMonitoringModBusAddress);
    PZEM017_SetShuntType(mysettings.currentMonitoringModBusAddress, shuntmaxcur);
  }
}

// Save the current monitor advanced settings back to the internal device
void CurrentMonitorSetRelaySettingsInternal(const currentmonitoring_struct &newvalues)
{
  // Internal current shunt doesn't support any of the relay trigger values
  // so only TempCompEnabled is stored
  if (hal.GetVSPIMutex())
  {
    mysettings.currentMonitoring_tempcompenabled = newvalues.TempCompEnabled;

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

    mysettings.currentMonitoring_tempcompenabled = currentmon_internal.calc_tempcompenabled();

    hal.ReleaseVSPIMutex();
  }

  ValidateConfiguration(&mysettings);
  SaveConfiguration(&mysettings);
}

// Save the current monitor advanced settings back to the device over MODBUS/RS485
void CurrentMonitorSetRelaySettingsExternal(const currentmonitoring_struct &newvalues)
{
  uint8_t flag1 = 0;
  uint8_t flag2 = 0;

  flag1 += newvalues.TempCompEnabled ? B00000010 : 0;

  // Use the previous value for setting the ADCRange4096mV flag
  flag1 += currentMonitor.ADCRange4096mV ? B00000001 : 0;

  // Apply new settings
  flag2 += newvalues.RelayTriggerTemperatureOverLimit ? bit(DIAG_ALRT_FIELD::TMPOL) : 0;
  flag2 += newvalues.RelayTriggerCurrentOverLimit ? bit(DIAG_ALRT_FIELD::SHNTOL) : 0;
  flag2 += newvalues.RelayTriggerCurrentUnderLimit ? bit(DIAG_ALRT_FIELD::SHNTUL) : 0;
  flag2 += newvalues.RelayTriggerVoltageOverlimit ? bit(DIAG_ALRT_FIELD::BUSOL) : 0;
  flag2 += newvalues.RelayTriggerVoltageUnderlimit ? bit(DIAG_ALRT_FIELD::BUSUL) : 0;
  flag2 += newvalues.RelayTriggerPowerOverLimit ? bit(DIAG_ALRT_FIELD::POL) : 0;

  /*
Flag 1
10|Temperature compensation enabled|Read write
9|ADC Range 0=±163.84 mV, 1=±40.96 mV (only 40.96mV supported by diyBMS)|Read only

Flag 2
8|Relay Trigger on TMPOL|Read write
7|Relay Trigger on SHNTOL|Read write
6|Relay Trigger on SHNTUL|Read write
5|Relay Trigger on BUSOL|Read write
4|Relay Trigger on BUSUL|Read write
3|Relay Trigger on POL|Read write
*/

  uint8_t cmd[MAX_SEND_RS485_PACKET_LENGTH];
  memset(&cmd, 0, sizeof(cmd));

  //	Write Multiple Holding Registers

  // The Slave Address
  cmd[0] = mysettings.currentMonitoringModBusAddress;
  // The Function Code 16
  cmd[1] = 16;
  // Data Address of the first register (9=40010, Various status flags)
  cmd[2] = 0;
  cmd[3] = 9;
  // number of registers to write
  cmd[4] = 0;
  cmd[5] = 1;
  // number of data bytes to follow (2 registers x 2 bytes each = 4 bytes)
  cmd[6] = 2;
  // value to write to register 40010
  cmd[7] = flag1;
  cmd[8] = flag2;

  xQueueSend(rs485_transmit_q_handle, &cmd, portMAX_DELAY);

  ESP_LOGD(TAG, "Write register 10 = %u %u", flag1, flag2);

  // Zero all data
  // memset(&currentMonitor, 0, sizeof(currentmonitoring_struct));
  currentMonitor.validReadings = false;
}

// Calculate estimated time to various % SoC
void TimeToSoCCalculation()
{
  // Ideally this current value would be averaged over the past few minutes
  float current = currentMonitor.modbus.current;

  time20 = 0;
  time10 = 0;
  time100 = 0;

  // Avoid divide by zero errors
  if (current == 0)
    return;

  // Calculate how "full" the battery is based on SoC %
  float now_capacity_ah = currentMonitor.modbus.batterycapacityamphour / 100.0F * currentMonitor.stateofcharge;

  // Target 100% - only if we are charging
  if (currentMonitor.stateofcharge < 100.0F && current > 0)
  {
    // Gap between now and 100%
    float empty_ah = currentMonitor.modbus.batterycapacityamphour - now_capacity_ah;
    // Use instantaneous current value to predict amp-hour (in number of seconds)
    time100 = (uint32_t)((empty_ah / abs(current)) * 60 * 60);
  }
  else
  {
    time100 = 0;
  }

  // Target 20% - only if we are discharging
  if (currentMonitor.stateofcharge > 20.0 && current < 0)
  {
    // Gap between now and 20%
    float empty_ah = now_capacity_ah - (currentMonitor.modbus.batterycapacityamphour * 0.20F);
    time20 = (uint32_t)((empty_ah / abs(current)) * 60 * 60);
  }
  else
  {
    time20 = 0;
  }

  // Target 10% - only if we are discharging
  if (currentMonitor.stateofcharge > 10.0 && current < 0)
  {
    // Gap between now and 10%
    float empty_ah = now_capacity_ah - (currentMonitor.modbus.batterycapacityamphour * 0.10F);
    time10 = (empty_ah / abs(current)) * 60 * 60;
  }
  else
  {
    time10 = 0;
  }

  // Sensible maximums to avoid silly timespans - limit anything over 10 days remaining...
  const uint32_t limit = 10 * 86400U;

  if (time100 > limit)
  {
    time100 = 0;
  }
  if (time20 > limit)
  {
    time20 = 0;
  }
  if (time10 > limit)
  {
    time10 = 0;
  }
}

void currentMon_ConfigureAdvancedExternal(currentmonitoring_struct newvalues)
{
  //	Write Multiple Holding Registers
  uint8_t cmd2[] = {
      // The Slave Address
      mysettings.currentMonitoringModBusAddress,
      // The Function Code 16
      16,
      // Data Address of the first register (|40028|INA_REGISTER::SHUNT_CAL (unsigned int16))
      0,
      27,
      // number of registers to write
      0,
      13,
      // number of data bytes to follow (13 registers x 2 bytes each)
      2 * 13,
      // value to write to register 40028
      // 21 = shuntcal
      (uint8_t)(newvalues.modbus.shuntcal >> 8),
      (uint8_t)(newvalues.modbus.shuntcal & 0xFF),
      // value to write to register 40029
      // temperaturelimit
      (uint8_t)(newvalues.modbus.temperaturelimit >> 8),
      (uint8_t)(newvalues.modbus.temperaturelimit & 0xFF),
      // overvoltagelimit 40030
      0,
      0,
      0,
      0,
      // undervoltagelimit 40032
      0,
      0,
      0,
      0,
      // overcurrentlimit 40034
      0,
      0,
      0,
      0,
      // undercurrentlimit 40029
      0,
      0,
      0,
      0,
      // overpowerlimit 40038
      0,
      0,
      0,
      0,
      // shunttempcoefficient 40
      (uint8_t)(newvalues.modbus.shunttempcoefficient >> 8),
      (uint8_t)(newvalues.modbus.shunttempcoefficient & 0xFF),
  };

  // ESP_LOGD(TAG, "temp limit=%i", newvalues.temperaturelimit);
  // ESP_LOGD(TAG, "shuntcal=%u", newvalues.shuntcal);

  // Register 18 = shunt_max_current
  // Register 19 = shunt_millivolt

  uint8_t ptr = SetMobusRegistersFromFloat(cmd2, 11, newvalues.modbus.overvoltagelimit);
  ptr = SetMobusRegistersFromFloat(cmd2, ptr, newvalues.modbus.undervoltagelimit);
  ptr = SetMobusRegistersFromFloat(cmd2, ptr, newvalues.modbus.overcurrentlimit);
  ptr = SetMobusRegistersFromFloat(cmd2, ptr, newvalues.modbus.undercurrentlimit);
  ptr = SetMobusRegistersFromFloat(cmd2, ptr, newvalues.modbus.overpowerlimit);

  uint8_t cmd[MAX_SEND_RS485_PACKET_LENGTH];
  memset(&cmd, 0, sizeof(cmd));
  memcpy(&cmd, &cmd2, sizeof(cmd2));
  xQueueSend(rs485_transmit_q_handle, &cmd, portMAX_DELAY);
}

// Save the current monitor advanced settings back to the device over MODBUS/RS485
void CurrentMonitorSetAdvancedSettings(currentmonitoring_struct newvalues)
{

  if (mysettings.currentMonitoringDevice == CurrentMonitorDevice::DIYBMS_CURRENT_MON_MODBUS)
  {
    currentMon_ConfigureAdvancedExternal(newvalues);
  }

  if (mysettings.currentMonitoringDevice == CurrentMonitorDevice::DIYBMS_CURRENT_MON_INTERNAL)
  {
    mysettings.currentMonitoring_shuntcal = newvalues.modbus.shuntcal;
    mysettings.currentMonitoring_temperaturelimit = newvalues.modbus.temperaturelimit;
    // convert floats to scaled integers with explicit cast to avoid precision warnings
    mysettings.currentMonitoring_overvoltagelimit = static_cast<int16_t>(lroundf(
        100.0f * newvalues.modbus.overvoltagelimit));
    mysettings.currentMonitoring_undervoltagelimit = static_cast<int16_t>(lroundf(
        100.0f * newvalues.modbus.undervoltagelimit));
    mysettings.currentMonitoring_overcurrentlimit = static_cast<int32_t>(lroundf(
        100.0f * newvalues.modbus.overcurrentlimit));
    mysettings.currentMonitoring_undercurrentlimit = static_cast<int32_t>(lroundf(
        100.0f * newvalues.modbus.undercurrentlimit));
    mysettings.currentMonitoring_overpowerlimit = static_cast<int32_t>(lroundf(
        newvalues.modbus.overpowerlimit));
    mysettings.currentMonitoring_shunttempcoefficient = newvalues.modbus.shunttempcoefficient;
    ValidateConfiguration(&mysettings);
    SaveConfiguration(&mysettings);

    if (hal.GetVSPIMutex())
    {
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
      hal.ReleaseVSPIMutex();
    }
  }

  ESP_LOGD(TAG, "Advanced save settings");

  // Zero all data
  ResetCurrentMonitorReadings();
}

// Swap the two 16 bit words in a 32bit word
static inline unsigned int word16swap32(unsigned int __bsx)
{
  return ((__bsx & 0xffff0000) >> 16) | ((__bsx & 0x0000ffff) << 16);
}

// Copy a complete set of current monitor values into the shared "currentMonitor" struct
static void PublishCurrentMonitor(const currentmonitoring_struct &newvalues)
{
  SharedDataLock lock;
  currentMonitor = newvalues;
}

// Extract the current monitor MODBUS registers into our internal STRUCTURE variables
void ProcessDIYBMSCurrentMonitorRegisterReply(const uint8_t *frame, uint8_t length)
{
  // Build the new values in a private copy, then publish them in one go (see PublishCurrentMonitor)
  // so other tasks never see a part decoded/byte swapped struct.
  // Static to save stack, this is only ever called from the rs485_rx task.
  static currentmonitoring_struct cm;
  {
    SharedDataLock lock;
    cm = currentMonitor;
  }

  // ESP_LOGD(TAG, "Modbus len=%i, struct len=%i", length, sizeof(currentmonitor_raw_modbus));

  // ESP_LOG_BUFFER_HEXDUMP(TAG, &frame[3], length, esp_log_level_t::ESP_LOG_DEBUG);

  if (sizeof(currentmonitor_raw_modbus) != length)
  {
    // Abort if the packet sizes are different
    memset(&cm.modbus, 0, sizeof(currentmonitor_raw_modbus));
    cm.validReadings = false;
    PublishCurrentMonitor(cm);
    return;
  }

  // Now byte swap to align to ESP32 endiness, and copy as we go into new structure
  auto *ptr = (uint8_t *)&cm.modbus;
  for (size_t i = 0; i < length; i += 2)
  {
    uint8_t temp = frame[3 + i];
    ptr[i] = frame[i + 4];
    ptr[i + 1] = temp;
  }

  // Finally, we have to fix the 32 bit fields
  cm.modbus.milliamphour_out = word16swap32(cm.modbus.milliamphour_out);
  cm.modbus.milliamphour_in = word16swap32(cm.modbus.milliamphour_in);
  cm.modbus.daily_milliamphour_out = word16swap32(cm.modbus.daily_milliamphour_out);
  cm.modbus.daily_milliamphour_in = word16swap32(cm.modbus.daily_milliamphour_in);
  cm.modbus.firmwareversion = word16swap32(cm.modbus.firmwareversion);
  cm.modbus.firmwaredatetime = word16swap32(cm.modbus.firmwaredatetime);

  // ESP_LOG_BUFFER_HEXDUMP(TAG, &cm.modbus, sizeof(currentmonitor_raw_modbus), esp_log_level_t::ESP_LOG_DEBUG);

  // https://github.com/stuartpittaway/diyBMSv4ESP32/issues/240
  // The shunt board sends a power figure taken from its INA228's POWER register, which is
  // specified against full scale rather than against the reading, so its error is a fixed
  // number of watts.  Voltage and current arrive in the same reply and are specified
  // against the reading, so use those instead - the same thing the onboard monitor does.
  cm.modbus.power = cm.modbus.voltage * abs(cm.modbus.current);

  cm.timestamp = esp_timer_get_time();

  // High byte
  auto flag1 = (uint8_t)(cm.modbus.flags >> 8);
  // Low byte
  auto flag2 = (uint8_t)(cm.modbus.flags);

  // ESP_LOGD(TAG, "Read relay trigger settings %u %u", flag1, flag2);

  /*
16|TMPOL|Read only
15|SHNTOL|Read only
14|SHNTUL|Read only
13|BUSOL|Read only
12|BUSUL|Read only
11|POL|Read only
10|Temperature compensation enabled|Read write
9|ADC Range 0=±163.84 mV, 1=±40.96 mV (only 40.96mV supported by diyBMS)|Read only
*/

  cm.TemperatureOverLimit = flag1 & bit(DIAG_ALRT_FIELD::TMPOL);
  cm.CurrentOverLimit = flag1 & bit(DIAG_ALRT_FIELD::SHNTOL);
  cm.CurrentUnderLimit = flag1 & bit(DIAG_ALRT_FIELD::SHNTUL);
  cm.VoltageOverlimit = flag1 & bit(DIAG_ALRT_FIELD::BUSOL);
  cm.VoltageUnderlimit = flag1 & bit(DIAG_ALRT_FIELD::BUSUL);
  cm.PowerOverLimit = flag1 & bit(DIAG_ALRT_FIELD::POL);

  cm.TempCompEnabled = flag1 & B00000010;
  cm.ADCRange4096mV = flag1 & B00000001;

  /*
8|Relay Trigger on TMPOL|Read write
7|Relay Trigger on SHNTOL|Read write
6|Relay Trigger on SHNTUL|Read write
5|Relay Trigger on BUSOL|Read write
4|Relay Trigger on BUSUL|Read write
3|Relay Trigger on POL|Read write
2|Existing Relay state (0=off)|Read write
1|Factory reset bit (always 0 when read)|Read write
*/
  cm.RelayTriggerTemperatureOverLimit = flag2 & bit(DIAG_ALRT_FIELD::TMPOL);
  cm.RelayTriggerCurrentOverLimit = flag2 & bit(DIAG_ALRT_FIELD::SHNTOL);
  cm.RelayTriggerCurrentUnderLimit = flag2 & bit(DIAG_ALRT_FIELD::SHNTUL);
  cm.RelayTriggerVoltageOverlimit = flag2 & bit(DIAG_ALRT_FIELD::BUSOL);
  cm.RelayTriggerVoltageUnderlimit = flag2 & bit(DIAG_ALRT_FIELD::BUSUL);
  cm.RelayTriggerPowerOverLimit = flag2 & bit(DIAG_ALRT_FIELD::POL);
  cm.RelayState = flag2 & B00000010;
  // Last bit is for factory reset (always zero)

  cm.chargeefficiency = ((float)cm.modbus.raw_chargeefficiency) / 100.0F;
  cm.stateofcharge = ((float)cm.modbus.raw_stateofcharge) / 100.0F;

  cm.validReadings = true;

  PublishCurrentMonitor(cm);

  TimeToSoCCalculation();
}

// Extract onboard/internal current monitor values into our internal STRUCTURE variables
void ProcessDIYBMSCurrentMonitorInternal()
{
  // Build the new values in a private copy, then publish them in one go (see PublishCurrentMonitor)
  // so other tasks never see a half updated struct.
  // Static to save stack, this is only ever called from the rs485_tx task.
  static currentmonitoring_struct cm;
  {
    SharedDataLock lock;
    cm = currentMonitor;
  }

  cm.timestamp = esp_timer_get_time();
  cm.modbus.milliamphour_out = currentmon_internal.calc_milliamphour_out();
  cm.modbus.milliamphour_in = currentmon_internal.calc_milliamphour_in();
  cm.modbus.daily_milliamphour_out = currentmon_internal.calc_daily_milliamphour_out();
  cm.modbus.daily_milliamphour_in = currentmon_internal.calc_daily_milliamphour_in();
  cm.modbus.firmwareversion = GIT_VERSION_SHORT;
  cm.modbus.firmwaredatetime = COMMIT_DATE_TIME_UTC_EPOCH;

  /*
16|TMPOL|Read only
15|SHNTOL|Read only
14|SHNTUL|Read only
13|BUSOL|Read only
12|BUSUL|Read only
11|POL|Read only
10|Temperature compensation enabled|Read write
9|ADC Range 0=±163.84 mV, 1=±40.96 mV (only 40.96mV supported by diyBMS)|Read only
*/
  uint16_t flag1 = currentmon_internal.calc_alerts();
  cm.TemperatureOverLimit = flag1 & bit(DIAG_ALRT_FIELD::TMPOL);
  cm.CurrentOverLimit = flag1 & bit(DIAG_ALRT_FIELD::SHNTOL);
  cm.CurrentUnderLimit = flag1 & bit(DIAG_ALRT_FIELD::SHNTUL);
  cm.VoltageOverlimit = flag1 & bit(DIAG_ALRT_FIELD::BUSOL);
  cm.VoltageUnderlimit = flag1 & bit(DIAG_ALRT_FIELD::BUSUL);
  cm.PowerOverLimit = flag1 & bit(DIAG_ALRT_FIELD::POL);

  cm.TempCompEnabled = currentmon_internal.calc_tempcompenabled();
  cm.ADCRange4096mV = true;
  // mysettings.currentMonitoring_tempcompenabled = currentmon_internal.calc_tempcompenabled();

  cm.RelayTriggerTemperatureOverLimit = false;
  cm.RelayTriggerCurrentOverLimit = false;
  cm.RelayTriggerCurrentUnderLimit = false;
  cm.RelayTriggerVoltageOverlimit = false;
  cm.RelayTriggerVoltageUnderlimit = false;
  cm.RelayTriggerPowerOverLimit = false;
  cm.RelayState = false;

  cm.modbus.temperature = currentmon_internal.calc_temperature();
  cm.modbus.temperaturelimit = currentmon_internal.calc_temperaturelimit();
  cm.modbus.shunttempcoefficient = currentmon_internal.calc_shunttempcoefficient();
  cm.modbus.batterycapacityamphour = currentmon_internal.calc_batterycapacityAh();
  cm.modbus.shuntmaxcurrent = currentmon_internal.calc_shuntmaxcurrent();
  cm.modbus.shuntmillivolt = currentmon_internal.calc_shuntmillivolt();
  cm.modbus.shuntcal = currentmon_internal.calc_shuntcalibration();
  cm.modbus.modelnumber = 0x229;
  cm.modbus.power = currentmon_internal.calc_power();
  cm.modbus.overpowerlimit = currentmon_internal.calc_overpowerlimit();
  cm.modbus.voltage = currentmon_internal.calc_voltage();
  cm.modbus.current = currentmon_internal.calc_current();
  cm.modbus.shuntresistance = currentmon_internal.calc_shuntresistance();
  cm.modbus.tailcurrentamps = currentmon_internal.calc_tailcurrentamps();
  cm.chargeefficiency = currentmon_internal.calc_charge_efficiency_factor();
  cm.stateofcharge = currentmon_internal.calc_state_of_charge();
  cm.modbus.fullychargedvoltage = currentmon_internal.calc_fullychargedvoltage();
  cm.modbus.overvoltagelimit = currentmon_internal.calc_overvoltagelimit();
  cm.modbus.undervoltagelimit = currentmon_internal.calc_undervoltagelimit();
  cm.modbus.overcurrentlimit = currentmon_internal.calc_overcurrentlimit();
  cm.modbus.undercurrentlimit = currentmon_internal.calc_undercurrentlimit();

  cm.validReadings = true;

  PublishCurrentMonitor(cm);

  TimeToSoCCalculation();

  /*
  ESP_LOGD(TAG, "WDog = %u", cm.modbus.watchdogcounter);
  ESP_LOGD(TAG, "SOC = %i", cm.stateofcharge);

  ESP_LOGD(TAG, "Volt = %f", cm.modbus.voltage);
  ESP_LOGD(TAG, "Curr = %f", cm.modbus.current);
  ESP_LOGD(TAG, "Temp = %i", cm.modbus.temperature);

  ESP_LOGD(TAG, "Out = %f", cm.modbus.milliamphour_in);
  ESP_LOGD(TAG, "In = %f", cm.modbus.milliamphour_out);

  ESP_LOGD(TAG, "Ver = %x", cm.modbus.firmwareversion);
  ESP_LOGD(TAG, "Date = %u", cm.modbus.firmwaredatetime);
*/
}
#ifdef FAKE_CELL_DATA
// Demo mode: simulate the current monitor, as no shunt is attached.
// State of charge swings +/-10% around 65% over two hours, the current is the rate of
// change of that (positive = charging, negative = discharging) with a little ripple.
void ProcessFakeCurrentMonitor()
{
  // Static, only ever called from the rs485_tx task
  static currentmonitoring_struct cm;
  static int64_t lastMicros = 0;
  static double milliampHourIn = 0;
  static double milliampHourOut = 0;

  constexpr float swingPercent = 10.0F;
  constexpr float periodSeconds = 7200.0F;
  const float omega = 2.0F * (float)M_PI / periodSeconds;

  const int64_t nowMicros = esp_timer_get_time();
  const float seconds = (float)nowMicros / 1000000.0F;
  const float capacityAh = mysettings.nominalbatcap > 0 ? (float)mysettings.nominalbatcap : 100.0F;

  const float soc = 65.0F + swingPercent * sinf(omega * seconds);
  const float current = (capacityAh / 100.0F) * swingPercent * omega * cosf(omega * seconds) * 3600.0F + 0.5F * sinf(seconds * 0.7F);

  // Pack voltage is the sum of the simulated cells in one bank
  uint32_t packMillivolts = 0;
  for (uint8_t i = 0; i < mysettings.totalNumberOfSeriesModules && i < maximum_controller_cell_modules; i++)
  {
    packMillivolts += cmi[i].voltagemV;
  }
  const float voltage = (float)packMillivolts / 1000.0F;

  if (lastMicros != 0)
  {
    const double hours = (double)(nowMicros - lastMicros) / 3600000000.0;
    if (current >= 0)
      milliampHourIn += (double)current * 1000.0 * hours;
    else
      milliampHourOut += (double)(-current) * 1000.0 * hours;
  }
  lastMicros = nowMicros;

  cm.timestamp = nowMicros;
  cm.validReadings = true;
  cm.modbus.voltage = voltage;
  cm.modbus.current = current;
  cm.modbus.power = voltage * fabsf(current);
  cm.modbus.milliamphour_in = (uint32_t)milliampHourIn;
  cm.modbus.milliamphour_out = (uint32_t)milliampHourOut;
  cm.modbus.daily_milliamphour_in = (uint32_t)milliampHourIn;
  cm.modbus.daily_milliamphour_out = (uint32_t)milliampHourOut;
  cm.modbus.temperature = 25;
  cm.modbus.flags = 0;
  cm.modbus.batterycapacityamphour = (uint16_t)capacityAh;
  cm.modbus.shuntmaxcurrent = 200;
  cm.modbus.shuntmillivolt = 50;
  cm.modbus.modelnumber = 0x229;
  cm.modbus.firmwareversion = GIT_VERSION_SHORT;
  cm.modbus.firmwaredatetime = COMMIT_DATE_TIME_UTC_EPOCH;
  cm.modbus.watchdogcounter++;
  cm.chargeefficiency = 0.99F;
  cm.stateofcharge = soc;
  cm.TempCompEnabled = false;
  cm.ADCRange4096mV = true;

  PublishCurrentMonitor(cm);

  TimeToSoCCalculation();
}
#endif
