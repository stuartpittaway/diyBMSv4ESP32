#ifndef DIYBMS_WIFI_NETWORK_H_
#define DIYBMS_WIFI_NETWORK_H_

#include <Arduino.h>
#include <string>
#include "defines.h"

// Number of immediate attempts to connect to the access point, after this loop() tries every 30 seconds
extern int wifi_ap_connect_retry_num;
extern bool wifi_isconnected;
// Used for WIFI hostname and also sent to Victron over CANBUS
extern std::string hostname;
extern std::string ip_string; // xxx.xxx.xxx.xxx
extern wifi_eeprom_settings _wificonfig;

std::string ip4_to_string(const uint32_t ipaddr);
void formatCurrentDateTime(char *buf, size_t buf_size);
void configureSNTP(long gmtOffset_sec, int daylightOffset_sec, const char *server1);

void BuildHostname();
void wifi_init_sta(void);

bool LoadWiFiConfig();
bool LoadWiFiConfigFromSDCard(const bool existingConfigValid);
bool SaveWIFIJson(const wifi_eeprom_settings *setting);

void consoleConfigurationCheck();
[[noreturn]] void TerminalBasedWifiSetup();

#endif
