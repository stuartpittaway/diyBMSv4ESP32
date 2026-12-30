/*
WIFI connection, saved WIFI settings, console based WIFI setup, mDNS and time (SNTP)
*/

#define USE_ESP_IDF_LOG 1
static constexpr const char *const TAG = "diybms-wifi";

#include "wifi_network.h"
#include "controller.h"
#include "settings.h"
#include "tft.h"
#include "webserver.h"
#include "sdcard_logging.h"
#include "SD.h"
#include <ArduinoJson.h>
#include <ESPmDNS.h>
#include <esp_event.h>
#include <esp_netif.h>
#include <esp_sntp.h>
#include <esp_wifi.h>

const std::string wificonfigfilename("/diybms/wifi.json");

std::string hostname;
std::string ip_string; // xxx.xxx.xxx.xxx

bool wifi_isconnected = false;
bool net_services_started = false;

wifi_eeprom_settings _wificonfig;

std::string ip4_to_string(const uint32_t ipaddr)
{
  return std::to_string((uint8_t)(ipaddr))
      .append(".")
      .append(std::to_string((uint8_t)(ipaddr >> 8)))
      .append(".")
      .append(std::to_string((uint8_t)(ipaddr >> 16)))
      .append(".")
      .append(std::to_string((uint8_t)(ipaddr >> 24)));
}

int wifi_ap_connect_retry_num = 0;

void formatCurrentDateTime(char *buf, size_t buf_size)
{
  time_t now;
  time(&now);
  struct tm timeinfo;
  localtime_r(&now, &timeinfo);
  strftime(buf, buf_size, "%c", &timeinfo);
}

static void setTimeZone(long offset, unsigned int daylight)
{
  char cst[17] = {0};
  char cdt[17] = "DST";
  char tz[33] = {0};

  if (offset % 3600)
  {
    sprintf(cst, "UTC%ld:%02ld:%02ld", offset / 3600, abs((offset % 3600) / 60), abs(offset % 60));
  }
  else
  {
    sprintf(cst, "UTC%ld", offset / 3600);
  }
  if (daylight != 3600)
  {
    long tz_dst = offset - daylight;
    if (tz_dst % 3600)
    {
      sprintf(cdt, "DST%ld:%02lu:%02lu", tz_dst / 3600, abs((tz_dst % 3600) / 60), abs(tz_dst % 60));
    }
    else
    {
      sprintf(cdt, "DST%ld", tz_dst / 3600);
    }
  }
  sprintf(tz, "%s%s", cst, cdt);
  setenv("TZ", tz, 1);
  ESP_LOGI(TAG, "Timezone=%s", tz);
  tzset();

  char strftime_buf[64];
  formatCurrentDateTime(strftime_buf, sizeof(strftime_buf));
  ESP_LOGI(TAG, "The current date/time is: %s", strftime_buf);
}

void configureSNTP(long gmtOffset_sec, int daylightOffset_sec, const char *server1)
{
  ESP_LOGI(TAG, "Request time from %s", server1);

  if (sntp_enabled())
  {
    sntp_stop();
  }
  sntp_setoperatingmode(SNTP_OPMODE_POLL);
  sntp_setservername(0, server1);
  // sntp_setservername(1, (char*)server2);
  // sntp_setservername(2, (char*)server3);
  sntp_init();

  // TODO: Fix this with native IDF library
  setTimeZone(-gmtOffset_sec, daylightOffset_sec);
  // setenv("TZ", tz, 1);
  // tzset();
}

static void stopMDNS()
{
  ESP_LOGI(TAG, "stop mdns");
  mdns_free();
}

static void startMDNS()
{

  // initialize mDNS service
  esp_err_t err = mdns_init();
  if (err != ESP_OK)
  {
    ESP_LOGE(TAG, "MDNS Init failed: %d", err);
  }
  else
  {
    mdns_hostname_set(hostname.c_str());
    mdns_instance_name_set("diybms");
    mdns_service_add(nullptr, "_http", "_tcp", 80, nullptr, 0);
  }
}

/// @brief Count of events of RSSI low
uint16_t wifi_count_rssi_low = 0;
uint16_t wifi_count_sta_start = 0;
/// @brief Count of events for WIFI connect
uint16_t wifi_count_sta_connected = 0;
/// @brief Count of events for WIFI disconnect
uint16_t wifi_count_sta_disconnected = 0;
uint16_t wifi_count_sta_lost_ip = 0;
uint16_t wifi_count_sta_got_ip = 0;

/// @brief WIFI Event Handler
/// @param
/// @param event_base
/// @param event_id
/// @param event_data
static void event_handler(void *, esp_event_base_t event_base,
                          int32_t event_id, void *event_data)
{
  // ESP_LOGD(TAG, "WIFI: event=%i, id=%i", event_base, event_id);

  if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_BSS_RSSI_LOW)
  {
    ESP_LOGW(TAG, "WiFi signal strength low");
    wifi_count_rssi_low++;
  }
  else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START)
  {
    wifi_count_sta_start++;
    ESP_LOGI(TAG, "WIFI_EVENT_STA_START");
    wifi_isconnected = false;
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_connect());
  }
  else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_CONNECTED)
  {
    // We have joined the access point - now waiting for IP address IP_EVENT_STA_GOT_IP
    wifi_ap_connect_retry_num = 0;
    wifi_count_sta_connected++;

    wifi_ap_record_t ap;
    esp_wifi_sta_get_ap_info(&ap);

    ESP_LOGI(TAG, "WIFI_EVENT_STA_CONNECTED channel=%u, rssi=%i", ap.primary, ap.rssi);
  }
  else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED)
  {
    ESP_LOGI(TAG, "WIFI_EVENT_STA_DISCONNECTED");
    wifi_ap_connect_retry_num++;
    wifi_count_sta_disconnected++;
    wifi_isconnected = false;

    if (wifi_ap_connect_retry_num < 25)
    {
      ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_connect());
      ESP_LOGI(TAG, "WIFI connect quick retry %i", wifi_ap_connect_retry_num);
    }
    else
    {
      ESP_LOGE(TAG, "Connect to WIFI AP failed, tried %i times", wifi_ap_connect_retry_num);
    }
  }
  else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_LOST_IP)
  {
    wifi_isconnected = false;
    ESP_LOGI(TAG, "IP_EVENT_STA_LOST_IP");
    wifi_count_sta_lost_ip++;

    wake_up_tft(true);
  }
  else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP)
  {
    wifi_count_sta_got_ip++;

    auto event = (ip_event_got_ip_t *)event_data;

    if (event->ip_changed)
    {
      ESP_LOGI(TAG, "IP ADDRESS HAS CHANGED");
    }

    // Start up all the services after TCP/IP is established
    if (!net_services_started)
    {
      net_services_started = true;

      configureSNTP(mysettings.timeZone * 3600 + mysettings.minutesTimeZone * 60, mysettings.daylight ? 3600 : 0, mysettings.ntpServer);

      // Start web server
      StartServer();

      // This only exists in the loop()
      // connectToMqtt();
      startMDNS();
    }

    ip_string = ip4_to_string(event->ip_info.ip.addr);

    ESP_LOGI(TAG, "You can access DIYBMS interface at http://%s.local or http://%s", hostname.c_str(), ip_string.c_str());

    wifi_isconnected = true;
    wake_up_tft(true);
  }
}

bool LoadWiFiConfig()
{
  auto reply = LoadWIFI(&_wificonfig);

  ESP_LOGI(TAG, "Wifi Config: SSID:%s, Manual Config:%u", _wificonfig.wifi_ssid, _wificonfig.manualConfig);
  ESP_LOGI(TAG, "Manual IP:%s, Netmask:%s, GW:%s, DNS1:%s, DNS2:%s",
           ip4_to_string(_wificonfig.wifi_ip).c_str(),
           ip4_to_string(_wificonfig.wifi_netmask).c_str(),
           ip4_to_string(_wificonfig.wifi_gateway).c_str(),
           ip4_to_string(_wificonfig.wifi_dns1).c_str(),
           ip4_to_string(_wificonfig.wifi_dns2).c_str());

  return reply;
}

bool SaveWIFIJson(const wifi_eeprom_settings *setting)
{
  if (!_sd_card_installed)
  {
    return false;
  }

  if (_avrsettings.programmingModeEnabled)
  {
    return false;
  }

  JsonDocument doc;

  JsonObject wifi = doc["wifi"].to<JsonObject>();
  wifi["ssid"] = setting->wifi_ssid;
  wifi["password"] = setting->wifi_passphrase;

  // Manual IP settings
  wifi["ip"] = ip4_to_string(setting->wifi_ip);
  wifi["gateway"] = ip4_to_string(setting->wifi_gateway);
  wifi["netmask"] = ip4_to_string(setting->wifi_netmask);
  wifi["dns1"] = ip4_to_string(setting->wifi_dns1);
  wifi["dns2"] = ip4_to_string(setting->wifi_dns2);
  wifi["manualconfig"] = setting->manualConfig;

  if (hal.GetVSPIMutex())
  {
    ESP_LOGI(TAG, "Creating folder");
    SD.mkdir("/diybms");

    // Get the file
    ESP_LOGI(TAG, "Write SD file %s", wificonfigfilename.c_str());

    if (SD.exists(wificonfigfilename.c_str()))
    {
      ESP_LOGI(TAG, "Delete existing %s", wificonfigfilename.c_str());
      SD.remove(wificonfigfilename.c_str());
    }

    File file = SD.open(wificonfigfilename.c_str(), "w");
    serializeJson(doc, file);
    file.close();

    hal.ReleaseVSPIMutex();
    return true;
  }

  return false;
}

void BuildHostname()
{
  uint32_t chipId = 0;
  for (int i = 0; i < 17; i = i + 8)
  {
    chipId |= ((ESP.getEfuseMac() >> (40 - i)) & 0xff) << i;
  }
  // DIYBMS-00000000
  std::array<char, 10> buffer{}; // room for 8 hex digits + null
  snprintf(buffer.data(), buffer.size(), "%08X", chipId);

  hostname.clear();
  hostname.append("DIYBMS-").append(buffer.data());
}

void wifi_init_sta(void)
{
  // Don't do it if already connected....
  if (wifi_isconnected)
    return;

  ESP_LOGD(TAG, "starting wifi_init_sta");

  // Create ESP IDF default event loop to service WIFI events
  ESP_ERROR_CHECK(esp_event_loop_create_default());

  ESP_ERROR_CHECK(esp_netif_init());

  esp_netif_t *netif = esp_netif_create_default_wifi_sta();
  assert(netif);

  if (_wificonfig.manualConfig == 1)
  {
    // Use static ipaddress
    ESP_ERROR_CHECK(esp_netif_dhcpc_stop(netif));

    esp_netif_ip_info_t ip_info;
    ip4_addr_set_u32(&ip_info.ip, _wificonfig.wifi_ip);
    ip4_addr_set_u32(&ip_info.gw, _wificonfig.wifi_gateway);
    ip4_addr_set_u32(&ip_info.netmask, _wificonfig.wifi_netmask);
    ESP_ERROR_CHECK(esp_netif_set_ip_info(netif, &ip_info));

    if (_wificonfig.wifi_dns1 != 0)
    {
      esp_netif_dns_info_t dns1;
      ip4_addr_set_u32(&dns1.ip.u_addr.ip4, _wificonfig.wifi_dns1);
      ESP_ERROR_CHECK(esp_netif_set_dns_info(netif, esp_netif_dns_type_t::ESP_NETIF_DNS_MAIN, &dns1));
    }

    if (_wificonfig.wifi_dns2 != 0)
    {
      esp_netif_dns_info_t dns2;
      ip4_addr_set_u32(&dns2.ip.u_addr.ip4, _wificonfig.wifi_dns2);
      ESP_ERROR_CHECK(esp_netif_set_dns_info(netif, esp_netif_dns_type_t::ESP_NETIF_DNS_BACKUP, &dns2));
    }
  }

  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();

  cfg.static_tx_buf_num = 0;
  cfg.dynamic_tx_buf_num = 32;
  cfg.tx_buf_type = 1;
  cfg.cache_tx_buf_num = 1;
  cfg.static_rx_buf_num = 6;
  cfg.dynamic_rx_buf_num = 32;

  ESP_ERROR_CHECK(esp_wifi_init(&cfg));

  ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT,
                                                      ESP_EVENT_ANY_ID,
                                                      &event_handler,
                                                      nullptr,
                                                      nullptr));
  ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT,
                                                      IP_EVENT_STA_GOT_IP,
                                                      &event_handler,
                                                      nullptr,
                                                      nullptr));

  wifi_config_t wifi_config;
  memset(&wifi_config, 0, sizeof(wifi_config));
  wifi_config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
  strncpy((char *)wifi_config.sta.ssid, _wificonfig.wifi_ssid, sizeof(wifi_config.sta.ssid));
  strncpy((char *)wifi_config.sta.password, _wificonfig.wifi_passphrase, sizeof(wifi_config.sta.password));

  ESP_LOGI(TAG, "WIFI SSID: %s", _wificonfig.wifi_ssid);

  // Avoid issues with GPIO39 interrupt firing all the time - disable power saving
  ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
  ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
  // Generates WIFI_EVENT_STA_BSS_RSSI_LOW events when RSS goes low
  ESP_ERROR_CHECK(esp_wifi_set_rssi_threshold(-80));
  ESP_ERROR_CHECK(esp_wifi_start());

  ESP_ERROR_CHECK_WITHOUT_ABORT(tcpip_adapter_set_hostname(TCPIP_ADAPTER_IF_STA, hostname.c_str()));
  ESP_ERROR_CHECK_WITHOUT_ABORT(esp_netif_set_hostname(netif, hostname.c_str()));

  ESP_LOGI(TAG, "Hostname: %s", hostname.c_str());

  ESP_LOGD(TAG, "wifi_init_sta finished");
}

bool CaptureSerialInput(char *buffer, int buffersize, bool OnlyDigits, bool ShowPasswordChar)
{
  int length = 0;
  unsigned long timer = millis() + 30000;

  // Ensure buffer is all zeros
  memset(buffer, 0, buffersize);

  while (true)
  {
    // We should add a timeout in here, and return FALSE when we abort....

    // fgetc is blocking call
    int data = fgetc(stdin);

    if (data == EOF)
    {
      // Ignore
      // Abort after 30 seconds of inactivity
      if (millis() > timer)
        return false;
    }
    else if (data == '\b' || data == '\177')
    { // BS and DEL
      if (length)
      {
        length--;
        fputs("\b \b", stdout);
      }
    }

    else if (data == '\n' || data == '\r')
    {
      if (length > 0)
      {
        fputs("\n", stdout); // output newline

        // Mark end of string
        buffer[length] = '\0';

        // Return to caller
        return true;
      }

      length = 0;
    }
    else if (length < buffersize - 1)
    {
      // Reset timer on serial input
      timer = millis() + 30000;

      if (OnlyDigits && (data < '0' || data > '9'))
      {
        // We need to filter out non-digit characters
      }
      else
      {
        buffer[length++] = (char)data;
        fputc(ShowPasswordChar ? '*' : (char)data, stdout);
      }
    }
  }
}

bool DeleteWiFiConfigFromSDCard()
{
  bool ret = false;
  if (_sd_card_installed)
  {
    ESP_LOGI(TAG, "Delete file check %s", wificonfigfilename.c_str());

    if (hal.GetVSPIMutex())
    {
      if (SD.exists(wificonfigfilename.c_str()))
      {
        ESP_LOGI(TAG, "Deleted %s", wificonfigfilename.c_str());
        ret = SD.remove(wificonfigfilename.c_str());
      }

      hal.ReleaseVSPIMutex();
    }
  }

  return ret;
}

[[noreturn]] void TerminalBasedWifiSetup()
{
  SetControllerState(ControllerState::NoWifiConfiguration);

  if (_tft_screen_available)
  {
    // Show the prompt "configure wifi settings" on TFT screen
    if (hal.GetDisplayMutex())
    {
      PrepareTFT_ControlState();
      DrawTFT_ControlState();
      hal.ReleaseDisplayMutex();
      hal.TFTScreenBacklight(true);
    }
  }

  fputs("\n\nDIYBMS CONTROLLER - Scanning Wifi\n\n", stdout);

  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());
  esp_netif_t *sta_netif = esp_netif_create_default_wifi_sta();
  assert(sta_netif);
  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&cfg));
  ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
  ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
  ESP_ERROR_CHECK(esp_wifi_start());
  esp_wifi_scan_start(nullptr, true);

  // Max of 32 stations to return
  uint16_t number = 32;
  wifi_ap_record_t ap_info[32];
  uint16_t ap_count = 0;
  memset(ap_info, 0, sizeof(ap_info));

  ESP_ERROR_CHECK(esp_wifi_scan_get_ap_records(&number, ap_info));
  ESP_ERROR_CHECK(esp_wifi_scan_get_ap_num(&ap_count));

  // ESP_LOGI(TAG, "Total APs scanned = %u", ap_count);

  fputs("Number\tSSID Name                             RSSI\tChannel\n", stdout);
  for (int i = 0; (i < 32) && (i < ap_count); i++)
  {
    char text[10];
    itoa(i, text, 10);
    fputs(text, stdout);
    fputs(":\t", stdout);
    fputs((char *)ap_info[i].ssid, stdout);

    // Pad out to 38 characters on screen
    size_t len = strlen((char *)ap_info[i].ssid);
    for (; len < 38; len++)
    {
      fputc(' ', stdout);
    }

    itoa(ap_info[i].rssi, text, 10);
    fputs(text, stdout);
    fputc('\t', stdout);
    itoa(ap_info[i].primary, text, 10);
    fputs(text, stdout);

    // New line
    fputc('\n', stdout);
  }

  // Green
  fputs("Enter the NUMBER of the Wifi network to connect to: ", stdout);

  bool result;
  char buffer[64];
  result = CaptureSerialInput(buffer, 3, true, false);
  if (result)
  {
    int index = atoi(buffer);
    fputs("", stdout);
    fputs("Enter the password to use when connecting to '", stdout);
    fputs((char *)ap_info[index].ssid, stdout);
    fputs("':", stdout);

    result = CaptureSerialInput(buffer, sizeof(buffer), false, true);

    if (result)
    {
      wifi_eeprom_settings config;
      // This wipes out any manual settings/config
      memset(&config, 0, sizeof(config));
      strncpy(config.wifi_ssid, (char *)ap_info[index].ssid, sizeof(config.wifi_ssid));
      strncpy(config.wifi_passphrase, buffer, sizeof(config.wifi_passphrase));
      SaveWIFI(&config);
      // Now delete the WIFICONFIG backup from the SDCard to prevent boot loops/resetting defaults
      DeleteWiFiConfigFromSDCard();
    }
  }

  fputc('\n', stdout);
  fputc('\n', stdout);
  for (size_t i = 5; i > 0; i--)
  {
    char n[5];
    itoa(i, n, 10);
    fputs("Rebooting in ", stdout);
    fputs(n, stdout);
    fputs(" seconds\n", stdout);
    delay(1000);
  }

  esp_restart();
}

/// @brief Compare two sets of wifi_eeprom_settings structures
/// @param a Set 1
/// @param b Set 2
/// @return TRUE if they are equal
bool AreWifiConfigurationsTheSame(const wifi_eeprom_settings *a, const wifi_eeprom_settings *b)
{
  if (a->wifi_ip != b->wifi_ip)
    return false;
  if (a->wifi_gateway != b->wifi_gateway)
    return false;
  if (a->wifi_netmask != b->wifi_netmask)
    return false;
  if (a->wifi_dns1 != b->wifi_dns1)
    return false;
  if (a->wifi_dns2 != b->wifi_dns2)
    return false;
  if (strncmp(a->wifi_ssid, b->wifi_ssid, sizeof(a->wifi_ssid)) != 0)
    return false;
  if (strncmp(a->wifi_passphrase, b->wifi_passphrase, sizeof(a->wifi_passphrase)) != 0)
    return false;

  if (a->manualConfig != b->manualConfig)
    return false;

  return true;
}

/// @brief CHECK FOR THE PRESENCE OF A wifi.json CONFIG FILE ON THE SD CARD AND AUTOMATICALLY CONFIGURE WIFI
/// @param existingConfigValid true if the wifi settings in FLASH are valid/correctly stored
/// @return TRUE if the WIFI config on the card is different, false if identical
bool LoadWiFiConfigFromSDCard(const bool existingConfigValid)
{
  JsonDocument json;
  // The default constructor leaves the value uninitialised, so always start with an error
  DeserializationError error = DeserializationError::EmptyInput;

  if (!_sd_card_installed)
    return false;

  ESP_LOGI(TAG, "Checking for %s", wificonfigfilename.c_str());

  if (!hal.GetVSPIMutex())
    return false;

  const bool fileExists = SD.exists(wificonfigfilename.c_str());
  if (fileExists)
  {
    ESP_LOGD(TAG, "Found file %s", wificonfigfilename.c_str());

    File file = SD.open(wificonfigfilename.c_str());
    error = deserializeJson(json, file);
    file.close();
  }
  hal.ReleaseVSPIMutex();

  if (!fileExists)
  {
    // Nothing to do, this is normal
    ESP_LOGI(TAG, "%s not found", wificonfigfilename.c_str());
    return false;
  }

  if (error != DeserializationError::Ok)
  {
    ESP_LOGE(TAG, "Error deserialize JSON");
    return false;
  }

  ESP_LOGD(TAG, "Deserialized %s", wificonfigfilename.c_str());

  JsonObject wifi = json["wifi"];

  if (!wifi["ssid"].is<const char *>() || !wifi["password"].is<const char *>())
  {
    // Converting a missing value to a String gives the text "null", don't save that over the real settings
    ESP_LOGE(TAG, "SSID or password missing from %s", wificonfigfilename.c_str());
    return false;
  }

  wifi_eeprom_settings _new_config;

  // Clear config
  memset(&_new_config, 0, sizeof(_new_config));

  wifi["ssid"].as<String>().toCharArray(_new_config.wifi_ssid, sizeof(_new_config.wifi_ssid));
  wifi["password"].as<String>().toCharArray(_new_config.wifi_passphrase, sizeof(_new_config.wifi_passphrase));

  if (wifi["ip"].is<String>())
  {
    // If the "ip" key exists, then it must be the newer format WIFI JSON document
    ip4_addr_t ipadd;

    if (ip4addr_aton(wifi["ip"].as<String>().c_str(), &ipadd))
    {
      _new_config.wifi_ip = ipadd.addr;
    }
    if (ip4addr_aton(wifi["gateway"].as<String>().c_str(), &ipadd))
    {
      _new_config.wifi_gateway = ipadd.addr;
    }
    if (ip4addr_aton(wifi["netmask"].as<String>().c_str(), &ipadd))
    {
      _new_config.wifi_netmask = ipadd.addr;
    }
    if (ip4addr_aton(wifi["dns1"].as<String>().c_str(), &ipadd))
    {
      _new_config.wifi_dns1 = ipadd.addr;
    }
    if (ip4addr_aton(wifi["dns2"].as<String>().c_str(), &ipadd))
    {
      _new_config.wifi_dns2 = ipadd.addr;
    }

    _new_config.manualConfig = wifi["manualconfig"].as<uint8_t>();
  }
  else
  {
    ESP_LOGI(TAG, "Older style WIFI format");
    // Its an original style WIFI JSON document - before manual IP was available
    // Copy over the existing parameters (probably all empty values)
    // this makes sure the AreWifiConfigurationsTheSame passes on the "old" JSON document style
    _new_config.wifi_ip = _wificonfig.wifi_ip;
    _new_config.wifi_gateway = _wificonfig.wifi_gateway;
    _new_config.wifi_netmask = _wificonfig.wifi_netmask;
    _new_config.wifi_dns1 = _wificonfig.wifi_dns1;
    _new_config.wifi_dns2 = _wificonfig.wifi_dns2;
    _new_config.manualConfig = _wificonfig.manualConfig;
  }

  // Our configuration is different, so store the details in EEPROM and flash the LED a few times
  if (existingConfigValid == false || AreWifiConfigurationsTheSame(&_wificonfig, &_new_config) == false)
  {
    memcpy(&_wificonfig, &_new_config, sizeof(_new_config));
    ESP_LOGI(TAG, "Wifi config is different, saving");
    SaveWIFI(&_new_config);
    return true;
  }

  ESP_LOGI(TAG, "Wifi JSON config is identical - ignoring");

  return false;
}

void consoleConfigurationCheck()
{
  // Allow user to press SPACE BAR key on serial terminal to enter text based WIFI setup
  // Make sure this is always output regardless of the IDF logging level
  fputs("\n\n\nPress SPACE BAR to enter console WiFi configuration....\n\n\n", stdout);
  for (size_t i = 0; i < (5000 / 250); i++)
  {
    fputc('.', stdout);
    auto ch = (uint8_t)fgetc(stdin);
    // SPACE BAR
    if (ch == 32)
    {
      TerminalBasedWifiSetup();
    }
    delay(250);
  }
  fputs("\n\nNo key press detected\n", stdout);
}
