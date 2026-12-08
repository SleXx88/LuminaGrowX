#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <LittleFS.h>
#include <ESPmDNS.h>
#include <HTTPClient.h>
#include <time.h>

class RTC_Ctrl;

namespace net_ctrl {

struct NetworkConfig {
  String ssid;
  String pass;
  String hostname; // Eigener Hostname/mDNS-Name
  bool   useStatic = false;
  String ip;
  String mask = "255.255.255.0";
  String gw;
  String dns = "1.1.1.1";
};

class NetCtrl {
public:
  NetCtrl() {}

  // Blocking boot-time check for AP reset pin (default active LOW for 5s)
  void configureResetPin(int gpio, bool activeHigh = false, uint32_t holdMs = 5000, uint32_t factoryHoldMs = 10000);
  bool shouldForceAPAtBoot();

  // Start WiFi: AP is always started; optional STA connect using stored config unless forceAP
  void begin(bool forceAP, const char* mdnsName, RTC_Ctrl* rtc = nullptr, bool keepAP = false);

  // Update hostname and mDNS name live
  void setHostname(const char* name);

  // Verbindet mit den gespeicherten Daten neu und wartet bis zu timeoutMs auf das Ergebnis.
  // Blockiert den Aufrufer -> nur aus einem eigenen Task. mDNS, Zeitabgleich und das
  // Schließen des Hotspots erledigt danach tick() in der Hauptschleife.
  bool reconnectSTA(uint32_t timeoutMs = 12000);

  enum class ResetEvent {
    NONE,
    AP_RESET,
    FACTORY_RESET
  };

  // Nicht blockierend: WLAN-Überwachung, Hotspot-Zeitlimit, Reset-Taste
  ResetEvent tick();

  // Vor einer WLAN-Suche aufrufen: hält laufende Verbindungsversuche an, weil der Treiber
  // währenddessen nicht suchen kann. Eine bestehende Verbindung bleibt unberührt.
  void prepareScan();

  // AP control
  void stopAP() { WiFi.softAPdisconnect(true); apActive_ = false; }
  void startAP();

  // Config persistence (LittleFS JSON)
  bool loadConfig(NetworkConfig& out);
  bool saveConfig(const NetworkConfig& cfg);

  // Internet probe (204 endpoint) - Now non-blocking via background task
  bool probeInternet();
  bool isProbeRunning() const { return probeRunning_; }

  // Status accessors
  const NetworkConfig& cfg() const { return cfg_; }
  bool isConnected() const { return WiFi.isConnected(); }
  int  rssi() const { return isConnected() ? WiFi.RSSI() : -127; }
  IPAddress staIP() const { return isConnected() ? WiFi.localIP() : IPAddress(0,0,0,0); }
  IPAddress apIP() const { return WiFi.softAPIP(); }
  const String& apSSID() const { return apSSID_; }
  const String& mdnsName() const { return mdnsName_; }
  bool internetOK() const { return internetOK_; }
  bool apActive() const { return apActive_; }

private:
  static bool parseIPv4(const String& s, IPAddress& out) { return out.fromString(s); }
  static void tzInit();
  void ntpInit();
  void trySetRTCOnce_();

  // Background probe task
  static void probeTask_(void* arg);
  void runProbe_();

private:
  NetworkConfig cfg_;
  String apSSID_;
  bool   apActive_ = false;
  bool   mdnsOk_ = false;
  bool   internetOK_ = false;
  bool   probeRunning_ = false;
  int    consecutiveInternetFailures_ = 0;
  RTC_Ctrl* rtc_ = nullptr;
  bool rtcSetOnce_ = false;

  String mdnsName_;

  int  resetPin_ = -1;
  bool resetActiveHigh_ = false;
  uint32_t resetHoldMs_ = 5000;
  uint32_t factoryResetHoldMs_ = 10000;
  uint32_t resetPinPressStart_ = 0;
  bool     apTriggeredThisPress_ = false;
  bool     factoryTriggeredThisPress_ = false;
  uint32_t apAutoCloseAt_ = 0;
  bool     keepAP_ = false;             // Ersteinrichtung: Hotspot trotz WLAN-Verbindung offen lassen
  bool     staHold_ = false;            // Hotspot beim Start per Taste erzwungen: kein WLAN-Versuch
  bool     lastStaConnected_ = false;
  uint32_t staRetryAt_ = 0;             // nächster eigener Verbindungsversuch
  volatile bool staConnecting_ = false; // reconnectSTA() läuft in einem anderen Task

  void startSTA_();                     // Verbindungsaufbau anstoßen, ohne zu warten

  void restartMdns_();
};

} // namespace net_ctrl
