#pragma once

#include <Arduino.h>
#include <PubSubClient.h>
#include <WiFi.h>
#include <ArduinoJson.h>
#include <functional>
#include <deque>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

struct MqttConfig {
    bool enabled = false;
    String server = "";
    uint16_t port = 1883;
    String user = "";
    String pass = "";
};

// PubSubClient wartet auf Antworten des Brokers in einer Schleife ohne Pause. Antwortet er
// nicht (falscher Port, TLS-Port, Broker hängt), bekäme der Idle-Task auf Kern 0 keine
// Rechenzeit und der Watchdog würde die Box neu starten. Daher hier kurz abgeben.
class YieldingWiFiClient : public WiFiClient {
public:
    int available() override {
        const int n = WiFiClient::available();
        if (n <= 0) vTaskDelay(1);
        return n;
    }
};

typedef std::function<void(const String& topic, const String& payload)> MqttCommandCallback;

/*
  MQTT läuft in einem eigenen Task, weil Verbindungsaufbau und Senden bei nicht
  erreichbarem Broker mehrere Sekunden blockieren können. Die öffentlichen Funktionen
  legen nur Aufträge ab und kehren sofort zurück; den PubSubClient benutzt allein der Task.
*/
class MqttCtrl {
public:
    MqttCtrl();

    void begin(const MqttConfig& config, const String& deviceName);
    void loop(); // Hauptschleife: empfangene Befehle ausführen
    void setConfig(const MqttConfig& config);
    bool isConnected() const { return connected_; }
    
    // Updates device name if changed at runtime
    void setDeviceName(const String& name);

    // Aktuellen Status senden (JSON). Ist der vorige noch nicht raus, ersetzt der neue ihn.
    void publishState(const String& payload);

    // Diagnose-Ereignis als eigener Topic (jedes Ereignis = eigener HA-Zustand)
    bool publishDiag(const char* text);

    // Callback for incoming commands
    void onCommand(MqttCommandCallback cb) { commandCb_ = cb; }

private:
    // --- Übergabe zwischen den Tasks (nur mit mutex_) ---
    struct Command { String topic; String payload; };
    SemaphoreHandle_t mutex_ = nullptr;
    TaskHandle_t task_ = nullptr;
    MqttConfig newConfig_;
    String newName_;
    bool configDirty_ = false;
    bool hasState_ = false;
    String stateOut_;
    std::deque<String> diagOut_;
    std::deque<Command> commandsIn_;
    volatile bool connected_ = false;

    void lock_()   { xSemaphoreTake(mutex_, portMAX_DELAY); }
    void unlock_() { xSemaphoreGive(mutex_); }
    void startTask_();
    static void taskTrampoline_(void* arg);
    void taskRun_();
    void applyConfig_(const MqttConfig& config);
    void publishPending_();
    void sendDiscovery_(); // HA Auto Discovery

    // --- ab hier nur vom MQTT-Task benutzt ---
    MqttConfig config_;
    YieldingWiFiClient wifiClient_;
    PubSubClient client_;
    String deviceName_;
    String deviceId_; // derived from MAC
    MqttCommandCallback commandCb_ = nullptr;

    uint32_t lastReconnectAttempt_ = 0;
    bool discoverySent_ = false;

    void reconnect_();
    String getBaseTopic_();
    void publishDiscovery_(const char* component, const char* objectId, const char* name, const char* unit, const char* devClass, const char* stateClass = nullptr, const char* icon = nullptr, const char* entCat = nullptr, int precision = -1);
    void publishUpdateDiscovery_(const char* objectId, const char* name);
    void publishButtonDiscovery_(const char* objectId, const char* name, const char* icon = nullptr, const char* entCat = nullptr, const char* payload = "press", const char* avtyTpl = nullptr);
    void publishNumberDiscovery_(const char* objectId, const char* name, const char* valueKey, float min, float max, float step,
                                 const char* unit, const char* icon, const char* entCat = nullptr);
    void publishDiagDiscovery_();
    
    void callback_(char* topic, uint8_t* payload, unsigned int length);
};
