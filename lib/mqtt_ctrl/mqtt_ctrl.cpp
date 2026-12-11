#include "mqtt_ctrl.h"
#include "../../include/version.h"

static MqttCtrl* g_mqttInstance = nullptr;

MqttCtrl::MqttCtrl() : client_(wifiClient_) {
    // Generate Device ID from MAC
    uint64_t chipid = ESP.getEfuseMac();
    char buf[13];
    snprintf(buf, sizeof(buf), "%04X%08X", (uint16_t)(chipid >> 32), (uint32_t)chipid);
    deviceId_ = String(buf);
    g_mqttInstance = this;
    mutex_ = xSemaphoreCreateMutex();
}

void MqttCtrl::begin(const MqttConfig& config, const String& deviceName) {
    lock_();
    newConfig_ = config;
    newName_ = deviceName;
    configDirty_ = true;
    unlock_();
    if (config.enabled) startTask_();
}

void MqttCtrl::setConfig(const MqttConfig& config) {
    lock_();
    newConfig_ = config;
    configDirty_ = true;
    unlock_();
    if (config.enabled) startTask_();
}

void MqttCtrl::setDeviceName(const String& name) {
    lock_();
    newName_ = name;
    configDirty_ = true;
    unlock_();
}

void MqttCtrl::startTask_() {
    lock_();
    if (!task_) xTaskCreatePinnedToCore(&MqttCtrl::taskTrampoline_, "mqtt", 8192, this, 1, &task_, 0);
    unlock_();
}

void MqttCtrl::loop() {
    for (;;) {
        Command c;
        lock_();
        const bool any = !commandsIn_.empty();
        if (any) { c = commandsIn_.front(); commandsIn_.pop_front(); }
        unlock_();
        if (!any) return;
        if (commandCb_) commandCb_(c.topic, c.payload);
    }
}

void MqttCtrl::publishState(const String& payload) {
    if (!connected_) return;
    lock_();
    stateOut_ = payload;
    hasState_ = true;
    unlock_();
}

bool MqttCtrl::publishDiag(const char* text) {
    if (!connected_) return false;
    lock_();
    const bool room = diagOut_.size() < 24;
    if (room) diagOut_.push_back(String(text));
    unlock_();
    return room;
}

// ---------- MQTT-Task ----------

void MqttCtrl::taskTrampoline_(void* arg) {
    static_cast<MqttCtrl*>(arg)->taskRun_();
}

void MqttCtrl::taskRun_() {
    client_.setBufferSize(8192); // Status JSON is large (inkl. Trocknungsblock)
    client_.setSocketTimeout(3);
    client_.setCallback([](char* topic, uint8_t* payload, unsigned int length) {
        if (g_mqttInstance) g_mqttInstance->callback_(topic, payload, length);
    });
    lastReconnectAttempt_ = millis() - 5000;

    for (;;) {
        lock_();
        const bool dirty = configDirty_;
        MqttConfig cfg;
        String name;
        if (dirty) { cfg = newConfig_; name = newName_; configDirty_ = false; }
        unlock_();
        if (dirty) {
            applyConfig_(cfg);
            if (deviceName_ != name) { deviceName_ = name; discoverySent_ = false; }
        }

        if (config_.enabled && config_.server.length() > 0) {
            if (client_.connected()) {
                client_.loop();
                if (!discoverySent_) { sendDiscovery_(); discoverySent_ = true; }
                publishPending_();
            } else if (millis() - lastReconnectAttempt_ > 5000) {
                reconnect_();
                lastReconnectAttempt_ = millis(); // ab dem Ende des Versuchs zählen
            }
        }
        connected_ = config_.enabled && client_.connected();
        vTaskDelay(pdMS_TO_TICKS(connected_ ? 20 : 200));
    }
}

void MqttCtrl::applyConfig_(const MqttConfig& c) {
    const bool changed = (config_.server != c.server || config_.port != c.port ||
                          config_.user != c.user || config_.pass != c.pass);
    config_ = c;
    if ((!config_.enabled || changed) && client_.connected()) {
        // Bewusst getrennt: der Broker sendet dann keinen Last Will
        client_.publish((getBaseTopic_() + "/status").c_str(), "offline", true);
        client_.disconnect();
    }
    if (config_.server.length() > 0) client_.setServer(config_.server.c_str(), config_.port);
    if (changed) { discoverySent_ = false; lastReconnectAttempt_ = millis() - 5000; }
}

void MqttCtrl::publishPending_() {
    String state, diag;
    bool hasState = false, hasDiag = false;
    lock_();
    if (hasState_) { state = stateOut_; stateOut_ = String(); hasState_ = false; hasState = true; }
    if (!diagOut_.empty()) { diag = diagOut_.front(); diagOut_.pop_front(); hasDiag = true; }
    unlock_();
    if (hasDiag) client_.publish((getBaseTopic_() + "/diag").c_str(), diag.c_str());
    if (hasState && !client_.publish((getBaseTopic_() + "/state").c_str(), state.c_str())) {
        Serial.println("[MQTT] Publish state FAILED (payload too large?)");
    }
}

void MqttCtrl::callback_(char* topic, uint8_t* payload, unsigned int length) {
    Command c;
    c.topic = String(topic);
    c.payload.reserve(length);
    for (unsigned int i = 0; i < length; i++) c.payload += (char)payload[i];
    lock_();
    if (commandsIn_.size() < 8) commandsIn_.push_back(c);
    unlock_();
}

void MqttCtrl::reconnect_() {
    if (WiFi.status() != WL_CONNECTED) return;

    Serial.printf("[MQTT] Connecting to %s...\n", config_.server.c_str());

    String clientId = "Lumina-" + deviceId_;
    String willTopic = getBaseTopic_() + "/status";
    bool connected = false;
    
    if (config_.user.length() > 0) {
        connected = client_.connect(clientId.c_str(), config_.user.c_str(), config_.pass.c_str(), 
                                    willTopic.c_str(), 0, true, "offline");
    } else {
        connected = client_.connect(clientId.c_str(), nullptr, nullptr, 
                                    willTopic.c_str(), 0, true, "offline");
    }

    if (connected) {
        Serial.println("[MQTT] connected");
        discoverySent_ = false; // Trigger discovery send in loop
        client_.publish(willTopic.c_str(), "online", true); // Retained online status
        client_.subscribe((getBaseTopic_() + "/update/cmd").c_str());
        client_.subscribe((getBaseTopic_() + "/led_trim/set").c_str());
    } else {
        Serial.printf("[MQTT] failed, rc=%d\n", client_.state());
    }
}

String MqttCtrl::getBaseTopic_() {
    return "lumina/" + deviceId_;
}

void MqttCtrl::publishDiagDiscovery_() {
    String topic = "homeassistant/sensor/lumina_" + deviceId_ + "/diag_event/config";
    JsonDocument doc;
    doc["name"] = "Diagnose-Ereignis";
    doc["has_entity_name"] = true;
    doc["uniq_id"] = "lumina_" + deviceId_ + "_diag_event";
    doc["stat_t"] = getBaseTopic_() + "/diag";
    doc["avty_t"] = getBaseTopic_() + "/status";
    doc["val_tpl"] = "{{ value | truncate(250) }}";
    doc["icon"] = "mdi:clipboard-text-clock";
    doc["ent_cat"] = "diagnostic";
    JsonObject dev = doc["dev"].to<JsonObject>();
    dev["ids"] = "lumina_" + deviceId_;
    dev["name"] = deviceName_;
    dev["mdl"] = "LuminaGrowX";
    dev["sw"] = FW_VERSION;
    dev["mf"] = "SleXx88";
    String payload;
    serializeJson(doc, payload);
    client_.publish(topic.c_str(), payload.c_str(), true);
}

void MqttCtrl::publishDiscovery_(const char* component, const char* objectId, const char* name, const char* unit, const char* devClass, const char* stateClass, const char* icon, const char* entCat, int precision) {
    // Topic: homeassistant/<component>/<node_id>/<object_id>/config
    // Replace dots in objectId for the topic path but keep them for val_tpl
    String sanId = String(objectId);
    sanId.replace('.', '_');
    String topic = "homeassistant/" + String(component) + "/lumina_" + deviceId_ + "/" + sanId + "/config";
    
    JsonDocument doc;
    doc["name"] = name;
    doc["has_entity_name"] = true;
    doc["uniq_id"] = "lumina_" + deviceId_ + "_" + sanId;
    doc["stat_t"] = getBaseTopic_() + "/state";
    doc["avty_t"] = getBaseTopic_() + "/status";
    
    if (strcmp(objectId, "upd_latest") == 0) {
        doc["val_tpl"] = "{{ value_json.upd_latest if value_json.update_available else 'Aktuell' }}";
    } else if (strcmp(component, "binary_sensor") == 0) {
        doc["val_tpl"] = "{{ 'ON' if value_json." + String(objectId) + " else 'OFF' }}";
    } else {
        doc["val_tpl"] = "{{ value_json." + String(objectId) + " }}";
    }
    
    if (unit) doc["unit_of_meas"] = unit;
    if (devClass) doc["dev_cla"] = devClass;
    if (stateClass) doc["stat_cla"] = stateClass;
    if (icon) doc["icon"] = icon;
    if (entCat) doc["ent_cat"] = entCat;
    if (precision >= 0) doc["sug_dsp_prc"] = precision;

    JsonObject dev = doc["dev"].to<JsonObject>();
    dev["ids"] = "lumina_" + deviceId_;
    dev["name"] = deviceName_;
    dev["mdl"] = "LuminaGrowX";
    dev["sw"] = FW_VERSION;
    dev["mf"] = "SleXx88";

    String payload;
    serializeJson(doc, payload);
    client_.publish(topic.c_str(), payload.c_str(), true); // Retain discovery
}

void MqttCtrl::publishUpdateDiscovery_(const char* objectId, const char* name) {
    String sanId = String(objectId);
    sanId.replace('.', '_');
    String topic = "homeassistant/update/lumina_" + deviceId_ + "/" + sanId + "/config";
    
    JsonDocument doc;
    doc["name"] = name;
    doc["has_entity_name"] = true;
    doc["unique_id"] = "lumina_" + deviceId_ + "_" + sanId;
    
    String stateTopic = getBaseTopic_() + "/state";
    
    // Versions information (Full Keys for better compatibility with Update Dashboard)
    doc["installed_version_topic"] = stateTopic;
    doc["installed_version_template"] = "{{ value_json.fw }}";
    doc["latest_version_topic"] = stateTopic;
    doc["latest_version_template"] = "{{ value_json.upd_latest }}";
    
    // Status (in_progress: true/false)
    doc["in_progress_topic"] = stateTopic;
    doc["in_progress_template"] = "{{ 'true' if value_json.upd_status == 'installing' else 'false' }}";
    
    // Availability
    doc["availability_topic"] = getBaseTopic_() + "/status";
    
    // Progress
    doc["progress_topic"] = stateTopic;
    doc["progress_template"] = "{{ value_json.upd_progress }}";
    
    doc["device_class"] = "firmware";
    
    // Link to GitHub
    doc["release_url"] = "https://github.com/SleXx88/LuminaGrowX/releases/latest";
    
    // Command
    doc["command_topic"] = getBaseTopic_() + "/update/cmd";
    doc["payload_install"] = "install";

    JsonObject dev = doc["device"].to<JsonObject>();
    dev["identifiers"] = "lumina_" + deviceId_;
    dev["name"] = deviceName_;
    dev["model"] = "LuminaGrowX";
    dev["sw_version"] = FW_VERSION;
    dev["manufacturer"] = "SleXx88";

    String payload;
    serializeJson(doc, payload);
    client_.publish(topic.c_str(), payload.c_str(), true);
}

void MqttCtrl::publishButtonDiscovery_(const char* objectId, const char* name, const char* icon, const char* entCat, const char* payload, const char* avtyTpl) {
    String sanId = String(objectId);
    sanId.replace('.', '_');
    String topic = "homeassistant/button/lumina_" + deviceId_ + "/" + sanId + "/config";
    
    JsonDocument doc;
    doc["name"] = name;
    doc["has_entity_name"] = true;
    doc["uniq_id"] = "lumina_" + deviceId_ + "_" + sanId;
    
    // Command topic
    doc["cmd_t"] = getBaseTopic_() + "/update/cmd";
    doc["payload_press"] = payload;
    
    if (avtyTpl) {
        // Multi-Availability: Device online AND Update available
        JsonArray avty = doc["availability"].to<JsonArray>();
        
        JsonObject av1 = avty.add<JsonObject>();
        av1["t"] = getBaseTopic_() + "/status";
        
        JsonObject av2 = avty.add<JsonObject>();
        av2["t"] = getBaseTopic_() + "/state";
        av2["val_tpl"] = avtyTpl;
    } else {
        doc["avty_t"] = getBaseTopic_() + "/status";
    }
    
    if (icon) doc["icon"] = icon;
    if (entCat) doc["ent_cat"] = entCat;

    JsonObject dev = doc["dev"].to<JsonObject>();
    dev["ids"] = "lumina_" + deviceId_;
    dev["name"] = deviceName_;
    dev["mdl"] = "LuminaGrowX";
    dev["sw"] = FW_VERSION;
    dev["mf"] = "SleXx88";

    String p;
    serializeJson(doc, p);
    client_.publish(topic.c_str(), p.c_str(), true);
}

// Einstellbarer Wert (HA "number"): Zustand aus dem Status-JSON, Befehl auf <basis>/<objectId>/set
void MqttCtrl::publishNumberDiscovery_(const char* objectId, const char* name, const char* valueKey, float min, float max, float step,
                                       const char* unit, const char* icon, const char* entCat) {
    String topic = "homeassistant/number/lumina_" + deviceId_ + "/" + String(objectId) + "/config";

    JsonDocument doc;
    doc["name"] = name;
    doc["has_entity_name"] = true;
    doc["uniq_id"] = "lumina_" + deviceId_ + "_" + String(objectId);
    doc["stat_t"] = getBaseTopic_() + "/state";
    doc["val_tpl"] = "{{ value_json." + String(valueKey) + " }}";
    doc["cmd_t"] = getBaseTopic_() + "/" + String(objectId) + "/set";
    doc["avty_t"] = getBaseTopic_() + "/status";
    doc["min"] = min;
    doc["max"] = max;
    doc["step"] = step;
    doc["mode"] = "box";
    if (unit) doc["unit_of_meas"] = unit;
    if (icon) doc["icon"] = icon;
    if (entCat) doc["ent_cat"] = entCat;

    JsonObject dev = doc["dev"].to<JsonObject>();
    dev["ids"] = "lumina_" + deviceId_;
    dev["name"] = deviceName_;
    dev["mdl"] = "LuminaGrowX";
    dev["sw"] = FW_VERSION;
    dev["mf"] = "SleXx88";

    String payload;
    serializeJson(doc, payload);
    client_.publish(topic.c_str(), payload.c_str(), true);
}

void MqttCtrl::sendDiscovery_() {
    if (!client_.connected()) return;
    Serial.println("[MQTT] Sending HA Discovery...");

    // Basic Sensors
    publishDiscovery_("sensor", "temp_c", "Temperatur", "°C", "temperature", "measurement", nullptr, nullptr, 1);
    publishDiscovery_("sensor", "humi_rh", "Luftfeuchtigkeit", "%", "humidity", "measurement", nullptr, nullptr, 1);
    publishDiscovery_("sensor", "vpd_kpa",          "Leaf VPD",        "kPa", "pressure",    "measurement", nullptr,           nullptr,       2);
    publishDiscovery_("sensor", "vpd_air_kpa",      "Air VPD",         "kPa", "pressure",    "measurement", nullptr,           nullptr,       2);
    publishDiscovery_("sensor", "vpd_leaf_offset_c","Blatt-Offset",    "°C",  "temperature", "measurement", "mdi:thermometer", "diagnostic",  2);
    publishDiscovery_("sensor", "leaf_temp_c",      "Blatttemperatur", "°C",  "temperature", "measurement", "mdi:leaf",        nullptr,       1);
    publishDiscovery_("sensor", "dew_c",            "Taupunkt",        "°C",  "temperature", "measurement", nullptr,           nullptr,       1);
    
    publishDiscovery_("sensor", "temp_out_c", "Temp Außen", "°C", "temperature", "measurement", nullptr, nullptr, 1);
    publishDiscovery_("sensor", "humi_out_rh", "RH Außen", "%", "humidity", "measurement", nullptr, nullptr, 1);

    // Fans & Light
    publishDiscovery_("sensor", "fan_pct", "Abluftlüfter 1", "%", nullptr, "measurement", "mdi:fan", nullptr, 0);
    publishDiscovery_("sensor", "fan_rpm", "Abluftlüfter 1 RPM", "rpm", nullptr, "measurement", "mdi:fan", nullptr, 0);
    publishDiscovery_("sensor", "fan2_pct", "Abluftlüfter 2", "%", nullptr, "measurement", "mdi:fan", nullptr, 0);
    publishDiscovery_("sensor", "fan2_rpm", "Abluftlüfter 2 RPM", "rpm", nullptr, "measurement", "mdi:fan", nullptr, 0);
    publishDiscovery_("sensor", "fan3_pct", "Umluftlüfter", "%", nullptr, "measurement", "mdi:fan", nullptr, 0);
    publishDiscovery_("sensor", "light_pct", "Licht", "%", nullptr, "measurement", "mdi:led-strip", nullptr, 0);
    publishDiscovery_("sensor", "grow.led_plan_pct", "LED Tagessoll (Ablauf)", "%", nullptr, "measurement", "mdi:calendar-clock", nullptr, 1);
    publishDiscovery_("sensor", "grow.led_target_pct", "LED Tagessoll (angepasst)", "%", nullptr, "measurement", "mdi:led-strip-variant", nullptr, 1);
    // Grenzen wie lumina::led::TRIM_MIN_PCT/TRIM_MAX_PCT (Firmware prüft sie erneut)
    publishNumberDiscovery_("led_trim", "LED-Anpassung", "led_trim_pct", -30, 10, 1, "%", "mdi:brightness-percent", "config");
    
    // Distance
    publishDiscovery_("sensor", "tof_mm", "Abstand", "mm", "distance", "measurement", "mdi:ruler", nullptr, 0);
    publishDiscovery_("sensor", "plant_height_mm", "Pflanzenhöhe", "mm", "distance", "measurement", "mdi:sprout", nullptr, 0);
    // Ohne Tagesschwankung: steigt mit dem Wachstum, sinkt nur bei Rückschnitt
    publishDiscovery_("sensor", "plant_growth_mm", "Wuchshöhe", "mm", "distance", "measurement", "mdi:tape-measure", nullptr, 0);
    publishDiscovery_("sensor", "plant_height_raw_mm", "Pflanzenhöhe (Roh)", "mm", "distance", "measurement", "mdi:sprout-outline", "diagnostic", 0);

    // Binary Status
    publishDiscovery_("binary_sensor", "door_open", "Tür", nullptr, "door", nullptr);
    publishDiscovery_("binary_sensor", "water_low", "Wasserstand niedrig", nullptr, "problem", nullptr, "mdi:water-alert");
    publishDiscovery_("binary_sensor", "pump_on", "Pumpe (Luft)", nullptr, "running", nullptr);
    publishDiscovery_("binary_sensor", "nebulizer_on", "Vernebler", nullptr, nullptr, nullptr, "mdi:air-humidifier", nullptr);
    publishDiscovery_("binary_sensor", "light_on", "LED Beleuchtung", nullptr, nullptr, nullptr, "mdi:led-on");
    publishDiscovery_("binary_sensor", "fan_on", "Abluftlüfter Status", nullptr, "running", nullptr);

    // Stepper
    publishDiscovery_("sensor", "stepper.pos_mm", "Lampen Höhe", "mm", nullptr, "measurement", "mdi:arrow-up-down", nullptr, 1);
    publishDiscovery_("binary_sensor", "stepper.moving", "Motor fährt", nullptr, "moving", nullptr);
    publishDiscovery_("binary_sensor", "stepper.homing", "Referenzfahrt", nullptr, nullptr, nullptr, "mdi:home-search");
    publishDiscovery_("binary_sensor", "stepper.uart_ok", "Motor UART OK", nullptr, "connectivity", nullptr, nullptr, "diagnostic");
    publishDiscovery_("binary_sensor", "stepper.enabled", "Motor bestromt", nullptr, "power", nullptr, "mdi:engine", "diagnostic");

    // Diagnose-Log
    publishDiagDiscovery_();
    publishDiscovery_("sensor", "diag.reset_reason", "Neustart-Grund", nullptr, nullptr, nullptr, "mdi:restart-alert", "diagnostic");
    publishDiscovery_("sensor", "diag.motor_on", "Motor-Einschaltungen", nullptr, nullptr, "total_increasing", "mdi:counter", "diagnostic", 0);
    publishDiscovery_("sensor", "diag.events", "Diagnose-Ereignisse", nullptr, nullptr, "total_increasing", "mdi:counter", "diagnostic", 0);

    // Grow & Info
    publishDiscovery_("sensor", "grow.phase", "Phase", nullptr, nullptr, nullptr, "mdi:sprout");
    publishDiscovery_("sensor", "grow.day", "Tag", "d", nullptr, "total_increasing", "mdi:calendar-today", nullptr, 0);
    publishDiscovery_("sensor", "grow.total_days", "Gesamttage", "d", nullptr, nullptr, "mdi:calendar-range", "diagnostic", 0);
    publishDiscovery_("sensor", "seed", "Sorte", nullptr, nullptr, nullptr, "mdi:seed");

    // Trocknung
    publishDiscovery_("binary_sensor", "drying.active", "Trocknung aktiv", nullptr, "running", nullptr, "mdi:hanger");
    publishDiscovery_("binary_sensor", "drying.ready", "Trocknung bereit", nullptr, nullptr, nullptr, "mdi:check-circle");
    publishDiscovery_("binary_sensor", "drying.holding", "Trocknung Zieldauer erreicht", nullptr, nullptr, nullptr, "mdi:timer-check");
    publishDiscovery_("sensor", "drying.day", "Trocknungstag", "d", nullptr, nullptr, "mdi:calendar-today", nullptr, 0);
    publishDiscovery_("sensor", "drying.state_text", "Trocknungszustand", nullptr, nullptr, nullptr, "mdi:hanger");
    publishDiscovery_("sensor", "drying.stage_text", "Trocknungsstand", nullptr, nullptr, nullptr, "mdi:progress-check");
    publishDiscovery_("sensor", "drying.rh_target", "Trocknung Ziel-Feuchte", "%", "humidity", "measurement", nullptr, nullptr, 1);
    publishDiscovery_("sensor", "drying.erh", "Gleichgewichtsfeuchte (ERH)", "%", "humidity", "measurement", nullptr, nullptr, 1);
    publishDiscovery_("sensor", "drying.lead_fan", "Trocknung aktiver Lüfter", nullptr, nullptr, nullptr, "mdi:fan", "diagnostic", 0);
    publishDiscovery_("sensor", "drying.fresh_remain_s", "Nächster Frischluft-Puls", "s", "duration", nullptr, nullptr, "diagnostic", 0);

    // Update Entity & Manual Button (Button stays prominent)
    publishUpdateDiscovery_("firmware", "Firmware Update");
    publishButtonDiscovery_("start_update", "Firmware Update starten", "mdi:update", nullptr, "install", "{{ 'online' if value_json.update_available else 'offline' }}");
    
    // Additional Update Sensors (Progress in main, Latest in diagnostic)
    publishDiscovery_("binary_sensor", "update_available", "Update verfügbar", nullptr, "update", nullptr, "mdi:package-down", "diagnostic");
    publishDiscovery_("sensor", "upd_latest", "Neueste Version", nullptr, nullptr, nullptr, "mdi:github", "diagnostic");
    publishDiscovery_("sensor", "upd_progress", "Update Fortschritt", "%", nullptr, nullptr, "mdi:progress-download", nullptr, 0);

    // System Diagnostic
    publishDiscovery_("sensor", "health.state", "System Status", nullptr, nullptr, nullptr, "mdi:heart-pulse", "diagnostic");
    publishDiscovery_("binary_sensor", "health.modules.dac", "Modul: LED-Treiber", nullptr, "connectivity", nullptr, nullptr, "diagnostic");
    publishDiscovery_("binary_sensor", "health.modules.sht_in", "Modul: SHT Innen", nullptr, "connectivity", nullptr, nullptr, "diagnostic");
    publishDiscovery_("binary_sensor", "health.modules.sht_out", "Modul: SHT Außen", nullptr, "connectivity", nullptr, nullptr, "diagnostic");
    publishDiscovery_("binary_sensor", "health.modules.tof", "Modul: ToF-Sensor", nullptr, "connectivity", nullptr, nullptr, "diagnostic");
    publishDiscovery_("binary_sensor", "health.modules.rtc", "Modul: Echtzeituhr", nullptr, "connectivity", nullptr, nullptr, "diagnostic");
    
    publishDiscovery_("sensor", "esp_temp", "Chip Temperatur", "°C", "temperature", "measurement", "mdi:cpu-64-bit", "diagnostic", 1);
    publishDiscovery_("sensor", "rssi", "WLAN Signal", "dBm", "signal_strength", "measurement", nullptr, "diagnostic", 0);
    publishDiscovery_("sensor", "uptime_s", "Laufzeit", "s", "duration", "total_increasing", nullptr, "diagnostic", 0);
    publishDiscovery_("sensor", "ip", "IP Adresse", nullptr, nullptr, nullptr, "mdi:ip-network", "diagnostic");
    publishDiscovery_("sensor", "ssid", "WLAN SSID", nullptr, nullptr, nullptr, "mdi:wifi", "diagnostic");
    publishDiscovery_("binary_sensor", "wifi_connected", "WLAN verbunden", nullptr, "connectivity", nullptr, nullptr, "diagnostic");
    publishDiscovery_("binary_sensor", "internet_ok", "Internet OK", nullptr, "connectivity", nullptr, nullptr, "diagnostic");
}
