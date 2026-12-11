# Pinbelegung

Alle Pins sind in [`include/lumina_config.h`](../include/lumina_config.h) festgelegt. Wer an der Hardware etwas ändert, passt zuerst diese Datei an und danach diese Tabelle.

| GPIO | Konstante | Richtung | Funktion |
|---|---|---|---|
| 1 | `FAN_PWM_LED` | PWM | Umluftlüfter an der LED, über MOSFET (ohne Tacho) |
| 2 | `FAN_PWM` | PWM | Abluftlüfter 1 |
| 4 | `NEBULIZER_EN` | Ausgang | Vernebler über MOSFET, HIGH = an |
| 5 | `DOOR_SWITCH_PIN` | Eingang, Pullup | Türschalter, LOW = Tür zu |
| 6 | `AP_RESET_PIN` | Eingang, Pullup | Taster, beim Start 5 s halten = Hotspot, 10 s = Werksreset |
| 7 | `FAN2_PWM` | PWM | Abluftlüfter 2 |
| 8 | `I2C1_SDA` | I2C | Bus 1 (`Wire`), Daten |
| 9 | `I2C1_SCL` | I2C | Bus 1 (`Wire`), Takt |
| 10 | `Stepper::EN` | Ausgang | TMC2209 Enable, LOW = aktiv |
| 11 | `Stepper::DIR` | Ausgang | TMC2209 Drehrichtung |
| 12 | `Stepper::STEP` | Ausgang | TMC2209 Schrittimpuls |
| 13 | `Stepper::DIAG` | Eingang | TMC2209 Diagnose (StallGuard) |
| 14 | `TOF_XSHUT` | Ausgang | VL53L0X ein/aus |
| 15 | `FAN_TACHO` | Eingang | Drehzahl Abluftlüfter 1 |
| 16 | `FAN2_TACHO` | Eingang | Drehzahl Abluftlüfter 2 |
| 17 | `Stepper::UART_TX` | UART | ESP32 sendet an TMC2209 (PDN) |
| 18 | `Stepper::UART_RX` | UART | ESP32 empfängt von TMC2209 (PDN) |
| 21 | `I2C2_SDA` | I2C | Bus 2 (`Wire1`), Daten |
| 40 | `WATER_LEVEL_STATE` | Eingang, Pullup | Schwimmerschalter, HIGH = Wasser zu niedrig |
| 41 | `PUMP_EN` | Ausgang | Luftpumpe |
| 47 | `I2C2_SCL` | I2C | Bus 2 (`Wire1`), Takt |
| 48 | `LED_RGB` | Ausgang | Status-LED WS2812B |

## I2C-Busse

| Bus | Pins | Takt | Geräte |
|---|---|---|---|
| Bus 1 (`Wire`) | SDA 8, SCL 9 | 100 kHz | SHT41 innen (0x44, Klemme CH 1A), GP8211 LED-Dimmung (0x58, Klemme CH 1B) |
| Bus 2 (`Wire1`) | SDA 21, SCL 47 | 100 kHz | SHT41 außen (0x44, Klemme CH 2B), VL53L0X (0x29, Klemme CH 2A), DS3231 (0x68, auf der Platine) |

Beim Start versucht die Firmware, einen hängenden Bus freizutakten, bevor sie ihn öffnet.

## Hinweise

- **Schrittmotor:** Der TMC2209 wird über UART konfiguriert (115200 Baud). TX und RX laufen über ein Y-Kabel mit 1-kΩ-Widerstand auf den einen PDN-Pin des Treibers.
- **Lüfter:** PWM mit 25 kHz und 8 Bit Auflösung.
- **Schwimmerschalter:** Ohne angeschlossenen Schalter zieht der Pullup den Eingang dauerhaft auf „zu niedrig“. Die Firmware warnt deshalb erst, wenn der Schalter einmal „OK“ gemeldet hat.
- **GPIO 4** war früher der Analogeingang für einen MQ-Gassensor. Heute schaltet er den Vernebler.
