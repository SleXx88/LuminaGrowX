#include "diag_log.h"
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <stdarg.h>
#include <time.h>

namespace diag {

static const size_t RING = 48;  // reicht für den Bootvorgang, bevor die Hauptschleife abholt
static Entry    s_ring[RING];
static size_t   s_head = 0, s_tail = 0;  // head = nächster freier Platz
static uint32_t s_count = 0, s_dropped = 0;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

void event(const char* cat, const char* fmt, ...) {
  Entry e;
  e.ms = millis();
  const time_t t = time(nullptr);
  e.epoch = (t >= 1700000000) ? (uint32_t)t : 0;
  const char* tn = pcTaskGetName(nullptr);
  strlcpy(e.task, tn ? tn : "?", sizeof(e.task));
  strlcpy(e.cat, cat ? cat : "?", sizeof(e.cat));
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(e.msg, sizeof(e.msg), fmt, ap);
  va_end(ap);

  Serial.printf("[DIAG] %s: %s (%s)\n", e.cat, e.msg, e.task);

  portENTER_CRITICAL(&s_mux);
  s_count++;
  const size_t next = (s_head + 1) % RING;
  if (next == s_tail) {  // voll: ältesten Eintrag verwerfen
    s_tail = (s_tail + 1) % RING;
    s_dropped++;
  }
  s_ring[s_head] = e;
  s_head = next;
  portEXIT_CRITICAL(&s_mux);
}

bool pop(Entry& out) {
  bool ok = false;
  portENTER_CRITICAL(&s_mux);
  if (s_tail != s_head) {
    out = s_ring[s_tail];
    s_tail = (s_tail + 1) % RING;
    ok = true;
  }
  portEXIT_CRITICAL(&s_mux);
  return ok;
}

uint32_t eventCount()   { return s_count; }
uint32_t droppedCount() { return s_dropped; }

const char* resetReasonText() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:   return "Einschalten/Flashen";
    case ESP_RST_EXT:       return "Externer Reset";
    case ESP_RST_SW:        return "Software-Neustart";
    case ESP_RST_PANIC:     return "Absturz (Panic)";
    case ESP_RST_INT_WDT:   return "Interrupt-Watchdog";
    case ESP_RST_TASK_WDT:  return "Task-Watchdog";
    case ESP_RST_WDT:       return "Watchdog";
    case ESP_RST_DEEPSLEEP: return "Deep-Sleep";
    case ESP_RST_BROWNOUT:  return "Unterspannung (Brownout)";
    case ESP_RST_SDIO:      return "SDIO";
    default:                return "Unbekannt";
  }
}

}  // namespace diag
