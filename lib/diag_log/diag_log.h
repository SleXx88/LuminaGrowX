#pragma once
#include <Arduino.h>

/*
  Diagnose-Ereignisse (Motor, Lüfter, LED, Tür, Neustart ...)
  -------------------------------------------------------------------------------
  - diag::event() ist aus jedem Task aufrufbar (nicht aus ISRs), puffert nur im
    RAM und blockiert nie – auch nicht bei gehaltenem Stepper-Mutex.
  - WebCtrl holt die Einträge in der Hauptschleife mit pop() ab, schreibt sie in
    /diag_log.csv und meldet jedes Ereignis per MQTT an Home Assistant.
*/
namespace diag {

struct Entry {
  uint32_t ms;        // millis() beim Ereignis
  uint32_t epoch;     // Unix-Zeit, 0 = Uhrzeit war noch nicht gesetzt
  char     task[12];  // auslösender FreeRTOS-Task (loopTask, async_tcp, ...)
  char     cat[8];    // Kategorie: BOOT, MOTOR, FAN, LED, TUER, DRY, ...
  char     msg[112];
};

void event(const char* cat, const char* fmt, ...) __attribute__((format(printf, 2, 3)));
bool pop(Entry& out);

uint32_t    eventCount();    // Ereignisse seit Boot
uint32_t    droppedCount();  // wegen vollem RAM-Puffer verworfen
const char* resetReasonText();

}  // namespace diag
