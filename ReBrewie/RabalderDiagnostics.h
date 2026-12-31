#pragma once
#include <stdint.h>
#include <stddef.h>

// Main-loop-only, best-effort data. Never called from an ISR.
// The existing acknowledgement, status and notification frames are unchanged.
enum RBEvent : uint8_t {
  RB_IDENTITY=1, RB_RESET=2, RB_START=3, RB_RESUME=4, RB_NEXT=5,
  RB_TRANSFER_STOP=6, RB_STEP_ACCEPT=7, RB_RECIPE_PUMPS=8,
  RB_RECIPE_VALVES=9, RB_EFFECTIVE_PUMPS=10, RB_EFFECTIVE_VALVES=11,
  RB_VALVES_SKIPPED=12, RB_SPARGE_STATE=13, RB_FILL_STATE=14,
  RB_SPARGE_TIMEOUT=15, RB_CALIBRATION=16, RB_STEP_COMPLETE=17,
  RB_PAUSE=18, RB_DROPPED=19, RB_THERMAL_FAULT=20, RB_THERMAL_BLOCK=21,
  RB_PUMP_MODE=22, RB_PUMP_DRY=23, RB_VALVE_FAULT=24, RB_VALVE_TRIP=25, RB_VALVE_BLOCK=26, RB_STEP_RETRY=27,
  RB_ROUTE_BEGIN=28, RB_ROUTE_ACTIVATE=29, RB_ROUTE_CANCEL=30, RB_ROUTE_INHIBIT=31,
  RB_VALVE_QUEUE=32, RB_VALVE_MOVE=33, RB_VALVE_OVERFLOW=34, RB_ACTUATOR=35,
  RB_TRANSITION=36
};
#ifndef RB_DIAGNOSTICS
#define RB_DIAGNOSTICS 1
#endif
#ifndef RB_BUILD_ID
#define RB_BUILD_ID 0UL
#endif

#if RB_DIAGNOSTICS
class RBDiagnostics {
  struct Record {
    uint32_t seq, ms;
    uint16_t step, values[4];
    uint8_t event;
  };
  static const uint8_t Capacity = 64; // bounded lifecycle bursts; no heap allocation
  Record queue[Capacity];
  uint8_t head=0, count=0;
  uint32_t seq=0, dropped=0;
  // 4.1.0 resets its serial watchdog on every complete line, including debug.
  // Never allow diagnostics to act as a separate heartbeat.
  uint32_t statusAt=0;
  uint8_t statusBudget=0;
  static const uint8_t StatusWindowMs=25;
  static const uint8_t FramesPerStatus=3;

  static void hex(char*& p, uint32_t v, uint8_t digits) {
    while (digits) {
      uint8_t n = (v >> (4 * --digits)) & 15;
      *p++ = n < 10 ? '0'+n : 'A'+n-10;
    }
  }
  static void field(char*& p, uint32_t v, uint8_t digits) {
    *p++ = ',';
    hex(p, v, digits);
  }
  template<class Port>
  static bool emit(Port& port, const Record& r) {
    // Exactly 52 bytes including CRLF; fits the AVR UART TX ring (63 free bytes).
    char line[52];
    char* p=line;
    *p++='!'; *p++='R'; *p++='B'; *p++='1';
    field(p,r.seq,8); field(p,r.ms,8); field(p,r.event,2);
    field(p,r.step,4);
    for (uint8_t i=0;i<4;i++) field(p,r.values[i],4);
    *p++='\r'; *p++='\n';
    const uint8_t length=p-line;
    if (port.availableForWrite() < length) return false;
    port.write(reinterpret_cast<const uint8_t*>(line),length);
    return true;
  }
public:
  void log(uint32_t ms, int16_t step, RBEvent event,
           uint16_t a=0, uint16_t b=0, uint16_t c=0, uint16_t d=0) {
    ++seq;
    if (count==Capacity) { if (dropped!=UINT32_MAX) ++dropped; return; }
    Record& r=queue[(head+count)%Capacity];
    r.seq=seq; r.ms=ms; r.step=static_cast<uint16_t>(step); r.event=event;
    r.values[0]=a; r.values[1]=b; r.values[2]=c; r.values[3]=d;
    ++count;
  }
  // Called only for the existing status writer, after its normal Serial.print().
  // A short write or missing CRLF must not open a diagnostic window.
  void noteStatus(const char* frame, size_t expected, size_t written, uint32_t ms) {
    statusBudget=0;
    if (expected==written && expected>=3 &&
        frame[expected-2]=='\r' && frame[expected-1]=='\n') {
      statusAt=ms;
      statusBudget=FramesPerStatus;
    }
  }
  template<class Port>
  void drain(Port& port, uint32_t ms, int16_t step) {
    if (!statusBudget) return;
    if (uint32_t(ms-statusAt)>=StatusWindowMs) { statusBudget=0; return; }
    // Never wait for UART space; at most one complete line per main-loop call.
    if (count) {
      if (emit(port,queue[head])) { head=(head+1)%Capacity; --count; --statusBudget; }
    } else if (dropped) {
      Record r={seq+1,ms,static_cast<uint16_t>(step),
                {static_cast<uint16_t>(dropped>>16),static_cast<uint16_t>(dropped),0,0},
                RB_DROPPED};
      if (emit(port,r)) { ++seq; dropped=0; --statusBudget; }
    }
  }
};
#endif

#ifdef ARDUINO
#include <Arduino.h>
extern int8_t currStep;
#if RB_DIAGNOSTICS
static RBDiagnostics rbDiagnostics;
static inline void RBLog(RBEvent event, uint16_t a=0, uint16_t b=0, uint16_t c=0, uint16_t d=0) {
  rbDiagnostics.log(millis(), currStep, event, a, b, c, d);
}
#else
static inline void RBLog(RBEvent, uint16_t=0, uint16_t=0, uint16_t=0, uint16_t=0) {}
#endif
#endif
