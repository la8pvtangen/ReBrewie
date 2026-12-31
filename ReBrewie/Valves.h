#ifndef Valves_h
#define Valves_h

#include <Arduino.h>
#include "B20Plus.h"
// Valves
#define VALVE_MASH_IN       0
#define VALVE_BOIL_RET      1
#define VALVE_OUTLET        2
#define VALVE_COOL          3
#define VALVE_HOP_4         4
#define VALVE_HOP_3         5
#define VALVE_HOP_2         6
#define VALVE_HOP_1         7
#define VALVE_MASH_RET      8
#define VALVE_BOIL_IN       9
#define VALVE_OPEN_ANGLE    10
#define VALVE_CLOSE_ANGLE   225
#define VALVE_PINCH_ANGLE   132
#define VALVE_OPEN          1
#define VALVE_CLOSE         0

// Valve structures
extern volatile uint8_t* Valve_Port[10];
extern uint8_t Valve_Bitmask[10];
extern uint8_t valveState[10];
extern uint8_t valveError[10];
extern uint16_t valveFaultLatch; // main-loop latch; bits 0..9 valve, bit 15 invalid index
void Valve_Fault_Trip(uint8_t valve, uint16_t current, uint8_t target);
extern uint16_t valveLastCurrent[10]; // averaged ADC sample, not angle feedback

extern uint8_t valvePWM;
extern uint8_t valveCount;

bool setValve(uint8_t, uint8_t);
void Valve_Process();
void Valve_Cancel();
bool Valve_Movement_Busy();
uint32_t Valve_Epoch();
bool Valve_Queue_Overflow();
void Valve_Event(uint8_t event,uint8_t valve,uint16_t target,uint16_t detail);

#endif

