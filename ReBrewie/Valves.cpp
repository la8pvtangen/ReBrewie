#include "Valves.h"
#include "RBRouteLifecycle.h"

#ifdef  B20
volatile uint8_t* Valve_Port[10]  = { &PORTA, &PORTA, &PORTJ, &PORTJ, &PORTA, &PORTA, &PORTA, &PORTA, &PORTA, &PORTA };
uint8_t Valve_Bitmask[10]         = { 0x01,   0x08,   0x02,   0x01,   0x10,   0x20,   0x40,   0x80,   0x02,   0x04 };
#else
volatile uint8_t* Valve_Port[10]  = { &PORTJ, &PORTJ, &PORTJ, &PORTJ, &PORTA, &PORTA, &PORTA, &PORTA, &PORTA, &PORTC };
uint8_t Valve_Bitmask[10]         = { 0x04,   0x08,   0x20,   0x40,   0x20,   0x08,   0x80,   0x10,   0x40,   0x02 };
#endif
uint8_t valveState[10]            = {    1,      1,      1,      1,      1,      1,      1,      1,      1,      1 };
uint8_t valveError[10]            = {    0,      0,      0,      0,      0,      0,      0,      0,      0,      0 };
uint16_t valveLastCurrent[10] = {0};
uint16_t valveFaultLatch = 0;
uint8_t valvePWM = 0;
uint8_t valveCount = 0;

struct ValveAction {
  uint8_t valve;
  uint16_t angle;
};
static const uint8_t ValveQueueCapacity = 10;
static ValveAction valveQueue[ValveQueueCapacity];
static uint8_t valveQueueCount = 0;
static uint8_t valveQueueHead = 0;
static bool valveMoving = false;
static uint8_t valveMovingIndex = 0;
static uint16_t valveMovingAngle = 0;
static uint32_t valveMoveStart = 0;
static uint32_t valveMoveSum = 0;
static uint16_t valveMoveSamples = 0;
static uint16_t valveRequested[10] = {255,255,255,255,255,255,255,255,255,255};
static uint32_t valveEpoch = 1;
static bool valveQueueOverflow = false;
static uint8_t valveQueuePressure = 0;

uint32_t Valve_Epoch(){return valveEpoch;}
bool Valve_Queue_Overflow(){return valveQueueOverflow;}

bool Valve_Movement_Busy() {
  return valveMoving || valveQueueCount != 0;
}

void Valve_Cancel() {
  TIMSK4 &= ~(_BV(TOIE4) + _BV(OCIE4A));
  digitalWrite(PWR_EN_SERVO, LOW);
  valveMoving = false;
  valveQueueCount = 0;
  valveQueueHead = 0;
  valveMoveSamples = 0;
  valveMoveSum = 0;
  valveQueueOverflow=false;
  ++valveEpoch;if(!valveEpoch)++valveEpoch;
  for(uint8_t i=0;i<10;i++)valveRequested[i]=255;
  valveQueuePressure=0;
  Valve_Event(RB_VALVE_EVENT_CANCEL,255,0,0);
}

static uint16_t normalizeValveAngle(uint8_t angle) {
  if (angle == 0) return VALVE_CLOSE_ANGLE;
  if (angle == 1 || angle == 255) return VALVE_OPEN_ANGLE;
  if (angle <= VALVE_CLOSE_ANGLE) return angle;
  return UINT16_MAX;
}

static bool queueHasAction(uint8_t valve,uint16_t angle) {
  if (valveMoving && valveMovingIndex==valve && valveMovingAngle==angle) return true;
  if (valveQueueCount) {
    const uint8_t tail=(uint8_t)((valveQueueHead+valveQueueCount-1)%ValveQueueCapacity);
    if (valveQueue[tail].valve==valve && valveQueue[tail].angle==angle) return true;
  }
  return false;
}

// Main-loop only. The existing qualified low-current threshold is unchanged.
static void latchValveFault(uint8_t valve, uint16_t current, uint8_t target) {
  const uint16_t bit = valve < 10 ? (uint16_t)(1U << valve) : 0x8000U;
  if (!(valveFaultLatch & bit)) {
    valveFaultLatch |= bit;
    Valve_Fault_Trip(valve, current, target);
  }
}

bool setValve(uint8_t valve, uint8_t angle) {
  if (valve >= 10) {
    latchValveFault(valve, UINT16_MAX, angle);
    Serial.println("!Bad Valve Index");
    return false;
  }
  const uint16_t setAngle = normalizeValveAngle(angle);
  if (setAngle == UINT16_MAX) {
    latchValveFault(valve, UINT16_MAX, angle);
    Serial.println("!Bad Valve Setpoint");
    return false;
  }
  if (valveFaultLatch) return false;
  if (valveRequested[valve] == setAngle && !valveMoving && valveState[valve] == setAngle) {
    digitalWrite(PWR_EN_SERVO, LOW);
    return valveState[valve] > VALVE_CLOSE_ANGLE;
  }
  valveRequested[valve] = setAngle;
  bool replaced=false;
  for(uint8_t i=0;i<valveQueueCount;i++) {
    const uint8_t index=(uint8_t)((valveQueueHead+i)%ValveQueueCapacity);
    if(valveQueue[index].valve==valve) {
      if(valveQueue[index].angle!=setAngle) {
        valveQueue[index].angle=setAngle;
      }
      replaced=true;
      break;
    }
  }
  if(!replaced && !queueHasAction(valve,setAngle)) {
    if (valveQueueCount >= ValveQueueCapacity) {
      valveQueueOverflow=true;
      Valve_Event(RB_VALVE_EVENT_OVERFLOW,valve,setAngle,valveQueueCount);
      latchValveFault(valve,UINT16_MAX,setAngle);
      Valve_Cancel();
      return false;
    }
    const uint8_t tail=(uint8_t)((valveQueueHead+valveQueueCount)%ValveQueueCapacity);
    valveQueue[tail].valve=valve;
    valveQueue[tail].angle=setAngle;
    valveQueueCount++;
    if(++valveQueuePressure>=32) {
      valveQueueOverflow=true;
      Valve_Event(RB_VALVE_EVENT_OVERFLOW,valve,setAngle,valveQueuePressure);
      latchValveFault(valve,UINT16_MAX,setAngle);
      Valve_Cancel();
      return false;
    }
  }
  return false;
}

void Valve_Process() {
  if (valveFaultLatch) {
    Valve_Cancel();
    return;
  }
  if (!valveMoving) {
    if (valveQueueCount==0) return;
    const ValveAction action=valveQueue[valveQueueHead];
    valveQueueHead=(uint8_t)((valveQueueHead+1)%ValveQueueCapacity);
    valveQueueCount--;
    if (valveState[action.valve]==action.angle) {
      valveRequested[action.valve]=action.angle;
      return;
    }
    valveMoving=true;
    valveMovingIndex=action.valve;
    valveMovingAngle=action.angle;
    Valve_Event(RB_VALVE_EVENT_START,action.valve,(uint16_t)action.angle,0);
    valveMoveStart=millis();
    valveMoveSum=0;
    valveMoveSamples=0;
    valveQueuePressure=0;
    valveState[action.valve]=255;
    digitalWrite(PWR_EN_SERVO,HIGH);
    valvePWM=action.valve;
    TCNT4=ICR4;
    OCR4A=1200+(uint16_t)(action.angle*10);
    TIMSK4|=_BV(TOIE4)+_BV(OCIE4A);
  }
  const uint32_t elapsed=millis()-valveMoveStart;
  if (elapsed<650) {
    valveMoveSum+=analogRead(I_VALVES);
    valveMoveSamples++;
    return;
  }
  if (elapsed<800) return;
  TIMSK4 &= ~(_BV(TOIE4)+_BV(OCIE4A));
  digitalWrite(PWR_EN_SERVO,LOW);
  const uint16_t valveI=valveMoveSamples ? (uint16_t)(valveMoveSum/valveMoveSamples) : 0;
  valveLastCurrent[valveMovingIndex]=valveI;
  valveMoving=false;
  if (valveI<30) {
    if (valveError[valveMovingIndex]<255) valveError[valveMovingIndex]++;
    valveState[valveMovingIndex]=255;
    latchValveFault(valveMovingIndex,valveI,(uint8_t)valveMovingAngle);
    Valve_Cancel();
    return;
  }
  if (valveI<90) {
  } else {
    valveError[valveMovingIndex]=0;
  }
  valveState[valveMovingIndex]=(uint8_t)valveMovingAngle;
  valveRequested[valveMovingIndex]=(uint16_t)valveMovingAngle;
  valveQueuePressure=0;
  Valve_Event(RB_VALVE_EVENT_COMPLETE,valveMovingIndex,(uint16_t)valveMovingAngle,valveI);
}

ISR(TIMER4_COMPA_vect){
  cli();
  *Valve_Port[valvePWM] &= ~Valve_Bitmask[valvePWM];
  sei();
}

ISR(TIMER4_OVF_vect){
  cli();
  *Valve_Port[valvePWM] |= Valve_Bitmask[valvePWM];
  sei();
}

