#include "Pump.h"
#include "Valves.h"
#ifdef __AVR__
#include <util/atomic.h>
#endif

// Pump L/min = 0.04 * _pumpSpeed + 0.8

Pump::Pump(uint8_t pin, bool channel) :
  pumpTicks(nullptr), _pumpPin(pin), _pumpChannel(channel), _pumpTach(0),
  _pumpSpeed(0), _pumpSpeedRestart(0), _pumpDiag(0), _pumpCurrent(0),
  _pumpFlow(0), _dryRun(0), _cloggedCount(0), _pumpDry(false),
  _pumpIsClogged(false), _pumpCount(0), _pumpEnable(false), _running(false),
  _pumpOut(false), _pumpState(0), _expectedRPM(0), _expectedCurrent(0),
  _flowRate(0), _flowTotal(0), _pumpTime(millis()) {
  _pumpPin = pin;
  pinMode(_pumpPin, OUTPUT);
  digitalWrite(_pumpPin, LOW);
  _pumpChannel = channel;
  _pumpIsClogged = false;
  _pumpDry = false;
  _flowTotal = 0.0;
}

void Pump::Pump_Speed_Control(float current) {
  if (valveFaultLatch && (_pumpEnable || _pumpSpeed)) {
    setPumpSpeed(0);
  }
  _pumpCurrent = current;

  // Snapshot and clear together while preserving the previous interrupt
  // state. This prevents a pulse lost between separate read and clear.
  // Widen the ISR sample (not the existing cumulative flow protocol).
  uint32_t tempTime = millis();
  const uint32_t elapsed = tempTime - _pumpTime;
  if (!elapsed || !pumpTicks) return;
  uint16_t ticks = 0;
#ifdef __AVR__
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    ticks = *pumpTicks;
    *pumpTicks = 0;
  }
#else
  // Host-only single-threaded simulator.
  ticks = *pumpTicks;
  *pumpTicks = 0;
#endif
  _pumpTach = (float)ticks/(float)elapsed*1000.0;
  _pumpTime = tempTime;
  _pumpFlow += ticks;
  // Expected current for speed:
  _expectedCurrent = 0.007155*_pumpSpeed*_pumpSpeed - 0.346564*_pumpSpeed + 28.425309;
  // Expected RPM for speed:
  _expectedRPM = -0.001234*_pumpSpeed*_pumpSpeed + 0.932027*_pumpSpeed - 10.832309;

  // Pump Flow Estimation
  float pumpSpeedf = (float)_pumpSpeed;
  if (_pumpSpeed > 0) {
    float minCurrent = 0.004471*pumpSpeedf*pumpSpeedf-0.095061*pumpSpeedf+22.881203;
    float diffCurrent = _pumpCurrent - minCurrent;
    if (diffCurrent > 0) {
      _flowRate = _flowScale*26.0*pow((_pumpCurrent - minCurrent),0.333);
    } else {
      _flowRate = 0;
    }
    _flowTotal += _flowRate;
  }
  
  if (_pumpEnable) {
    switch(_pumpState) {
      case 0: // Running
        if (_pumpCount++ > 3) {
          _pumpDiag = 1;

          if (_pumpTach == 0) {
            _cloggedCount++;
            if (_cloggedCount > 4) {
              _pumpIsClogged = true;
            }
          } else {
            _pumpIsClogged = false;
          }
        }
        if (_pumpCurrent < (_expectedCurrent*.75)) {
          // Pump may be running dry
          _dryRun++;
          if (_pumpCurrent < 35) {
            // Not on? Resend DAC value
            writeDAC();
          }
        } else {
          if (_dryRun > 0) {
            _dryRun--;
          }
        }
        if (_dryRun > 5) {
          _pumpDiag = 2;
          if (_dryRun > 15  && !_pumpDry) {
            _pumpState++;
            _pumpCount = 0;
          }
        }
        break;
      case 1: // Sensing Dry
        if (_pumpOut) {
          // Valve movement is blocking. Stop the active DAC command before
          // altering the shared return/inlet routing for the pump-out retry.
          _stopPump();
          setValve(VALVE_BOIL_RET, VALVE_PINCH_ANGLE);
          if (valveFaultLatch) return;
          setValve(VALVE_MASH_RET, VALVE_PINCH_ANGLE);
          if (valveFaultLatch) return;
          setValve(VALVE_BOIL_IN, VALVE_CLOSE);
          if (valveFaultLatch) return;
          setValve(VALVE_MASH_IN, VALVE_CLOSE);
          if (valveFaultLatch) return;
          _pumpState++;
        } else {
          _pumpDry = true;
          _pumpState = 4;
          _stopPump(); // Preserve inherited ordinary dry/retry behavior.
        }
        _pumpCount = 0;
        break;
      case 2: // Pump again to remove every drop of water
        if (_pumpCount++ > 4 && !Valve_Movement_Busy()) {
          _pumpSpeedRestart = 150;
          _setPumpSpeed();
          _pumpState++;
          _pumpCount = 0;
          _dryRun = 0;
        } else if (_pumpCount > 1) {
          //setValve(VALVE_BOIL_RET, VALVE_PINCH_ANGLE);
          //setValve(VALVE_MASH_RET, VALVE_CLOSE);
        }
        break;
      case 3: // Stop pumping
        if (_pumpCount++ > 3) {
          if (_pumpCurrent < (_expectedCurrent*.75)) {
            // Pump may be running dry
            _pumpDiag = 2;
            _dryRun++;
          } else {
            if (_dryRun > 0) {
              _dryRun--;
            }
            _pumpDiag = 1;
          }
          if (_pumpCount > 20 || _dryRun > 5) {
            // Terminal pump-out: stop the DAC before closing the return
            // valves. Preserve the dry flag for the recipe scheduler, but
            // don't allow an automatic restart while awaiting a new step.
            _stopPump();
            _pumpEnable = false;
            _pumpState = 0;
            _pumpCount = 0;
            _pumpDry = true;
            _pumpOut = false;
            setValve(VALVE_MASH_RET, VALVE_CLOSE);
            if (valveFaultLatch) return;
            setValve(VALVE_BOIL_RET, VALVE_CLOSE);
          }
        }
        break;
      case 4: // Restart pump
        if (_pumpCount++ > 2) {
          _setPumpSpeed();
          _pumpState = 5;
        }
        break;
      case 5: // Restart monitor, quicker dry detection
        if (_pumpCount++ > 1) {
          if (_pumpCurrent < (_expectedCurrent*.75)) {
            // Pump may be running dry
            _pumpDiag = 2;
            _dryRun++;
            if (_pumpCurrent < 35) {
              // Not on? Resend DAC value
              writeDAC();
            }
          } else {
            if (_dryRun > 0) {
              _dryRun--;
            }
            _pumpDiag = 1;
          }
          if (_dryRun > 3) {
            _stopPump();
            _pumpState = 4;
          }
        }
        break;
      default: 
        _pumpState = 0;
        break;
    }
  } else {
    _dryRun = 0;
    _running = false;
    _pumpDiag = 0;
  }
}

void Pump::setPumpSpeed(uint8_t pumpSpeed) {
  if (valveFaultLatch) pumpSpeed = 0;
  // A new external command always starts in ordinary mode. Only a pump-out
  // recipe explicitly arms the special routing after its final speed command.
  _pumpOut = false;
  if (pumpSpeed > 220) {
    pumpSpeed = 220;
  }
  _pumpSpeed = pumpSpeed;
  _pumpCount = 0;
  _pumpState = 0;
  writeDAC();
  _pumpIsClogged = false;
  _cloggedCount = 0;
  _dryRun = 0;
  _pumpDry = false;
  if (_pumpSpeed == 0) {
    _running = false;
    _pumpDiag = 0;
    _pumpEnable = false;
    _pumpOut = false;
    //digitalWrite(_pumpPin, LOW);
  } else {
    _running = true;
    _pumpDiag = 255;
    PORTH |= 0x80;
    digitalWrite(_pumpPin, HIGH);
    _pumpEnable = true;
    _pumpSpeedRestart = _pumpSpeed;
    _flowTotal = 0;
  }
}

void Pump::_setPumpSpeed() {
  if (valveFaultLatch) { setPumpSpeed(0); return; }
  _pumpSpeed = _pumpSpeedRestart;
  _pumpCount = 0;
  writeDAC();
  _pumpIsClogged = false;
  _cloggedCount = 0;
  _dryRun = 0;
  _pumpDry = false;
  if (_pumpSpeed == 0) {
    _running = false;
    _pumpDiag = 0;
    _pumpEnable = false;
    //digitalWrite(_pumpPin, LOW);
  } else {
    _running = true;
    _pumpDiag = 255;
    PORTH |= 0x80;
    digitalWrite(_pumpPin, HIGH);
    _pumpEnable = true;
  }
}

void Pump::_stopPump() {
  _pumpSpeed = 0;
  _pumpCount = 0;
  writeDAC();
  _pumpIsClogged = false;
  _cloggedCount = 0;
  _dryRun = 0;
  _pumpDry = false;
  _running = false;
  _pumpDiag = 0;
}

void Pump::writeDAC() {
  uint16_t dataPack = (valveFaultLatch ? 0 : _pumpSpeed) << 4;
  if (_pumpChannel) {
    dataPack |= 0x8000;
  } else {
    dataPack &= ~0x8000;
  }
  dataPack |= 0x1000;
  uint8_t data1 = (uint16_t)dataPack >> 8;
  uint8_t data2 = dataPack & 0x00FF;
  SPI.beginTransaction(SPISettings(250000, MSBFIRST, SPI_MODE0));
  //pinMode(53, OUTPUT);
  digitalWrite(SPEED_CTRL_CS, LOW);
  SPI.transfer(data1);
  SPI.transfer(data2);
  digitalWrite(SPEED_CTRL_CS, HIGH);
  //pinMode(53, INPUT);
  SPI.endTransaction();
}

void Pump::setPumpOut() {
  _pumpOut = !valveFaultLatch;
}

bool Pump::isRunning() {
  return _running;
}

float Pump::pumpTach() {
  return _pumpTach;
}

uint16_t Pump::pumpFlow() {
  return _pumpFlow;
}

float Pump::flowRate() {
  return _flowRate;
}

float Pump::flowTotal() {
  return _flowTotal;
}

void Pump::setFlowScale(float scale) {
  _flowScale = scale;
}

uint8_t Pump::pumpDiag() {
  return _pumpDiag;
}

bool Pump::pumpIsDry() {
  return _pumpDry;
}

bool Pump::pumpIsClogged() {
  bool clogged = _pumpIsClogged;
  _pumpIsClogged = false;
  return clogged;
}

void Pump::pumpFlowReset() {
  _pumpFlow = 0;
}

