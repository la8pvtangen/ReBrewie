#include <OneWire.h>
#include <DallasTemperature.h>
#include <SPI.h>
#include <string.h>

#include "Brewie.h"
#include "Pump.h"
#include "Heater.h"
#include "Valves.h"
#include "Pressure.h"
#include "Notifications.h"
#include "RabalderDiagnostics.h"

// Brewie Version setup
#include "B20Plus.h"
//#include "B20.h"

// Global Configurations
uint8_t spargePumpSpeed = 100;      // Reduce sparging pumping speed

const uint8_t mcuVersion = 7;

// Brewie Command variables
char brewieData[120];                  // Raw data from Olimex
char brewieCommand[24][2];             // Store received information position and length
char echoMessage[120];                 // Echo buffer for echoing issued commands back to Olimex
uint8_t echoCount = 0;

// Flags and indicators
bool powerOn = false;
bool calibrationSent = false;
bool newStep = false;
bool newCommand = false;
bool brewiePause = false;
bool stepActive = false;
bool spargeOverride = false;
bool spargeFlowFault = false;
bool brewieWaterFill = false;
bool waterFilled = false;
bool brewing = false;
bool fanOverride = false;
bool safetyShutdown = false;
// Qualified thermal faults survive recipe handoffs and notification congestion.
// Bit 0: cooling E006, bit 1: mash E007, bit 2: boil E008.
uint8_t thermalFaultLatch = 0;
uint8_t pendingThermalFaults = 0;
uint16_t pendingValveFaults = 0; // E200..E209; survives software reset
bool waterOverride = false;
bool fastWaterReadings = false;
bool brewieStepRequestFlag = false;
bool requestNextStep = false;
uint8_t stepChangeState = 0;
uint32_t stepChangeTime = 0;

// MCU step variables
int16_t brewieStepBuffer[22];
int16_t brewieStep[22];
int8_t currStep = -1;
uint16_t totalTime = 0;
uint16_t stepTime = 0;
int16_t leftTime = 0;
bool lastStep = false;

// Calibration to be loaded by P80 command
float toLiter = 266.000;
float toLiterNull = 2515.0;
float mashDelta = 0.0;
float boilDelta = 0.0;
float pressureTempCal = 18.0;

// One Wire Temperature Sensors (2 for B20+, 3 for B20)
OneWire* MashTempPin;
OneWire* BoilTempPin;
DallasTemperature* MashTemp;
DallasTemperature* BoilTemp;
DeviceAddress mashAddress;
DeviceAddress boilAddress;
#ifdef B20
OneWire ChassisTempPin(CHASSIS_TEMP);
DallasTemperature BoilTemp(&ChassisTempPin);
DeviceAddress chassisAddress;
#endif

// Sensor Variables
uint8_t massAddress = 25;             // Default for my machine
uint16_t massSensor = 0;
int16_t massFast = 0;
int16_t massOffset = 0;
bool validMass = false;
float waterVolume = 0;
uint16_t massTemp = 0;
float massTempInC = 0.0;
float acCurrent = 0;
float acPeakCurrent = 0;
float acMeasure  = 0;
float machineVoltage = 0;
float boardTemp = 0;
float inlet1A = 0;
float inlet2A = 0;
float servosA = 0;
float boilPumpA = 460;
float mashPumpA = 480;
float pumpTemp = 0;
float waterInletTemp = 18.0;        // From Mass Sensor (default ~18C)
float lineFrequency = 0.0;

float mashTankVolume = 0.0;
float boilTankVolume = 0.0;

// Heater Control Variables (to pass to Heater Object)
float mashTemp = 0.00;
float boilTemp = 0.00;

uint32_t statusTime = millis();
uint32_t waterTime = millis();
uint32_t leftOverTime = 0;

// Interrupt Variables
volatile uint16_t mashTicks = 0;
volatile uint16_t boilTicks = 0;
volatile bool powerButton = false;
volatile bool drainButton = false;

Brewie* brewie;
Pump* mashPump;
Pump* boilPump;

void setup() {
  Initialize_2560();
}

void loop() {
  if (powerOn) {
    Process_Sensors();
    brewie->Temperature_Control();
    Check_Qualified_Thermal_Faults();
    if (digitalRead(POWER_BUTTON) == HIGH) {
      powerButton = true;
    }
    if (digitalRead(DRAIN_BUTTON) == HIGH) {
      drainButton = true;      
    }
    if (Brewie_Read() == false) {
      // If no command over UART, Process
      Fill_Boil_Tank();
      if (stepTime > 1) {
        Step_Complete();
      }
      Run_Sparge();
      Fast_Water_Readings();
    }
  } else {
    if (digitalRead(POWER_BUTTON) == HIGH) {
      Power_On();
    }
    Brewie_Read();
  }
  Brewie_Status();
#if RB_DIAGNOSTICS
  if (!Serial.available()) rbDiagnostics.drain(Serial, millis(), currStep);
#endif
}

// 4.1.0 retransmits an unacknowledged P103/P204 with the original ID.
// Keep only the immediately preceding complete command, and only suppress
// byte-for-byte retries of these two non-idempotent operations. Do not apply
// this filter to Stop, Pause, fault notifications or other commands.
bool Brewie_IsStepRetry(uint8_t charCount) {
  static uint8_t priorId = 0;
  static uint8_t priorLength = 0;
  static uint32_t priorAt = 0;
  static char priorPayload[sizeof(brewieData)-4];
  const uint8_t length = (uint8_t)brewieData[1];
  const uint8_t id = (uint8_t)brewieData[0];
  const bool complete = length <= sizeof(priorPayload) &&
                        charCount == (uint16_t)length + 3;
  const bool recipe = complete && length > 4 &&
                      memcmp(&brewieData[2], "P103 ", 5) == 0;
  const bool next = complete && length == 4 &&
                    memcmp(&brewieData[2], "P204", 4) == 0;
  if (!recipe && !next) {
    priorLength = 0;
    return false;
  }
  const uint32_t now = millis();
  const uint32_t age = now - priorAt;
  // A bounded window avoids indefinitely suppressing a legitimate command
  // if the frontend reconnects or its 8-bit packet ID is reused.
  if (priorLength == length && priorId == id && age <= 10000UL &&
      memcmp(priorPayload, &brewieData[2], length) == 0) {
    RBLog(RB_STEP_RETRY, id, recipe ? 103 : 204, age, length);
    return true;
  }
  priorId = id;
  priorLength = length;
  priorAt = now;
  memcpy(priorPayload, &brewieData[2], length);
  return false;
}

bool Brewie_Read() {
  static uint8_t count = 0;
  static uint32_t lastByte = 0;
  static bool receiving = false;
  if (receiving && millis() - lastByte > 100UL) receiving = false;
  // Bound work per invocation; never wait for a partial header.
  for (uint8_t budget = 0; budget < 32 && Serial.available(); ++budget) {
    const int raw = Serial.read();
    if (raw < 0) break;
    const uint8_t b = (uint8_t)raw;
    if (!receiving) {
      if (b == 'void Brewie_ACK_Write() {
  Serial.print("$");
  Serial.write(1);
  Serial.write(brewieData[0]);
  Serial.write(0x2A);
  Serial.write(0x0D);
  Serial.write(0x0A);
}

void Brewie_Status_Write() {
  // Build up status string
  uint8_t brewieLength = 0;
  char statusMessage[255];
  
  if (currStep == -1) {
    brewieLength  = sprintf(statusMessage, "%d\t%u\t\t\t", currStep, totalTime);
  } else {
    brewieLength  = sprintf(statusMessage, "%d\t%u\t%u\t%u\t", currStep, totalTime, stepTime, leftTime);
  }
  uint8_t reportedThermalFaults = 0;
  uint16_t reportedValveFaults = 0;
  if (requestNextStep && !thermalFaultLatch && !valveFaultLatch) {
    requestNextStep = false;
    brewieLength += sprintf(&statusMessage[brewieLength], "P103,");
  } else {
    uint8_t slots = notificationCount;
    for(uint8_t x = 0; x < notificationCount; x++) {
      brewieLength += sprintf(&statusMessage[brewieLength], "%s,", brewieMessage[x]);
    }
    // Preserve the existing four-code limit. A full normal queue defers,
    // rather than discards, latched fault reporting.
    for (uint8_t i = 0; i < 3 && slots < 4; ++i) {
      const uint8_t bit = 1 << i;
      if (pendingThermalFaults & bit) {
        brewieLength += sprintf(&statusMessage[brewieLength], "E00%d,", 6 + i);
        reportedThermalFaults |= bit;
        ++slots;
      }
    }
    for (uint8_t i = 0; i < 10 && slots < 4; ++i) {
      const uint16_t bit = 1U << i;
      if (pendingValveFaults & bit) {
        brewieLength += sprintf(&statusMessage[brewieLength], "E20%d,", i);
        reportedValveFaults |= bit;
        ++slots;
      }
    }
  }
  brewieLength += sprintf(&statusMessage[brewieLength], "V%d\t", mcuVersion);
  brewieLength += sprintf(&statusMessage[brewieLength], "%u\t", (uint16_t)massSensor);
  brewieLength += floatToStringAppend(&waterVolume, &statusMessage[brewieLength]);
  float floatTemp = mashTemp - mashDelta;
  brewieLength += floatToStringAppend(&floatTemp, &statusMessage[brewieLength]);
  floatTemp = boilTemp - boilDelta;
  brewieLength += floatToStringAppend(&floatTemp, &statusMessage[brewieLength]);
  floatTemp = mashTemp*10.0;
  brewieLength += floatToStringAppend(&floatTemp, &statusMessage[brewieLength]);
  floatTemp = boilTemp*10.0;
  brewieLength += floatToStringAppend(&floatTemp, &statusMessage[brewieLength]);
  floatTemp = mashPump->pumpTach();
  brewieLength += floatToStringAppend(&floatTemp, &statusMessage[brewieLength]);
  floatTemp = boilPump->pumpTach();
  brewieLength += floatToStringAppend(&floatTemp, &statusMessage[brewieLength]);
  brewieLength += sprintf(&statusMessage[brewieLength], "%u\t", mashPump->pumpDiag());
  floatTemp = mashPumpA;
  brewieLength += floatToStringAppend(&floatTemp, &statusMessage[brewieLength]);
  brewieLength += sprintf(&statusMessage[brewieLength], "%u\t", boilPump->pumpDiag());
  floatTemp = boilPumpA;
  brewieLength += floatToStringAppend(&floatTemp, &statusMessage[brewieLength]);
  brewieLength += sprintf(&statusMessage[brewieLength], "%u\t\%u\t%u\t", (uint8_t)brewie->MashHeaterOn(), (uint8_t)brewie->BoilHeaterOn(), (uint16_t)boardTemp);
  if (newCommand) {
    brewieLength += sprintf(&statusMessage[brewieLength], "%s", echoMessage);
  }
  brewieLength += sprintf(&statusMessage[brewieLength], "\t");
  floatTemp = acMeasure;
  brewieLength += floatToStringAppend(&floatTemp, &statusMessage[brewieLength]);
  floatTemp = mashPump->flowTotal();
  brewieLength += floatToStringAppend(&floatTemp, &statusMessage[brewieLength]);
  floatTemp = brewie->GetBoilingPoint();
  brewieLength += floatToStringAppend(&floatTemp, &statusMessage[brewieLength]);
  floatTemp = massTempInC;
  brewieLength += floatToStringAppend(&floatTemp, &statusMessage[brewieLength]);
  floatTemp = boilPump->flowTotal();
  brewieLength += floatToStringAppend(&floatTemp, &statusMessage[brewieLength]);
  brewieLength += sprintf(&statusMessage[brewieLength], "%u", (uint16_t)(acCurrent*10.0));

  brewieLength += sprintf(&statusMessage[brewieLength], "\r\n");
  
  const size_t rbStatusWritten = Serial.print(statusMessage);
  if (rbStatusWritten == brewieLength) {
    pendingThermalFaults &= ~reportedThermalFaults;
    pendingValveFaults &= ~reportedValveFaults;
  }
#if RB_DIAGNOSTICS
  rbDiagnostics.noteStatus(statusMessage, brewieLength, rbStatusWritten, millis());
#endif
}

void Brewie_Command_Decode() {
  static uint8_t hopTanksOpen = 0;
  const size_t payloadLength = strlen(&brewieData[2]);
  if ((size_t)echoCount + (echoCount ? 1 : 0) + payloadLength < sizeof(echoMessage)) {
    if (echoCount) echoMessage[echoCount++] = ',';
    memcpy(&echoMessage[echoCount], &brewieData[2], payloadLength + 1);
    echoCount += payloadLength;
  }
  
  if (brewieData[2] == 'P') {
    // Last two digits of command 
    uint8_t commandNum = (brewieData[4]-0x30)*10+(brewieData[5]-0x30);
  
    if (brewieData[3] == '1') {
      // A latched thermal fault requires the existing reset path. Do not
      // let direct output commands or buffered recipes undo the shutdown.
      if (valveFaultLatch) {
        RBLog(RB_VALVE_BLOCK, valveFaultLatch, 100 + commandNum);
        return;
      }
      if (thermalFaultLatch) {
        RBLog(RB_THERMAL_BLOCK, thermalFaultLatch, 100 + commandNum);
        return;
      }
      if (commandNum == 3) {
        Brewie_Step();
      } else if (commandNum == 10) {
        digitalWrite(INLET_1, HIGH);
      } else if (commandNum == 11) {
        digitalWrite(INLET_1, LOW);
      } else if (commandNum == 24) {
        mashPump->setPumpSpeed(255);
      } else if (commandNum == 25) {
        mashPump->setPumpSpeed(0);
      } else if (commandNum == 26) {
        boilPump->setPumpSpeed(255);
      } else if (commandNum == 27) {
        boilPump->setPumpSpeed(0);
      } else if (commandNum == 28) {
        brewie->SetCooling();
        brewie->setTemperatures(-1.0, atof(&brewieData[brewieCommand[1][0]])/10.0);
      } else if (commandNum == 29) {
        brewie->setTemperatures(-1.0, 0);
        brewie->SetHeating();
      } else if (commandNum == 12) {
        setValve(VALVE_MASH_IN, VALVE_OPEN);
      } else if (commandNum == 13) {
        setValve(VALVE_MASH_IN, VALVE_CLOSE);
      } else if (commandNum == 14) {
        setValve(VALVE_BOIL_IN, VALVE_OPEN);
      } else if (commandNum == 15) {
        setValve(VALVE_BOIL_IN, VALVE_CLOSE);
      } else if (commandNum == 16) {
        setValve(VALVE_HOP_1, VALVE_OPEN);
        hopTanksOpen++;
      } else if (commandNum == 17) {
        setValve(VALVE_HOP_1, VALVE_CLOSE);
        hopTanksOpen--;
      } else if (commandNum == 18) {
        setValve(VALVE_HOP_2, VALVE_OPEN);
        hopTanksOpen++;
      } else if (commandNum == 19) {
        setValve(VALVE_HOP_2, VALVE_CLOSE);
        hopTanksOpen--;
      } else if (commandNum == 20) {
        setValve(VALVE_HOP_3, VALVE_OPEN);
        hopTanksOpen++;
      } else if (commandNum == 21) {
        setValve(VALVE_HOP_3, VALVE_CLOSE);
        hopTanksOpen--;
      } else if (commandNum == 22) {
        setValve(VALVE_HOP_4, VALVE_OPEN);
        hopTanksOpen++;
      } else if (commandNum == 23) {
        setValve(VALVE_HOP_4, VALVE_CLOSE);
        hopTanksOpen--;
      } else if (commandNum == 30) {
        setValve(VALVE_COOL, VALVE_OPEN);
      } else if (commandNum == 31) {
        setValve(VALVE_COOL, VALVE_CLOSE);
      } else if (commandNum == 32) {
        setValve(VALVE_OUTLET, VALVE_OPEN);
      } else if (commandNum == 33) {
        setValve(VALVE_OUTLET, VALVE_CLOSE);
      } else if (commandNum == 34) {
        setValve(VALVE_MASH_RET, VALVE_OPEN);
      } else if (commandNum == 35) {
        setValve(VALVE_MASH_RET, VALVE_CLOSE);
      } else if (commandNum == 36) {
        setValve(VALVE_BOIL_RET, VALVE_OPEN);
      } else if (commandNum == 37) {
        setValve(VALVE_BOIL_RET, VALVE_CLOSE);
      } else if (commandNum == 50) {
        brewie->setTemperatures(atof(&brewieData[brewieCommand[1][0]])/10.0, -1.0);
        safetyShutdown = false;
      } else if (commandNum == 51) {
        brewie->SetHeating();
        brewie->setTemperatures(-1.0, atof(&brewieData[brewieCommand[1][0]])/10.0);
        safetyShutdown = false;
      }
    } else if (brewieData[3] == '2') {
      if (commandNum == 0) {            // Start
        if (spargeFlowFault || thermalFaultLatch || valveFaultLatch) {
          if (valveFaultLatch) RBLog(RB_VALVE_BLOCK, valveFaultLatch, 200);
          if (thermalFaultLatch) RBLog(RB_THERMAL_BLOCK, thermalFaultLatch, 200);
          Serial.println("!Start blocked: unresolved fault");
          if (!valveFaultLatch) Brewie_Pause();
          RBLog(RB_START, 0, 1);
        } else {
        //statusTime = millis();
        totalTime = 0;
        brewing = true;
        acMeasure = 0;
        brewieStepRequestFlag = true;
        digitalWrite(VENT_FAN, HIGH);
        digitalWrite(POWER_FAN, HIGH);
        brewie->Start();
        EnableNotifications(true);
        RBLog(RB_IDENTITY, 15, mcuVersion, (RB_BUILD_ID >> 16), RB_BUILD_ID & 0xFFFF);
        RBLog(RB_START, 1, 0);
        }
      } else if (commandNum == 1) {     // Pause
        Brewie_Pause();
      } else if (commandNum == 2) {     // Continue
        if (spargeFlowFault || thermalFaultLatch || valveFaultLatch) {
          if (valveFaultLatch) RBLog(RB_VALVE_BLOCK, valveFaultLatch, 202);
          if (thermalFaultLatch) RBLog(RB_THERMAL_BLOCK, thermalFaultLatch, 202);
          Serial.println("!Resume blocked: unresolved fault");
          if (!valveFaultLatch) Brewie_Pause();
          RBLog(RB_RESUME, 0, 1);
        } else {
        brewing = true;
        brewiePause = false;
        if (safetyShutdown || errorNotification) {
          // Possible error has occured, let user bypass
          EnableNotifications(false);
          waterOverride = true;
        } else {
          EnableNotifications(true);
        }
        safetyShutdown = false;
        errorNotification = false;
        Process_Step();
        digitalWrite(VENT_FAN, HIGH);
        digitalWrite(POWER_FAN, HIGH);
        RBLog(RB_RESUME, 1, 0);
        }
      } else if (commandNum == 4) {     // Next step
        if (!thermalFaultLatch && !valveFaultLatch && (brewieStepRequestFlag == false || lastStep == true)) {
          // Stop autonomous transfer before releasing its ownership.
          if (spargeOverride || brewieWaterFill) {
            mashPump->setPumpSpeed(0);
            boilPump->setPumpSpeed(0);
            digitalWrite(INLET_1, LOW);
            digitalWrite(INLET_2, LOW);
            RBLog(RB_TRANSFER_STOP, 1, spargeOverride, brewieWaterFill);
          } else if (currStep >= 0 && (brewieStep[STEP_PRIMARY] == 4 || brewieStep[STEP_PRIMARY] == 5)) {
            // Manual departure from pump-out cancels both output commands
            // even if the successor recipe has not arrived yet.
            mashPump->setPumpSpeed(0);
            boilPump->setPumpSpeed(0);
            digitalWrite(INLET_1, LOW);
            digitalWrite(INLET_2, LOW);
            RBLog(RB_TRANSFER_STOP, 4);
          }
          requestNextStep = true;
          stepActive = false;
          brewieWaterFill = false;
          spargeOverride = false;
          RBLog(RB_NEXT, 1);
        } else {
          RBLog(RB_NEXT, 0);
        }
      } else if (commandNum == 5) {     // Developer Mode/Fast water readings
        if (brewieData[brewieCommand[1][0]] == '1') {
          //brewing = true;
          powerOn = true;
          fanOverride = true;
          fastWaterReadings = true;
          digitalWrite(VENT_FAN, HIGH);
          digitalWrite(POWER_FAN, HIGH);
          EnableNotifications(false);
        } else {
          fanOverride = false;
          brewing = false;
          fastWaterReadings = false;
        }
      }
    } else if (brewieData[3] == '8') {
      // Load calibration constants to MCU
      calibrationSent = true;
      digitalWrite(POWER_LIGHT, HIGH);
      toLiter = atof(&brewieData[brewieCommand[1][0]]);
      toLiterNull = atof(&brewieData[brewieCommand[2][0]]);
      mashDelta = atof(&brewieData[brewieCommand[3][0]]);
      boilDelta = atof(&brewieData[brewieCommand[4][0]]);
      float boilingPoint = atof(&brewieData[brewieCommand[5][0]]);
      if (boilingPoint < 86.0) {
        boilingPoint = 100.0;
      }
      brewie->SetBoilingPoint(boilingPoint);
      Power_On();
    } else if (brewieData[3] == '9') {
      if (commandNum == 98) {
        if (currStep != -1) {
          if (brewieCommand[0][0] == 0) {
            brewiePause = true; 
            Close_All_Valves();
            hopTanksOpen = 0;
          } 
        } 
        if (brewieData[brewieCommand[1][0]] == '1') {
          digitalWrite(DRAIN_LIGHT, HIGH);
        } else if (brewieData[brewieCommand[1][0]] == '0') {
          digitalWrite(DRAIN_LIGHT, LOW);
        }
      }
      if (commandNum == 99) {
        if (brewieCommand[0][0] == 1) {
          Power_Off();
        } else {
          Close_All_Valves();
          Brewie_Reset();
          EnableNotifications(false);
          hopTanksOpen = 0;
        }
      }
    }
  }

  if (boilPump->isRunning()) {
    if (hopTanksOpen > 0) {
      boilPump->setPumpSpeed(75+50*(hopTanksOpen-1));
    }
  }
}

uint8_t floatToStringAppend(float* data, char* str) {
  dtostrf(*data, 6, 6, str);
  char start = 6;
  start += sprintf(&str[start], "\t");
  return start;
}

void Brewie_Step() {
  if (brewieStepBuffer[0] == -1) {
    for (uint8_t go = 0; go < 22; go++) {
      brewieStepBuffer[go] = 0;
    }
    bool negativeField = false;
    for (uint8_t commands = 1; commands <= brewieCommand[0][0]; commands++) {
      for (uint8_t len = 0; len < brewieCommand[commands][1]; len++) {
        uint8_t b = brewieData[brewieCommand[commands][0]+len];
        // Numeric P103 fields should never carry '-'. If the host planner
        // emitted a negative (seen with unsorted hop schedules), skip the
        // sign byte so the magnitude parses correctly, and flag P303.
        if (b == '-') {
          negativeField = true;
          continue;
        }
        brewieStepBuffer[commands-1] += b - 0x30;
        if (brewieCommand[commands][1] - len > 1) {
          brewieStepBuffer[commands-1] *= 10;
        }
      }
    }
    newStep = true;
    // Signal that a new step was received from the previous step request
    brewieStepRequestFlag = false;
    if (negativeField) {
      AddNotification("P303");
    }
  } else {
    if (AddNotification("E300")) {
      Brewie_Pause();
    }
  }
}

void Step_Change() {
  if (brewing && !spargeFlowFault && !thermalFaultLatch && !valveFaultLatch) {
    if (!stepActive && newStep) {
      if (brewieStepBuffer[0] >= 0) {
        for (uint8_t go = 0; go < 22; go++) {
          brewieStep[go] = brewieStepBuffer[go];
          brewieStepBuffer[go] = 0;
        }
        brewieStepBuffer[0] = -1;
        // A newly accepted recipe step must not inherit autonomous routing.
        if (spargeOverride || brewieWaterFill) {
          mashPump->setPumpSpeed(0);
          boilPump->setPumpSpeed(0);
          digitalWrite(INLET_1, LOW);
          digitalWrite(INLET_2, LOW);
          RBLog(RB_TRANSFER_STOP, 2, spargeOverride, brewieWaterFill);
        }
        spargeOverride = false;
        brewieWaterFill = false;
        // Reset internal state while both autonomous modes are inactive.
        Run_Sparge();
        Fill_Boil_Tank();
        leftTime = brewieStep[STEP_TIME];
        stepTime = 0;
        brewiePause = false;
        newStep = false;
        RBLog(RB_STEP_ACCEPT, brewieStep[0]);
        Process_Step();
      }
      waterOverride = false;
    } /*else if (!newStep && !stepActive) {       // Might not be necessary now that I check for this in main loop
      if (brewieStepBuffer[0] == -1) {
        currStep = -1;
      }
    }*/
  }
}

void Process_Step() {
  if (valveFaultLatch) return;
  // Skip steps if they seem to be of no practical use
  bool zeroTimeStep = false;
  // Autonomous routing modifies local actuator requests, not recipe data.
  int16_t effective_STEP_MASH_PUMP = brewieStep[STEP_MASH_PUMP];
  int16_t effective_STEP_BOIL_PUMP = brewieStep[STEP_BOIL_PUMP];
  int16_t effective_STEP_MASH_INLET = brewieStep[STEP_MASH_INLET];
  int16_t effective_STEP_BOIL_RETURN = brewieStep[STEP_BOIL_RETURN];
  int16_t effective_STEP_MASH_RETURN = brewieStep[STEP_MASH_RETURN];
  int16_t effective_STEP_BOIL_INLET = brewieStep[STEP_BOIL_INLET];
  currStep = brewieStep[0];
  RBLog(RB_RECIPE_PUMPS, effective_STEP_MASH_PUMP, effective_STEP_BOIL_PUMP,
        brewieStep[STEP_PRIMARY], brewieStep[STEP_SECONDARY]);
  RBLog(RB_RECIPE_VALVES, effective_STEP_MASH_INLET, effective_STEP_BOIL_RETURN,
        effective_STEP_MASH_RETURN, effective_STEP_BOIL_INLET);

  float mashSetTemp = (float)brewieStep[STEP_MASH_TEMP]/10.0;
  float boilSetTemp = (float)brewieStep[STEP_BOIL_TEMP]/10.0;
  
  brewie->SetHeating();

  digitalWrite(INLET_1, LOW);
  digitalWrite(INLET_2, LOW);
  //spargeOverride = false;
  //brewieWaterFill = false;

  // Decide what the step goal is
  switch(brewieStep[STEP_PRIMARY]) {
    case 0: // No known step
      break;
    case 1: // Water inlet
      // Run water fill routine
      brewieWaterFill = true;
      break;
    case 2: // Mash Temp
      break;
    case 3: // Boil Temp
      break;
    case 4: // Mash Pump Empty (armed after final speed assignment)
      break;
    case 5: // Boil Pump Empty (armed after final speed assignment)
      break;
    case 6: // Run for time
      // If boil step, circulate to prevent scorching
      if (brewieStep[STEP_TIME] == 0) {
        zeroTimeStep = true;
      }
      break;
    case 7: // Hard Boil
      // Circulate to prevent scorching
      brewieStep[STEP_BOIL_TEMP] = 1000;
      boilSetTemp = ((float)brewieStep[STEP_BOIL_TEMP])/10.0;
      break;
    case 8: // Last Step? Prompt? Pause?
      /*if (brewieStep[STEP_TIME] == 0) {
        lastStep = true;
        requestNextStep = true;
      }*/
      break;
    case 9: // Might not exist
      break;
    case 10: // Cool Step/Unclogging step
      brewie->SetCooling();
      break;
    default: 
      break;
  }
  switch(brewieStep[STEP_SECONDARY]) {
    case 0: // Anything to process?
      break;
    case 1: // Unknown!
      break;
    case 2: // Sparge and Water Calibration (Same as P205?)
      if (effective_STEP_MASH_PUMP > 0) {
        spargeOverride = true;
        spargePumpSpeed = effective_STEP_MASH_PUMP;
        // Override sparge valve and pump settings since they change on their own
        effective_STEP_MASH_PUMP = 0;
        effective_STEP_BOIL_PUMP = 0;
        effective_STEP_MASH_INLET = 0;
        effective_STEP_BOIL_RETURN = 0;
        effective_STEP_MASH_RETURN = 0;
        effective_STEP_BOIL_INLET = 0;
      }
      break;
    case 3: // Hop Additions (the valve dance?)
      brewieStep[STEP_BOIL_TEMP] = 1000;
      boilSetTemp = ((float)brewieStep[STEP_BOIL_TEMP])/10.0;
      break;
    case 4: //  Enable water inlet with no water quantity specified
      // Applied after valve commands complete successfully.
      break;
    case 5: // Boil initial fill? (Water for mash tank)
      //mashingWater = brewieStep[STEP_WATER]/10.0;
      break;
    case 6: // Boil sparge fill? (Water for boil tank) Run for time? (from unclogging program)
      //spargeWater = brewieStep[STEP_WATER]/10.0;
      break;
    case 8: // Unclogging last step?
      break;
    default: 
      break;
  }

  // Turn off pumps during valve setup
  if (effective_STEP_MASH_RETURN == 0) {
    mashPump->setPumpSpeed(0);
  }
  if (effective_STEP_BOIL_RETURN == 0) {
    boilPump->setPumpSpeed(0);
  }

  // Process valves, but no need to if the step is useless (mainly opening hop valves for no reason)
  if (zeroTimeStep == false) {
    // Valves
    setValve(VALVE_MASH_RET, effective_STEP_MASH_RETURN);
    if (valveFaultLatch) return;
    setValve(VALVE_BOIL_RET, effective_STEP_BOIL_RETURN);
    if (valveFaultLatch) return;
    setValve(VALVE_MASH_IN, effective_STEP_MASH_INLET);
    if (valveFaultLatch) return;
    setValve(VALVE_BOIL_IN, effective_STEP_BOIL_INLET);
    if (valveFaultLatch) return;
    setValve(VALVE_COOL, brewieStep[STEP_COOL_VALVE]);
    if (valveFaultLatch) return;
    setValve(VALVE_HOP_1, brewieStep[STEP_HOP_1]);
    if (valveFaultLatch) return;
    setValve(VALVE_HOP_2, brewieStep[STEP_HOP_2]);
    if (valveFaultLatch) return;
    setValve(VALVE_HOP_3, brewieStep[STEP_HOP_3]);
    if (valveFaultLatch) return;
    setValve(VALVE_HOP_4, brewieStep[STEP_HOP_4]);
    if (valveFaultLatch) return;
    setValve(VALVE_OUTLET, brewieStep[STEP_OUTLET]); 
    if (valveFaultLatch) return;
  }

  mashPump->setPumpSpeed(effective_STEP_MASH_PUMP);
  boilPump->setPumpSpeed(effective_STEP_BOIL_PUMP);
  uint8_t pumpOutMode = 0;
  if (brewieStep[STEP_PRIMARY] == 4 && effective_STEP_MASH_PUMP > 0) {
    mashPump->setPumpOut();
    pumpOutMode = 1;
  } else if (brewieStep[STEP_PRIMARY] == 5 && effective_STEP_BOIL_PUMP > 0) {
    boilPump->setPumpOut();
    pumpOutMode = 2;
  }
  RBLog(RB_PUMP_MODE, pumpOutMode, effective_STEP_MASH_PUMP, effective_STEP_BOIL_PUMP);
  RBLog(zeroTimeStep ? RB_VALVES_SKIPPED : RB_EFFECTIVE_VALVES,
        effective_STEP_MASH_INLET, effective_STEP_BOIL_RETURN,
        effective_STEP_MASH_RETURN, effective_STEP_BOIL_INLET);
  RBLog(RB_EFFECTIVE_PUMPS, effective_STEP_MASH_PUMP, effective_STEP_BOIL_PUMP,
        spargeOverride, brewieWaterFill);

  // Secondary 4 preserves its inlet request, but only after route setup.
  if (brewieStep[STEP_SECONDARY] == 4 && brewieStep[STEP_WATER_INLET] == 1) {
    digitalWrite(INLET_1, HIGH);
  }
  // Turn on water, for automatic cleaning
  if (brewieStep[STEP_WATER] == 0) {
    if (brewieStep[STEP_WATER_INLET] == 1) {
      digitalWrite(INLET_1, HIGH);
    }
  }
  brewie->setTemperatures(mashSetTemp, boilSetTemp);
  
  stepActive = true;
}

bool Step_Complete() {
  bool stepComplete = false;
  if (currStep >= 0) {
    if (stepActive) {
      switch(brewieStep[STEP_PRIMARY]) {
        case 1: // Water inlet, fill to volume, check for water
          if (waterFilled) {
            digitalWrite(INLET_1, LOW);
            stepActive = false;
            brewieWaterFill = false;
            waterFilled = false;
            boilTankVolume = (float)massSensor/toLiter;
          }
          break;
        case 2: // Run to Mash Temperature
          if (brewie->MashTempReached()) {
            stepActive = false;
          }
          break;
        case 3: // Run to Boil Temperature
          if (brewie->BoilTempReached()) {
            stepActive = false;
          }
          break;
        case 4: // Run until Mash Pump empty
          if (mashPump->pumpIsDry()) {
            stepActive = false;
            setValve(VALVE_MASH_RET, VALVE_CLOSE);
            if (valveFaultLatch) return false;
            boilTankVolume += mashTankVolume;
            mashTankVolume = 0.0;
          }
          break;
        case 5: // Run until Boil Pump empty
          if (boilPump->pumpIsDry()) {
            stepActive = false;
            setValve(VALVE_BOIL_RET, VALVE_CLOSE);
            if (valveFaultLatch) return false;
            mashTankVolume = boilTankVolume;
            boilTankVolume = 0.0;
          }
          break;
        case 6: // Run until time complete
          if (leftTime == 0) {
            if (spargeOverride) {
              mashPump->setPumpSpeed(0);
              boilPump->setPumpSpeed(0);
              digitalWrite(INLET_1, LOW);
              digitalWrite(INLET_2, LOW);
              RBLog(RB_TRANSFER_STOP, 3, spargeOverride, brewieWaterFill);
            }
            stepActive = false;
            spargeOverride = false;
          }
          break;
        case 7: // Something to do with total boil time? Force boil? No boil over?
          if (brewie->BoilTempReached()) {
            if (brewieStep[STEP_BOIL_TEMP] > 990) {
              stepActive = false;
            } else {
              brewieStep[STEP_BOIL_TEMP] = 990;
              brewie->setTemperatures(0, ((float)brewieStep[STEP_BOIL_TEMP])/10.0);
            }
          }
          break;
        case 8: // User Interaction
          // Requires user interaction (Never finishes, except calibration and unclogging)
          if (brewieStep[STEP_TIME] < 800) {
            if (leftTime == 0) {
              stepActive = false;
            }
          }
          break;
        case 9: // Water level outlet
          break;
        case 10: // Cooling
          if (brewie->BoilTempReached()) {
            stepActive = false;
          }
          break;
      }
      if (stepActive == false) {
        requestNextStep = true;
        stepComplete = true;
        RBLog(RB_STEP_COMPLETE, brewieStep[STEP_PRIMARY]);
      }
    }
  }
  return stepComplete;
}

void Process_Temperature() {
  //Process 1-Wire Temperatures
  if (powerOn) {
    mashTemp = MashTemp->getTempC(mashAddress);
    boilTemp = BoilTemp->getTempC(boilAddress);
    
    if (mashTemp > -127.0) {
      mashTemp += mashDelta;
    } else {
      if (AddNotification("E115")) {
        Brewie_Pause();
      }
      delete MashTemp;
      MashTempPin->reset();
      MashTemp = new DallasTemperature(MashTempPin);
      MashTemp->begin();
      MashTemp->getAddress(mashAddress, 0);
      MashTemp->setCheckForConversion(true);
      MashTemp->setWaitForConversion(false);
    }
    MashTemp->requestTemperaturesByAddress(mashAddress);

    if (boilTemp > -127.0) {
      boilTemp += boilDelta;
    } else {
      if (AddNotification("E116")) {
        Brewie_Pause();
      }
      delete BoilTemp;
      BoilTempPin->reset();
      BoilTemp = new DallasTemperature(BoilTempPin);
      BoilTemp->begin();
      BoilTemp->getAddress(boilAddress, 0);
      BoilTemp->setCheckForConversion(true);
      BoilTemp->setWaitForConversion(false);
    }
    BoilTemp->requestTemperaturesByAddress(boilAddress);
  }
}

void Process_Sensors() {
  static uint32_t sensorTime = millis();
  static uint32_t sensorArray[5] = { 0, 0, 0, 0, 0 };
  static uint16_t samples = 0;
  static uint32_t massAve = 0;
  static uint8_t massSamp = 0;
  static uint32_t massTime = millis();
  static uint32_t peakTempLast = 0; 
  static uint32_t peakTime = 0;
  static uint32_t peakTime2 = 0;
  static uint8_t peakDetectState = 0;
  //static uint16_t peakSamples = 0;

  float timeDiff = millis() - sensorTime;
  if (timeDiff > 900) {
    sensorTime = millis();
    //Serial.println(samples);

    if (samples > 500) {
      float numSamps = (float)samples;
      acCurrent = ((float)(sensorArray[0]))/numSamps/12.0;
      acMeasure += acCurrent/3600.0*(float)machineVoltage*((float)timeDiff/1000.0);             // Convert back to per sample period basis
      boardTemp = (uint16_t)((((float)analogRead(BOARD_TEMP)*5.0/1023.0)/6.1-0.07)*1000.0);
      inlet1A   = ((float)sensorArray[1])/numSamps;
      inlet2A   = ((float)sensorArray[2])/numSamps;
      boilPumpA = ((float)sensorArray[3])/numSamps;
      mashPumpA = ((float)sensorArray[4])/numSamps;
  
      for (uint8_t clr = 0; clr < 5; clr++) {
        sensorArray[clr] = 0;
      }
      
      samples = 0;
    }
  }
  
  // Process Analog Inputs
  uint16_t acTemp = analogRead(AC_MEAS);
  if (acTemp > 7) {
    acTemp -= 8;
    float peakTemp = (float)acTemp/12.0;
    
    switch(peakDetectState) {
      case 0:
        if (acTemp > 50) {
          // Above noise floor
          //peakStartTime = micros;
          peakDetectState++;
          peakTime = TCNT3;//micros();
          //TCNT3 = 0;
        }
        break;
      case 1:
        if (acTemp > peakTempLast) {
          // Rising current
          peakTempLast = peakTemp;
        } else if (acTemp < (peakTempLast-40)) {
          // Falling current
          peakDetectState++;
        }
        break;
      case 2:
        if (acTemp < 5) {
          // Above noise floor
          //peakEndTime = micros;
          peakDetectState++;
          peakTempLast = 0;
        } 
        break;
      case 3:
        // Round 2
        if (acTemp > 50) {
          // Above noise floor
          //peakStartTime2 = micros;
          peakDetectState++;
          //peakTime2 = TCNT3;
          TCNT3 = 2100;
        }
        break;
      case 4:
        if (acTemp > peakTempLast) {
          // Rising current
          peakTempLast = acTemp;
        } else if (acTemp < (peakTempLast-40)) {
          // Falling current
          peakDetectState++;
          
        }
        break;
      case 5:
        if (acTemp < 5) {
          // Above noise floor
          //peakEndTime = micros;
          //peakDetectState = 0;
          peakTempLast = 0;
          lineFrequency = 250000.0/((float)(peakTime2-peakTime));
        } 
        break;
    }
    
  } else {
    acTemp = 0;
  }
  uint16_t cycleCurrent = 0;
  sensorArray[0] += acTemp;
  uint16_t tempCurrent = analogRead(I_INLET1);
  cycleCurrent += tempCurrent;
  sensorArray[1] += tempCurrent;
  tempCurrent = analogRead(I_INLET2);
  cycleCurrent += tempCurrent;
  sensorArray[2] += tempCurrent;
  tempCurrent = analogRead(I_BOIL_PUMP);
  cycleCurrent += tempCurrent;
  sensorArray[3] += tempCurrent;
  /*if (tempCurrent > 950) {
    Serial.println("!High Current on Boil Pump");
    boilPump->setPumpSpeed(0);
  }*/
  tempCurrent = analogRead(I_MASH_PUMP);
  /*if (tempCurrent > 950) {
    Serial.println("!High Current on Mash Pump");
    mashPump->setPumpSpeed(0);
  }*/
  cycleCurrent += tempCurrent;
  sensorArray[4] += tempCurrent;
  samples++;

  /*if (cycleCurrent > 1800) {
    Serial.println("!Power brownout imminent!");
  }*/

  // Pressure sensor seems to take > 100ms to take a reading
  // Process I2C Weight/Pressure Sensors
  if (millis() - massTime > 44) {
    massTime = millis();

    uint8_t errorCode = PressureReadAll(&massFast, &massTemp, massAddress);
    if (errorCode != 0) {
      massSensor = errorCode;
      TWIInit();
    }

    uint8_t massPlusStatus = (massFast >> 14);
    uint8_t massStatus = (massPlusStatus & 0x03);
    
    // Check status flags for new data or error
    if (massStatus == 0 && errorCode == 0) {
      validMass = true;
      massFast = massFast & 0x3FFF;
      massTempInC = ((float)massTemp/256.0 - 70.0);
      
      // Mass temp sensor is slow to react, but tank temperature is too fast. Split difference?
      float tempAdjust = boilTemp;//(massTempInC + boilTemp)/2.0;
      if (boilTemp > (massTempInC + 5.0)) {
        tempAdjust = massTempInC;
      }
      if (tempAdjust > 0.0) {
        massOffset = (int16_t)(((tempAdjust - pressureTempCal)*toLiter)*0.15);
      } else {
        massOffset = 0;
      }
      if (massFast > massOffset) {
        massFast -= massOffset;
      } else {
        massFast = 0;
      }
      // Don't add to main water level accumulator if reading isn't going to be accurate
      if (boilPump->pumpTach() < 5 && !boilPump->isRunning()) {
        massAve += massFast;
        massSamp++;
      }
    }

    if (massSamp > 7) {
      massSensor = (uint16_t)((float)massAve/(float)massSamp);
      if (fastWaterReadings) {
        int16_t adjMass = (int16_t)massSensor - (int16_t)toLiterNull;
        if (adjMass < 0) {
          adjMass = 0;
        }
        waterVolume = (float)adjMass/toLiter;
      } else {
        if (massSensor > ((uint16_t)toLiterNull)) {
          massSensor -= (uint16_t)toLiterNull;
        } else {
          massSensor = 0;
        }
        waterVolume = (float)massSensor/toLiter;
      }
      massAve = 0;
      massSamp = 0;
    }
  }
}

void Run_Sparge() {
  static uint16_t spargeNull = 0;
  static int16_t boilHigh  = 0;
  static int16_t boilLow = 0;
  static int16_t boilStart = 0;
  static uint16_t mashSide = 2000;
  static uint8_t spargeStep = 0;
  static uint32_t spargeTime = 0;
  static uint16_t flowResult = 0;
  static uint16_t mashFlowResult = 0;
  static float mashTotalFlow = 0.0;
  const uint8_t rbPreviousSparge = spargeStep;
  if (spargeOverride && !brewiePause) {
    switch (spargeStep) {
      case 0:
        mashSide = 2000;
        mashPump->pumpFlowReset();
        boilPump->pumpFlowReset();
        spargeTime = millis();
        spargeStep++;
        break;
      case 1:
        if (millis() - spargeTime > 4000) {
          spargeNull = massSensor;
          // Worth it???
          if (spargeNull < (uint16_t)(22*toLiter)) {
            spargeStep++;
          } else {
            // Too much water error
            if (AddNotification("E012")) {
              Brewie_Pause();
            }
          }
        }
        break;
      case 2:
        if (spargeNull < (uint16_t)(22*toLiter)) {
          // Run mash pump to boil side
          setValve(VALVE_BOIL_RET, VALVE_CLOSE);
          if (valveFaultLatch) return;
          setValve(VALVE_MASH_IN, VALVE_CLOSE);
          if (valveFaultLatch) return;
          setValve(VALVE_MASH_RET, VALVE_OPEN);
          if (valveFaultLatch) return;
          setValve(VALVE_BOIL_IN, VALVE_OPEN); 
          if (valveFaultLatch) return;
          mashPump->setPumpSpeed(spargePumpSpeed);
          spargeTime = millis();
          spargeStep++;
        } else {
          // Too much water error
          if (AddNotification("E012")) {
            Brewie_Pause();
          }
        }
        break;
      case 3:
        if (mashPump->pumpFlow() > mashSide) {
          spargeStep++;
          mashPump->setPumpSpeed(0);
          setValve(VALVE_MASH_RET, VALVE_CLOSE);
          if (valveFaultLatch) return;
          setValve(VALVE_BOIL_IN, VALVE_CLOSE);
          if (valveFaultLatch) return;
          spargeTime = millis();
        } else if (millis() - spargeTime > 60000) {
          mashPump->setPumpSpeed(0);
          boilPump->setPumpSpeed(0);
          spargeOverride = false;
          spargeStep = 0;
          spargeFlowFault = true;
          Brewie_Pause();
          Serial.println("!Sparge flow timeout");
          RBLog(RB_SPARGE_TIMEOUT, rbPreviousSparge, 1, spargeFlowFault);
        }
        break;
      case 4:
        // Run boil pump to mash side
        if (millis() - spargeTime > 4000) {
          boilHigh = massSensor;
          setValve(VALVE_BOIL_RET, VALVE_OPEN);
          if (valveFaultLatch) return;
          setValve(VALVE_MASH_IN, VALVE_OPEN);
          if (valveFaultLatch) return;
          boilPump->setPumpSpeed(spargePumpSpeed);
          spargeTime = millis();
          spargeStep++;
        }
        break;
      case 5:
        // Stop when pump ticks are equal
        if (boilPump->pumpFlow() > 2000) {
          spargeStep++;
        } else if (millis() - spargeTime > 60000) {
          mashPump->setPumpSpeed(0);
          boilPump->setPumpSpeed(0);
          spargeOverride = false;
          spargeStep = 0;
          spargeFlowFault = true;
          Brewie_Pause();
          Serial.println("!Sparge flow timeout");
          RBLog(RB_SPARGE_TIMEOUT, rbPreviousSparge, 1, spargeFlowFault);
        }
        break;
      case 6:
        // Stop
        boilPump->setPumpSpeed(0);
        setValve(VALVE_BOIL_RET, VALVE_CLOSE);
        if (valveFaultLatch) return;
        setValve(VALVE_MASH_RET, VALVE_OPEN);
        if (valveFaultLatch) return;
        setValve(VALVE_BOIL_IN, VALVE_CLOSE);
        if (valveFaultLatch) return;
        setValve(VALVE_MASH_IN, VALVE_OPEN);
        if (valveFaultLatch) return;
        mashFlowResult = mashPump->pumpFlow();
        mashTotalFlow = mashPump->flowTotal();
        mashPump->setPumpSpeed(spargePumpSpeed);
        spargeTime = millis();
        spargeStep++;
        break;
      case 7:
        // Wait for things to settle
        if (millis() - spargeTime > 4000) {
          boilLow = spargeNull;
          spargeStep++;
        }
        break;
      case 8:
        // Wait for things to settle
        if (millis() - spargeTime > 15000) {
          spargeStep++;
        }
        break;
      case 9:
      {
        // Adjust sparge routine to even out water level
        int16_t tachDiff = (int16_t)(boilPump->pumpFlow() - (mashSide - mashFlowResult));
        int16_t deltaBoil = boilHigh - boilLow;
        int16_t deltaMash = boilHigh - boilStart;
        boilStart = boilLow;
        mashSide = mashSide/2 + 1000 + (deltaMash - deltaBoil) + (int16_t)(spargeNull - massSensor)*2;
        if (mashSide < 800) {
          mashSide = 800;
        } else if (mashSide > 3200) {
          mashSide = 3200;
        }
        // Retain existing calibration when no valid positive flow sample exists.
        if (toLiter > 0 && boilPump->flowTotal() > 0 && deltaBoil > 0) {
          boilPump->setFlowScale(((float)deltaBoil/toLiter)/boilPump->flowTotal()*1000.0);
          RBLog(RB_CALIBRATION, 0, 1, deltaBoil);
        } else {
          RBLog(RB_CALIBRATION, 0, 0, deltaBoil);
        }
        if (toLiter > 0 && mashTotalFlow > 0 && deltaMash > 0) {
          mashPump->setFlowScale(((float)deltaMash/toLiter)/mashTotalFlow*1000.0);
          RBLog(RB_CALIBRATION, 1, 1, deltaMash);
        } else {
          RBLog(RB_CALIBRATION, 1, 0, deltaMash);
        }
        Serial.print("Sparge Null: ");
        Serial.print(spargeNull);
        Serial.print("Mash Adjustment: ");
        Serial.print(mashSide);
        Serial.print(" Mash Side: ");
        Serial.println(deltaMash);
        Serial.print(" Boil Side: ");
        Serial.println(deltaBoil);
        spargeStep = 2;
        mashPump->pumpFlowReset();
        boilPump->pumpFlowReset();
        break;
      }
      default:
        spargeStep = 0;
        break;
    } 
  } else {
    spargeStep = 0;
  }
  if (rbPreviousSparge != spargeStep) {
    RBLog(RB_SPARGE_STATE, rbPreviousSparge, spargeStep, massSensor, spargePumpSpeed);
  }
}

// Automatic water fill:
// TO-DO:
//  There should be clear filling goals, like 50% initially, and clear over and under bounds.
//  Converting units is a pain, and every cycle it should convert units to raw units to make things simpler.
//  Maybe like stock firmware, the pump should run to verify that it is empty. But, if we can get a baseline
//    calibration for temperature, we can know that ~1-2L is just a temperature artifact.
//  Pump running for 2 minutes to cool it down could probably be improved.
void Fill_Boil_Tank() {
  static uint8_t fillStep = 0;
  static uint8_t fillAttempts = 0;
  static float initialMass = 0;
  static float initialTemp = 0;
  static float fillTarget = 0;
  static uint32_t startTime = 0;
  static float massTempPrevious = 0;
  static uint32_t temperatureTime = 0;
  static uint32_t waterTimeout = 0;
  const uint8_t rbPreviousFill = fillStep;
  
  if (brewieWaterFill && !brewiePause) {
    //uint16_t fillTargetRaw = (fillTarget*toLiter)+toLiterNull;
    //int16_t offsetMass = massFast - (initialMass*toLiter + toLiterNull);
    switch (fillStep) {
      case 0:
        // Initialize variables
        fillAttempts = 0;
        initialMass = 0;
        initialTemp = 0;
        waterTime = millis();
        startTime = millis();
        waterTimeout = (uint32_t)brewieStep[STEP_WATER]*2000;
        fillStep++;
        break;
      case 1:
        // Wait to let water settle, just in case
        if (millis() - waterTime > 5000) {
          initialMass = (float)massSensor/toLiter;
          initialTemp = massTempInC;
          fillTarget = initialMass + 4.0;
          if (fillTarget >= ((float)brewieStep[STEP_WATER]/10.0)) {
            fillTarget = ((float)brewieStep[STEP_WATER]/10.0)-1.0;
            if (fillTarget < initialMass) {
              fillTarget = ((float)brewieStep[STEP_WATER]/10.0);
            }
          }
          Serial.print("Target Volume: ");
          Serial.println(fillTarget);
          fillStep++;
        }
        break;
      case 2:
        // Decide which path to follow based on initial conditions
        Serial.print("Initial Mass: ");
        Serial.println(initialMass);
        Serial.print("Initial Temp: ");
        Serial.println(initialTemp);
        // If the pressure sensor temperature is high, fill relative to the current volume
        if (initialTemp > 30.0) {
          waterTimeout = 15000;
          digitalWrite(INLET_1, HIGH);
          fillStep++;
          Serial.println("Temperature high, cooling down by circulating water");
        } else {
          if (initialMass < (fillTarget*0.96)) {
            digitalWrite(INLET_1, HIGH);
            fillStep++;
          } else if ((initialMass-0.5) > ((float)brewieStep[STEP_WATER]/10.0)) {
            fillStep = 13;
          } else {
            fillStep = 6;
          }
        }
        waterTime = millis();
        break;
      // Fill to volume
      case 3:
        if (millis() - waterTime > 1000) {
          if ((float)(massSensor/toLiter) < fillTarget*0.95) {
            // Water level still low
          } else {
            // Water at level, shut down
            fillStep = 4;
          }
          if (millis() - waterTime > waterTimeout) {
            fillStep = 4;
          }
        }
        break;
      case 4:
        // Shut down
        digitalWrite(INLET_1, LOW);
        fillStep++;
        waterTime = millis();
        break;
      case 5:
        // Wait 5 seconds, check water level, and adjust as needed
        if (millis() - waterTime > 5000) {
          // Restart if water level is still very low
          if ((float)(massSensor/toLiter) < fillTarget*0.65) {
            fillAttempts++;
            fillStep = 2;
          } else {
            fillStep = 6;
          }
          if (fillAttempts > 3) {
            fillStep = 12;
          }
          float flowRate = ((float)(massSensor/toLiter) - initialMass)/((float)(millis() - startTime))*60000.0;
          Serial.print("Filled: ");
          Serial.println((float)(massSensor/toLiter) - initialMass);
          Serial.print("Fill Rate: ");
          Serial.print(flowRate);
          Serial.println("L/min");
        }
        break;
      case 6:
        setValve(VALVE_BOIL_RET, VALVE_OPEN);
        if (valveFaultLatch) return;
        setValve(VALVE_BOIL_IN, VALVE_OPEN);
        if (valveFaultLatch) return;
        boilPump->setPumpSpeed(255);
        waterTime = millis();
        temperatureTime = waterTime;
        massTempPrevious = massTempInC;
        fillStep++;
        break;
      case 7:
        // Heat affects the accuracy, so run pump to acclimate
        //if (((millis() - waterTime) > 45000) && (massTemp < (waterInletTemp + 30)) || (millis() - waterTime) > 180000) {
        if (((millis() - waterTime) > 45000) && (massTempInC < (waterInletTemp + 2.0)) || (millis() - waterTime) > 180000) {
          if(boilPump->pumpIsDry()) {
            fillStep = 14;
          } else {
            fillStep++;
          }
          boilPump->setPumpSpeed(0);
          setValve(VALVE_BOIL_RET, VALVE_CLOSE);
          if (valveFaultLatch) return;
          setValve(VALVE_BOIL_IN, VALVE_CLOSE);
          if (valveFaultLatch) return;
          waterTime = millis();
          fillTarget = ((float)brewieStep[STEP_WATER]/10.0);
        }
        if (millis() - temperatureTime > 20000) {
          temperatureTime = millis();
          if (massTempInC > (massTempPrevious - 0.25)) {
            // Reached steady state
            waterInletTemp = massTempInC;
          }
          massTempPrevious = massTempInC;
        }
        if(boilPump->pumpIsDry()) {
          fillStep = 2;
          boilPump->setPumpSpeed(0);
          setValve(VALVE_BOIL_RET, VALVE_CLOSE);
          if (valveFaultLatch) return;
          setValve(VALVE_BOIL_IN, VALVE_CLOSE);
          if (valveFaultLatch) return;
        }
        break;
      case 8:
        // Passed all steps so far...
        if (millis() - waterTime > 8000) {
          waterTimeout = (uint32_t)brewieStep[STEP_WATER]*2000;
          //initialMass = (float)massSensor/toLiter;
          if (((float)massSensor/toLiter) < (fillTarget - 0.1)) {
            digitalWrite(INLET_1, HIGH);
            delay(250);
            fillStep++;
          } else if (((float)massSensor/toLiter - 0.5) > fillTarget) {
            fillStep = 13;
          } else {
            fillStep = 11;
          }
          waterTime = millis();
        }
        break;
      case 9:
        if ((float)(massSensor/toLiter) < (fillTarget - 0.05)) {
          // Water level still low
        } else {
          // Water at level, shut down
          fillStep++;
        }
        if (millis() - waterTime > (waterTimeout/4)) {
          fillStep++;
        }
        break;
      case 10:  
        // Shut down
        digitalWrite(INLET_1, LOW);
        fillStep++;
        waterTime = millis();
        break;
      case 11:
        // Wait 5 seconds, check water level, and adjust as needed
        if (millis() - waterTime > 5000) {
          if (fillAttempts > 6) {
            fillStep = 12;
          } else if (((float)massSensor/toLiter) < (fillTarget - 0.1)) {
            fillStep = 8;
            fillAttempts++;
          } else {
            // Filled to volume
            fillStep = 0;
            if (massTempInC < (massTempPrevious - 0.25)) {
              Serial.println("Temperature still changing");
              fillStep = 6;
            } else {
              waterFilled = true;
              brewieWaterFill = false;
              waterInletTemp = massTempInC;
            }
          }
          waterTime = millis();
        }
        break;
      case 12:
        // No Inlet
        brewieWaterFill = false;
        if (AddNotification("E005")) {
          Brewie_Pause();
        }
        fillStep = 0;
        break;
      case 13: 
        // Too much water
        if (waterOverride) {
          waterFilled = true;
          brewieWaterFill = false;
          fillStep = 0;
        } else {
          safetyShutdown = true;
          brewieWaterFill = false;
          if (AddNotification("E012")) {
            Brewie_Pause();
          }
          fillStep = 0;
        }
        break;
      case 14:
        // No Water Detected
        brewieWaterFill = false;
        if (AddNotification("E011")) {
          Brewie_Pause();
        }
        fillStep = 0;
        break;
      default:
        fillStep = 0;
        break;
    }
  } else {
    fillStep = 0;
    //fastWaterReadings = false;
  }
  if (rbPreviousFill != fillStep) {
    RBLog(RB_FILL_STATE, rbPreviousFill, fillStep, massSensor, brewieWaterFill);
  }
}

void Safety_Check() {
  static uint8_t safetyCheckCount = 0;
  static uint8_t currentStep = -1;
  static uint8_t heaterCheck = 0;
  float currentLimit = 0.0;

  if (currentStep != brewieStep[0]) {
    currentStep = brewieStep[0];
    safetyCheckCount = 0;
  }
  if (stepActive == false) {
    safetyCheckCount = 0;
  }

  if (machineVoltage == 240) {
    currentLimit = 12.0;
  } else {
    currentLimit = 20.0;
  }
  
  // Overcurrent check
  if (acCurrent > currentLimit) {
    // Shut down heaters immediately
    if (AddNotification("E210")) {
      Brewie_Pause();
    }
  } else if (acCurrent < 2.0) {
    // Heater undercurrent check (should be ~10-12 for 120V, 7-10 for 240V)
    if (brewie->MashHeaterOn()) {
      Serial.println("Say what?");
      if (digitalRead(POWER_LIGHT) == LOW) {
        digitalWrite(POWER_LIGHT, HIGH);
      } else {
        digitalWrite(POWER_LIGHT, LOW);
      }
    } else if (brewie->BoilHeaterOn()) {
      if (digitalRead(DRAIN_LIGHT) == LOW) {
        digitalWrite(DRAIN_LIGHT, HIGH);
      } else {
        digitalWrite(DRAIN_LIGHT, LOW);
      }
    } else {
      digitalWrite(POWER_LIGHT, LOW);
      digitalWrite(DRAIN_LIGHT, LOW);
    }
  } else {
    if (brewie->MashHeaterOn()) {
      heaterCheck+=2;
      digitalWrite(POWER_LIGHT, HIGH);
      //Serial.println("Mash Heater Test");
      if (machineVoltage == 0 && heaterCheck > 2) {
        if (acCurrent > 10) {
          machineVoltage = 120;
        } else {
          machineVoltage = 240;
        }
      }
    } else {
      if (heaterCheck > 0) {
        heaterCheck--;
      }
      digitalWrite(POWER_LIGHT, LOW);
    }
    if (brewie->BoilHeaterOn()) {
      heaterCheck+=2;
      digitalWrite(DRAIN_LIGHT, HIGH);
      //Serial.println("Boil Heater Test");
      if (machineVoltage == 0 && heaterCheck > 2) {
        if (acCurrent > 10) {
          machineVoltage = 120;
        } else {
          machineVoltage = 240;
        }
      }
    } else {
      if (heaterCheck > 0) {
        heaterCheck--;
      }
      digitalWrite(DRAIN_LIGHT, LOW);
    }
  }
  
  // Turn off boil heater if no water detected
  // Empty tank safety
  if (brewie->BoilHeaterOn()) {
    // Pressure sensor is too unreliable when pump is running or right after it's turned off
    if (boilPump->pumpTach() == 0) {
      if ((float)((massSensor)/toLiter) < 2.0) {
        safetyCheckCount++;
      }
    } else if (boilPump->pumpIsDry()) {
      if (AddNotification("E221")) {
        Brewie_Pause();
      }
    }
  }
  if (brewie->MashHeaterOn()) {
    if (mashPump->pumpIsDry()) {
      if (AddNotification("E220")) {
        Brewie_Pause();
      }
    }
  }

  // Internal temperature safety
  if (boardTemp > 350) {
    digitalWrite(VENT_FAN, HIGH);
    digitalWrite(POWER_FAN, HIGH);
    if (boardTemp > 400) {
      //safetyCheckCount++;
    }
  } else if (!brewing && !fanOverride && boardTemp < 320) {
    digitalWrite(VENT_FAN, LOW);
    digitalWrite(POWER_FAN, LOW);
  }
  
  // If error message happens at same time as next step, no message will appear on GUI at all!
  if (!brewiePause) {
    if (mashPump->pumpIsClogged()) {
      if (AddNotification("E009")) {
        Brewie_Pause();
      }
    }
    if (boilPump->pumpIsClogged()) {
      if (AddNotification("E010")) {
        Brewie_Pause();
      }
    }
    if (massSensor == 65535) {
      if (AddNotification("E118")) {
        Brewie_Pause();
      }
    }
  
    // Safety control for extremely long times
    if (totalTime > 60000) {
      totalTime = 59999;
      if (AddNotification("E301")) {
        Brewie_Pause();
      }
    }
    if (stepTime > 7200 && brewieStep[STEP_PRIMARY] != 6) {
      if (AddNotification("E302")) {
        Brewie_Pause();
      }
    }

  }
}

// Called synchronously by the main-loop valve driver after it deasserts servo
// power. No recursive valve movement and no dependency on notification capacity.
void Valve_Fault_Trip(uint8_t valve, uint16_t current, uint8_t target) {
  mashPump->setPumpSpeed(0);
  boilPump->setPumpSpeed(0);
  brewie->StopOutputsForValveFault();
  digitalWrite(INLET_1, LOW);
  digitalWrite(INLET_2, LOW);
  safetyShutdown = true;
  errorNotification = true;
  if (valve < 10) pendingValveFaults |= (uint16_t)(1U << valve);
  RBLog(RB_VALVE_FAULT, valve, valve < 10 ? valveError[valve] : 0, current, target);
  brewiePause = true;
  brewing = false;
  stepActive = false;
  brewieWaterFill = false;
  spargeOverride = false;
  requestNextStep = false;
  brewieStepRequestFlag = false;
  stepChangeState = 0;
  RBLog(RB_VALVE_TRIP, valveFaultLatch, valve);
}

// Read already-qualified flags before any recipe commands can reset them.
// This does not change the driver-level fault qualification.
void Check_Qualified_Thermal_Faults() {
  // Include powered manual/developer operation; a recipe is not required.
  if (!powerOn || thermalFaultLatch) return;
  uint8_t faults = 0;
  if (brewie->ReadCoolingError()) faults |= 1;
  if (brewie->ReadMashError()) faults |= 2;
  if (brewie->ReadBoilError()) faults |= 4;
  if (!faults) return;

  thermalFaultLatch |= faults;
  pendingThermalFaults |= faults;
  safetyShutdown = true;
  errorNotification = true;
  RBLog(RB_THERMAL_FAULT, faults, requestNextStep, brewieStepRequestFlag, notificationCount);
  // Stop regardless of notification queue capacity or configuration.
  // The legacy pause routine closes outputs only with a nonnegative recipe step.
  if (currStep < 0) Close_All_Valves();
  Brewie_Pause();
  requestNextStep = false;
  brewieStepRequestFlag = false;
  stepChangeState = 0;
  stepActive = false;
  brewing = false;
  brewieWaterFill = false;
  spargeOverride = false;
}

void Brewie_Status() {
  // Print out status info every second
  uint32_t currTime = millis();
  uint32_t timeDiff = currTime - statusTime;
  if (timeDiff >= 1000) {
    statusTime = currTime;
    uint8_t extraTime = (timeDiff/1000);
    leftOverTime += timeDiff % 1000;
    if (leftOverTime >= 1000) {
      extraTime++;
      leftOverTime = leftOverTime % 1000;
    }

    // Increment/Decrement times
    if (currStep > -1) {
      if (!brewiePause) {
        totalTime += extraTime;
        stepTime += extraTime;
        if (leftTime >= extraTime) {
          leftTime -= extraTime;
        }
      } else if (!pendingThermalFaults && !pendingValveFaults) {
        currStep = -2;
      }
    }
    
    if (powerButton) {
      AddNotification("P999");
      //sprintf(brewieMessage[messageCount], "P999");
      //messageCount++;
      powerButton = false;
    }
    if (drainButton) {
      AddNotification("P998");
      //sprintf(brewieMessage[messageCount], "P998");
      //messageCount++;
      drainButton = false;
    }

    Process_Temperature();
    brewie->Temperature_Average();
    Check_Qualified_Thermal_Faults();
    
    const bool rbMashWasDry = mashPump->pumpIsDry();
    const bool rbBoilWasDry = boilPump->pumpIsDry();
    mashPump->Pump_Speed_Control(mashPumpA);
    boilPump->Pump_Speed_Control(boilPumpA);
    if (!rbMashWasDry && mashPump->pumpIsDry()) {
      RBLog(RB_PUMP_DRY, 1, mashPump->isRunning(), mashPump->pumpDiag());
    }
    if (!rbBoilWasDry && boilPump->pumpIsDry()) {
      RBLog(RB_PUMP_DRY, 2, boilPump->isRunning(), boilPump->pumpDiag());
    }

    // Water Inlet functionality - Prevent Overflows
    if (brewing && !valveFaultLatch) {
      if (brewieStep[STEP_SECONDARY] == 4) {
        if (massSensor/toLiter > 10.0) {
          digitalWrite(INLET_1, LOW);
        } else if (massSensor/toLiter < 5.0) {
          if (brewieStep[STEP_WATER_INLET] == 1) {
            digitalWrite(INLET_1, HIGH);
          }
        }
      }
    }

    // Step Change State Machine
    // Brewie seems to like a delay between messaging and reporting, so requesting a new
    //  step should happen before incrementing steps, and pauses and errors/warnings 
    //  should also happen in the current step, before reporting a pause or reset condition.
    //  The current step variable gets updated in the step change functions, but the pause
    //  condition needs to get handled here.
    //
    //  This state machine essentially prevents new steps from being requested until the first
    //  request is either successful, or times out. This makes it so that when steps are finished
    //  immediately (like when the temperature is already above the set point) we don't get into a
    //  condition where a single request was sent when two steps were completed.
    switch(stepChangeState) {
      case 0:
        if (requestNextStep) {
          if (lastStep) {
            currStep = -1;
            lastStep = false;
          } else {
            brewieStepRequestFlag = true;
            // Add remaining time to keep total time "accurate"
            totalTime += leftTime;
            stepTime = 0;
            leftTime = 0;

            stepChangeState++;
            stepChangeTime = millis();
          }
        } else if (brewiePause && currStep > -1 && !pendingThermalFaults && !pendingValveFaults) {
          currStep = -2;
        } else {
          // If we are way into a step without a new one in the buffer, try getting the step again
          // (kind of a catch all, hopefully)
          if (!lastStep && brewieStepBuffer[0] == -1 && stepActive && stepTime > 10 && currStep > 0) {
            Serial.println("Missing next step, trying again...");
            requestNextStep = true;
          }
        }
        if (brewieStepRequestFlag == false) {
          // A new step was sent, out of turn?
          if (lastStep == true) {
            lastStep = false;
          }
        }
        break;
      // Request Step Change
      case 1:
        if (brewieStepRequestFlag == false) {
          // Successfully got next step
          stepChangeState = 0;
        } else if (millis() - stepChangeTime > 2000) {
          // 2 second timeout. Maybe out of steps
          stepChangeState = 0;
          lastStep = true;
        } else if (brewieStep[STEP_PRIMARY] == 8 && brewieStep[STEP_TIME] == 0) {
          currStep = -1;
          stepChangeState = 0;
          lastStep = true;
        }
        break;
    }

    if (!brewieStepRequestFlag) {
      Safety_Check();
    }
    // Safety Check turns off lights in favor or heater indication, so fake it out by turning them on again until machine has booted
    if (powerOn) {
      if (!calibrationSent) {
        digitalWrite(POWER_LIGHT, HIGH);
      }
    }
    Step_Change();
    
    Brewie_Status_Write();
   
    // Reset status strings and counts
    ClearNotifications();
    echoCount = 0;
    newCommand = false;
  }
}

void Initialize_2560() {
  PRR1 = (1<<PRUSART1) | (1<<PRUSART2) | (1<<PRUSART3);
  DIDR2 = 0x7F; // ADC8-14 are analog ins
  PORTK |= 0x80;  // ADC15 input high

  // Set unused pins to input high
  DDRA |= 0xFF;
  DDRE &= ~0xC8;
  PORTE |= 0xC8;
  DDRH &= ~0x3F;
  PORTH |= 0x3F;
  DDRB |= 0xF7;
  PORTB = 0x08;
  DDRG &= ~0x1C;
  PORTG |= 0x1C;
  DDRL &= ~0xDF;
  PORTL |= 0xDF;
  DDRD &= 0x03;
  PORTD |= 0x48;//0x20 and 0x10 causing a bleed?
  DDRC &= ~0x55;
  PORTC |= 0x55;
  DDRJ &= ~0x83;
  PORTJ |= 0x83;
  DDRF &= ~0xF8;
  PORTF |= 0xF8;

  // Set up Timer 3 for AC Line tracking
  TCCR3A = 0;
  TCCR3B = _BV(CS32) + _BV(CS30);
  //OCR3A = 65535;
  //OCR3B = 65535;
  TIMSK3 |= _BV(TOIE3);

  // Set up Timer 4 for Servos
  TCCR4A = _BV(WGM41);
  TCCR4B = _BV(WGM43) | _BV(WGM42) | _BV(CS41); 
  ICR4 = 40000;
  OCR4A = 2000;
  //TIMSK4 |= _BV(TOIE4) + _BV(OCIE4A);
  // Set up Valve pins + Inlets
  //DDRJ |= 0x7C;
  //DDRA |= 0xFF;
  //DDRC |= 0x02;

  // Set up Timer 5 for lights
  //TCCR5A = _BV(COM5C0);
  TCCR5B = _BV(WGM51) | _BV(CS50);
  ICR5 = 250;
  OCR5C = 1;
  TIMSK5 &= ~(_BV(TOIE5) + _BV(OCIE5C));

  pinMode(VENT_FAN, OUTPUT);
  pinMode(POWER_FAN, OUTPUT);
  pinMode(LED2, OUTPUT);
  pinMode(LED1, OUTPUT);
  pinMode(INLET_1, OUTPUT);
  pinMode(INLET_2, OUTPUT);

  // SPI for DAC
  pinMode(SPEED_CTRL_SCLK, OUTPUT);
  pinMode(SPEED_CTRL_MOSI, OUTPUT);
  pinMode(SPEED_CTRL_LDAC, OUTPUT);
  pinMode(SPEED_CTRL_CS, OUTPUT);
  digitalWrite(SPEED_CTRL_LDAC, LOW);  // ~LDAC (Leave low to have output latch at end of SPI transfer)
  digitalWrite(SPEED_CTRL_CS, HIGH); // DAC ~CS
  pinMode(50, INPUT);   //MISO, DAC doesn't send any data though
  pinMode(53, OUTPUT);  //Main ~CS, needs to be output for SPI to work

  pinMode(PWR_EN_SERVO, OUTPUT);
  digitalWrite(PWR_EN_SERVO, LOW);
  
  // Power Enable 12V
  //DDRH |= 0x80;
  pinMode(PWR_EN_5V, OUTPUT);
  pinMode(PWR_EN_ARM, OUTPUT);
  //pinMode(PWR_12V_SENSE, INPUT);
  digitalWrite(PWR_EN_5V, LOW);
  
  pinMode(MASH_PUMP_TACH, INPUT_PULLUP);
  pinMode(BOIL_PUMP_TACH, INPUT_PULLUP);
  SPI.beginTransaction(SPISettings(250000, MSBFIRST, SPI_MODE0));
  SPI.endTransaction();
  
  pinMode(POWER_BUTTON, INPUT);
  pinMode(DRAIN_BUTTON, INPUT);
  pinMode(POWER_LIGHT, OUTPUT);
  pinMode(DRAIN_LIGHT, OUTPUT);
  digitalWrite(POWER_LIGHT, LOW);
  digitalWrite(DRAIN_LIGHT, LOW);
  
  Serial.begin(115200);
  RBLog(RB_IDENTITY, 15, mcuVersion, (RB_BUILD_ID >> 16), RB_BUILD_ID & 0xFFFF);
  DDRE |= 0x02;
  PORTE &= ~0x02;

  TWIInit();

  attachInterrupt(digitalPinToInterrupt(BOIL_PUMP_TACH), boilTachISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(MASH_PUMP_TACH), mashTachISR, FALLING);

  MashTempPin = new OneWire(MASH_TEMP);
  BoilTempPin = new OneWire(BOIL_TEMP);

  statusTime = millis();

  mashPump = new Pump(MASH_PUMP, 1);
  boilPump = new Pump(BOIL_PUMP, 0);
  brewie = new Brewie;
  
  brewie->setTemperatureSensors(&mashTemp, &boilTemp);
  brewie->setPowerSensor(&acMeasure);

  mashPump->pumpTicks = &mashTicks;
  boilPump->pumpTicks = &boilTicks;

  ADCSRA = 0x86;

  Brewie_Reset();
  //PORTB = 0;
  //PORTJ = 0;
  DDRE |= 0x02;
  PORTE &= ~0x02;
}

void Close_All_Valves() {
  brewie->setTemperatures(0,0);
  digitalWrite(INLET_1, LOW);
  digitalWrite(INLET_2, LOW);
  mashPump->setPumpSpeed(0);
  boilPump->setPumpSpeed(0);
  setValve(VALVE_OUTLET, VALVE_CLOSE);
  setValve(VALVE_MASH_RET, VALVE_CLOSE);
  setValve(VALVE_BOIL_RET, VALVE_CLOSE);
  setValve(VALVE_BOIL_IN, VALVE_CLOSE);
  setValve(VALVE_MASH_IN, VALVE_CLOSE);
  setValve(VALVE_HOP_1, VALVE_CLOSE);
  setValve(VALVE_HOP_2, VALVE_CLOSE);
  setValve(VALVE_HOP_3, VALVE_CLOSE);
  setValve(VALVE_HOP_4, VALVE_CLOSE);
  setValve(VALVE_COOL, VALVE_CLOSE);
}

void Brewie_Reset() {
  const bool rbHadFault = spargeFlowFault;
  const uint8_t rbHadThermalFault = thermalFaultLatch;
  thermalFaultLatch = 0;
  pendingThermalFaults = 0;
  spargeFlowFault = false;
  currStep = -1;
  brewieStep[0] = -1;
  brewieStepBuffer[0] = -1;
  totalTime = 0;
  stepTime = 0;
  leftTime = 0;
  lastStep = false;
  brewing = false;
  brewieWaterFill = false;
  spargeOverride = false;
  safetyShutdown = false;
  stepActive = false;
  requestNextStep = false;
  brewieStepRequestFlag = false;
  stepChangeState = 0;
  brewie->Reset();
  mashPump->setPumpSpeed(0);
  boilPump->setPumpSpeed(0);
  digitalWrite(INLET_1, LOW);
  digitalWrite(INLET_2, LOW);
  if (valveFaultLatch) { brewiePause = true; safetyShutdown = true; }
  RBLog(RB_RESET, rbHadFault, rbHadThermalFault, valveFaultLatch);
}

void Power_On() {
  digitalWrite(POWER_LIGHT, HIGH);
  if (!powerOn) {
    PORTH |= 0x80;
    Brewie_Reset();
    delay(200);
    digitalWrite(PWR_EN_5V, HIGH);
    delay(200);
    digitalWrite(PWR_EN_5V, LOW);
    digitalWrite(PWR_EN_ARM, HIGH);
    delay(500);
    Close_All_Valves();
    powerOn = true;
    TIMSK5 |= _BV(TOIE5) + _BV(OCIE5C);
    DDRE &= ~0x02;

    Serial.print("!Scanning I2C...");
    uint8_t iAddress = ScanTWI();
    Serial.println("done");
    if (iAddress > 1 && iAddress < 128) {
      //massAddress = iAddress; 
      Serial.print("!Pressure sensor found at address: 0x");
      Serial.println(iAddress, HEX);
    } else {
      Serial.println("!Pressure sensor not found!");
    }
  }
}

void Power_Off() {
  Brewie_Reset();
  setValve(VALVE_OUTLET, VALVE_CLOSE);
  setValve(VALVE_MASH_IN, VALVE_OPEN);
  setValve(VALVE_BOIL_IN, VALVE_OPEN);
  setValve(VALVE_HOP_1, VALVE_OPEN);
  setValve(VALVE_HOP_2, VALVE_OPEN);
  setValve(VALVE_HOP_3, VALVE_OPEN);
  setValve(VALVE_HOP_4, VALVE_OPEN);
  setValve(VALVE_COOL, VALVE_OPEN); 
  setValve(VALVE_MASH_RET, VALVE_OPEN);
  setValve(VALVE_BOIL_RET, VALVE_OPEN);
  digitalWrite(VENT_FAN, LOW);
  digitalWrite(POWER_FAN, LOW);
  digitalWrite(PWR_EN_SERVO, LOW);
  PORTH &= ~0x80;
  digitalWrite(PWR_EN_ARM, LOW);
  digitalWrite(PWR_EN_5V, LOW);
  digitalWrite(POWER_LIGHT, LOW);
  calibrationSent = false;
  powerOn = false;
  TIMSK5 &= ~(_BV(TOIE5) + _BV(OCIE5C));
  digitalWrite(LED1, LOW);
  digitalWrite(LED2, LOW);
  PORTB &= ~0x11;
  DDRE |= 0x02;
  PORTE &= ~0x02;
  EnableNotifications(false);
}

void Brewie_Pause() {
  const bool rbWasPaused = brewiePause;
  brewiePause = true;
  if (currStep >= 0) {
    //brewiePause = true;
    brewieStep[STEP_TIME] = leftTime;
    //currStep = -2;
    Close_All_Valves();
    //brewieWaterFill = false;
    //spargeOverride = false;
    brewing = false;
  }
  if (!rbWasPaused) RBLog(RB_PAUSE, spargeFlowFault, safetyShutdown, brewing);
}

void Fast_Water_Readings() {
  if (fastWaterReadings && brewing) {
    if (validMass) {
      Serial.print("RL");
      Serial.println(massFast);
      validMass = false;
    }
  }
}

/*ISR(TIMER3_COMPA_vect){
  cli();
  PORTG |= 0x10;
  sei();
}

ISR(TIMER3_COMPB_vect){
  cli();
  PORTE |= 0x04;
  sei();
}*/

ISR(TIMER3_OVF_vect){
  cli();
  //boilTicks = 0;
  //mashTicks = 0;
  sei();
}

// Pulsing Interrupt
ISR(TIMER5_COMPC_vect){
  cli();
  //PORTL &= ~0x20;
  PORTF &= ~0x02;
  sei();
}

ISR(TIMER5_OVF_vect){
  cli();
  //PORTL |= 0x20;
  PORTF |= 0x02;
  if (OCR5A == 1) {
    OCR5C--;
    if (OCR5C == 10) {
      OCR5A = 0;
    }
  } else {
    OCR5C++;
    if (OCR5C == 250) {
      OCR5A = 1;
    }
  }
  sei();
}

// Tachometer Interrupts
void boilTachISR() {
  cli();
  boilTicks++;
  sei();
}

void mashTachISR() {
  cli();
  mashTicks++;
  sei();
}
) { receiving = true; count = 0; lastByte = millis(); }
      continue;
    }
    lastByte = millis();
    if (count >= sizeof(brewieData)) { receiving = false; continue; }
    brewieData[count++] = (char)b;
    if (count == 2 && b > sizeof(brewieData)-4) {
      receiving = false;
      continue;
    }
    if (count < 2) continue;
    const uint8_t length = (uint8_t)brewieData[1];
    if (count != (uint16_t)length + 4) continue;
    receiving = false;
    if (b != '*') continue;
    // Preserve the existing check-byte position and ACK wire format.
    // Check-byte algorithm is not yet qualified.
    brewieData[length+2] = 0;
    memset(brewieCommand, 0, sizeof(brewieCommand));
    uint8_t field = 0, start = 2;
    bool valid = length > 0;
    for (uint8_t i = 2; i < length+2; ++i) {
      const uint8_t c = (uint8_t)brewieData[i];
      if (c < 32 || c > 126) { valid = false; break; }
      if (c == ' ') {
        if (field+1 >= sizeof(brewieCommand)/sizeof(brewieCommand[0])) {
          valid = false; break;
        }
        brewieCommand[field][1] = i-start;
        ++field;
        start = i+1;
        brewieCommand[field][0] = start;
      }
    }
    if (!valid) continue;
    brewieCommand[0][0] = field;
    brewieCommand[field][1] = length+2-start;
    Brewie_ACK_Write();
    if (!Brewie_IsStepRetry(length+3)) {
      newCommand = true;
      Brewie_Command_Decode();
    }
    return false;
  }
  return receiving;
}

void Brewie_ACK_Write() {
  Serial.print("$");
  Serial.write(1);
  Serial.write(brewieData[0]);
  Serial.write(0x2A);
  Serial.write(0x0D);
  Serial.write(0x0A);
}

void Brewie_Status_Write() {
  // Build up status string
  uint8_t brewieLength = 0;
  char statusMessage[255];
  
  if (currStep == -1) {
    brewieLength  = sprintf(statusMessage, "%d\t%u\t\t\t", currStep, totalTime);
  } else {
    brewieLength  = sprintf(statusMessage, "%d\t%u\t%u\t%u\t", currStep, totalTime, stepTime, leftTime);
  }
  uint8_t reportedThermalFaults = 0;
  uint16_t reportedValveFaults = 0;
  if (requestNextStep && !thermalFaultLatch && !valveFaultLatch) {
    requestNextStep = false;
    brewieLength += sprintf(&statusMessage[brewieLength], "P103,");
  } else {
    uint8_t slots = notificationCount;
    for(uint8_t x = 0; x < notificationCount; x++) {
      brewieLength += sprintf(&statusMessage[brewieLength], "%s,", brewieMessage[x]);
    }
    // Preserve the existing four-code limit. A full normal queue defers,
    // rather than discards, latched fault reporting.
    for (uint8_t i = 0; i < 3 && slots < 4; ++i) {
      const uint8_t bit = 1 << i;
      if (pendingThermalFaults & bit) {
        brewieLength += sprintf(&statusMessage[brewieLength], "E00%d,", 6 + i);
        reportedThermalFaults |= bit;
        ++slots;
      }
    }
    for (uint8_t i = 0; i < 10 && slots < 4; ++i) {
      const uint16_t bit = 1U << i;
      if (pendingValveFaults & bit) {
        brewieLength += sprintf(&statusMessage[brewieLength], "E20%d,", i);
        reportedValveFaults |= bit;
        ++slots;
      }
    }
  }
  brewieLength += sprintf(&statusMessage[brewieLength], "V%d\t", mcuVersion);
  brewieLength += sprintf(&statusMessage[brewieLength], "%u\t", (uint16_t)massSensor);
  brewieLength += floatToStringAppend(&waterVolume, &statusMessage[brewieLength]);
  float floatTemp = mashTemp - mashDelta;
  brewieLength += floatToStringAppend(&floatTemp, &statusMessage[brewieLength]);
  floatTemp = boilTemp - boilDelta;
  brewieLength += floatToStringAppend(&floatTemp, &statusMessage[brewieLength]);
  floatTemp = mashTemp*10.0;
  brewieLength += floatToStringAppend(&floatTemp, &statusMessage[brewieLength]);
  floatTemp = boilTemp*10.0;
  brewieLength += floatToStringAppend(&floatTemp, &statusMessage[brewieLength]);
  floatTemp = mashPump->pumpTach();
  brewieLength += floatToStringAppend(&floatTemp, &statusMessage[brewieLength]);
  floatTemp = boilPump->pumpTach();
  brewieLength += floatToStringAppend(&floatTemp, &statusMessage[brewieLength]);
  brewieLength += sprintf(&statusMessage[brewieLength], "%u\t", mashPump->pumpDiag());
  floatTemp = mashPumpA;
  brewieLength += floatToStringAppend(&floatTemp, &statusMessage[brewieLength]);
  brewieLength += sprintf(&statusMessage[brewieLength], "%u\t", boilPump->pumpDiag());
  floatTemp = boilPumpA;
  brewieLength += floatToStringAppend(&floatTemp, &statusMessage[brewieLength]);
  brewieLength += sprintf(&statusMessage[brewieLength], "%u\t\%u\t%u\t", (uint8_t)brewie->MashHeaterOn(), (uint8_t)brewie->BoilHeaterOn(), (uint16_t)boardTemp);
  if (newCommand) {
    brewieLength += sprintf(&statusMessage[brewieLength], echoMessage);
  }
  brewieLength += sprintf(&statusMessage[brewieLength], "\t");
  floatTemp = acMeasure;
  brewieLength += floatToStringAppend(&floatTemp, &statusMessage[brewieLength]);
  floatTemp = mashPump->flowTotal();
  brewieLength += floatToStringAppend(&floatTemp, &statusMessage[brewieLength]);
  floatTemp = brewie->GetBoilingPoint();
  brewieLength += floatToStringAppend(&floatTemp, &statusMessage[brewieLength]);
  floatTemp = massTempInC;
  brewieLength += floatToStringAppend(&floatTemp, &statusMessage[brewieLength]);
  floatTemp = boilPump->flowTotal();
  brewieLength += floatToStringAppend(&floatTemp, &statusMessage[brewieLength]);
  brewieLength += sprintf(&statusMessage[brewieLength], "%u", (uint16_t)(acCurrent*10.0));

  brewieLength += sprintf(&statusMessage[brewieLength], "\r\n");
  
  const size_t rbStatusWritten = Serial.print(statusMessage);
  if (rbStatusWritten == brewieLength) {
    pendingThermalFaults &= ~reportedThermalFaults;
    pendingValveFaults &= ~reportedValveFaults;
  }
#if RB_DIAGNOSTICS
  rbDiagnostics.noteStatus(statusMessage, brewieLength, rbStatusWritten, millis());
#endif
}

void Brewie_Command_Decode() {
  static uint8_t hopTanksOpen = 0;
  if (echoCount > 0) {
    echoCount += sprintf(&echoMessage[echoCount], ",");
  }
  echoCount += sprintf(&echoMessage[echoCount], &brewieData[2]);
  
  if (brewieData[2] == 'P') {
    // Last two digits of command 
    uint8_t commandNum = (brewieData[4]-0x30)*10+(brewieData[5]-0x30);
  
    if (brewieData[3] == '1') {
      // A latched thermal fault requires the existing reset path. Do not
      // let direct output commands or buffered recipes undo the shutdown.
      if (valveFaultLatch) {
        RBLog(RB_VALVE_BLOCK, valveFaultLatch, 100 + commandNum);
        return;
      }
      if (thermalFaultLatch) {
        RBLog(RB_THERMAL_BLOCK, thermalFaultLatch, 100 + commandNum);
        return;
      }
      if (commandNum == 3) {
        Brewie_Step();
      } else if (commandNum == 10) {
        digitalWrite(INLET_1, HIGH);
      } else if (commandNum == 11) {
        digitalWrite(INLET_1, LOW);
      } else if (commandNum == 24) {
        mashPump->setPumpSpeed(255);
      } else if (commandNum == 25) {
        mashPump->setPumpSpeed(0);
      } else if (commandNum == 26) {
        boilPump->setPumpSpeed(255);
      } else if (commandNum == 27) {
        boilPump->setPumpSpeed(0);
      } else if (commandNum == 28) {
        brewie->SetCooling();
        brewie->setTemperatures(-1.0, atof(&brewieData[brewieCommand[1][0]])/10.0);
      } else if (commandNum == 29) {
        brewie->setTemperatures(-1.0, 0);
        brewie->SetHeating();
      } else if (commandNum == 12) {
        setValve(VALVE_MASH_IN, VALVE_OPEN);
      } else if (commandNum == 13) {
        setValve(VALVE_MASH_IN, VALVE_CLOSE);
      } else if (commandNum == 14) {
        setValve(VALVE_BOIL_IN, VALVE_OPEN);
      } else if (commandNum == 15) {
        setValve(VALVE_BOIL_IN, VALVE_CLOSE);
      } else if (commandNum == 16) {
        setValve(VALVE_HOP_1, VALVE_OPEN);
        hopTanksOpen++;
      } else if (commandNum == 17) {
        setValve(VALVE_HOP_1, VALVE_CLOSE);
        hopTanksOpen--;
      } else if (commandNum == 18) {
        setValve(VALVE_HOP_2, VALVE_OPEN);
        hopTanksOpen++;
      } else if (commandNum == 19) {
        setValve(VALVE_HOP_2, VALVE_CLOSE);
        hopTanksOpen--;
      } else if (commandNum == 20) {
        setValve(VALVE_HOP_3, VALVE_OPEN);
        hopTanksOpen++;
      } else if (commandNum == 21) {
        setValve(VALVE_HOP_3, VALVE_CLOSE);
        hopTanksOpen--;
      } else if (commandNum == 22) {
        setValve(VALVE_HOP_4, VALVE_OPEN);
        hopTanksOpen++;
      } else if (commandNum == 23) {
        setValve(VALVE_HOP_4, VALVE_CLOSE);
        hopTanksOpen--;
      } else if (commandNum == 30) {
        setValve(VALVE_COOL, VALVE_OPEN);
      } else if (commandNum == 31) {
        setValve(VALVE_COOL, VALVE_CLOSE);
      } else if (commandNum == 32) {
        setValve(VALVE_OUTLET, VALVE_OPEN);
      } else if (commandNum == 33) {
        setValve(VALVE_OUTLET, VALVE_CLOSE);
      } else if (commandNum == 34) {
        setValve(VALVE_MASH_RET, VALVE_OPEN);
      } else if (commandNum == 35) {
        setValve(VALVE_MASH_RET, VALVE_CLOSE);
      } else if (commandNum == 36) {
        setValve(VALVE_BOIL_RET, VALVE_OPEN);
      } else if (commandNum == 37) {
        setValve(VALVE_BOIL_RET, VALVE_CLOSE);
      } else if (commandNum == 50) {
        brewie->setTemperatures(atof(&brewieData[brewieCommand[1][0]])/10.0, -1.0);
        safetyShutdown = false;
      } else if (commandNum == 51) {
        brewie->SetHeating();
        brewie->setTemperatures(-1.0, atof(&brewieData[brewieCommand[1][0]])/10.0);
        safetyShutdown = false;
      }
    } else if (brewieData[3] == '2') {
      if (commandNum == 0) {            // Start
        if (spargeFlowFault || thermalFaultLatch || valveFaultLatch) {
          if (valveFaultLatch) RBLog(RB_VALVE_BLOCK, valveFaultLatch, 200);
          if (thermalFaultLatch) RBLog(RB_THERMAL_BLOCK, thermalFaultLatch, 200);
          Serial.println("!Start blocked: unresolved fault");
          if (!valveFaultLatch) Brewie_Pause();
          RBLog(RB_START, 0, 1);
        } else {
        //statusTime = millis();
        totalTime = 0;
        brewing = true;
        acMeasure = 0;
        brewieStepRequestFlag = true;
        digitalWrite(VENT_FAN, HIGH);
        digitalWrite(POWER_FAN, HIGH);
        brewie->Start();
        EnableNotifications(true);
        RBLog(RB_IDENTITY, 15, mcuVersion, (RB_BUILD_ID >> 16), RB_BUILD_ID & 0xFFFF);
        RBLog(RB_START, 1, 0);
        }
      } else if (commandNum == 1) {     // Pause
        Brewie_Pause();
      } else if (commandNum == 2) {     // Continue
        if (spargeFlowFault || thermalFaultLatch || valveFaultLatch) {
          if (valveFaultLatch) RBLog(RB_VALVE_BLOCK, valveFaultLatch, 202);
          if (thermalFaultLatch) RBLog(RB_THERMAL_BLOCK, thermalFaultLatch, 202);
          Serial.println("!Resume blocked: unresolved fault");
          if (!valveFaultLatch) Brewie_Pause();
          RBLog(RB_RESUME, 0, 1);
        } else {
        brewing = true;
        brewiePause = false;
        if (safetyShutdown || errorNotification) {
          // Possible error has occured, let user bypass
          EnableNotifications(false);
          waterOverride = true;
        } else {
          EnableNotifications(true);
        }
        safetyShutdown = false;
        errorNotification = false;
        Process_Step();
        digitalWrite(VENT_FAN, HIGH);
        digitalWrite(POWER_FAN, HIGH);
        RBLog(RB_RESUME, 1, 0);
        }
      } else if (commandNum == 4) {     // Next step
        if (!thermalFaultLatch && !valveFaultLatch && (brewieStepRequestFlag == false || lastStep == true)) {
          // Stop autonomous transfer before releasing its ownership.
          if (spargeOverride || brewieWaterFill) {
            mashPump->setPumpSpeed(0);
            boilPump->setPumpSpeed(0);
            digitalWrite(INLET_1, LOW);
            digitalWrite(INLET_2, LOW);
            RBLog(RB_TRANSFER_STOP, 1, spargeOverride, brewieWaterFill);
          } else if (currStep >= 0 && (brewieStep[STEP_PRIMARY] == 4 || brewieStep[STEP_PRIMARY] == 5)) {
            // Manual departure from pump-out cancels both output commands
            // even if the successor recipe has not arrived yet.
            mashPump->setPumpSpeed(0);
            boilPump->setPumpSpeed(0);
            digitalWrite(INLET_1, LOW);
            digitalWrite(INLET_2, LOW);
            RBLog(RB_TRANSFER_STOP, 4);
          }
          requestNextStep = true;
          stepActive = false;
          brewieWaterFill = false;
          spargeOverride = false;
          RBLog(RB_NEXT, 1);
        } else {
          RBLog(RB_NEXT, 0);
        }
      } else if (commandNum == 5) {     // Developer Mode/Fast water readings
        if (brewieData[brewieCommand[1][0]] == '1') {
          //brewing = true;
          powerOn = true;
          fanOverride = true;
          fastWaterReadings = true;
          digitalWrite(VENT_FAN, HIGH);
          digitalWrite(POWER_FAN, HIGH);
          EnableNotifications(false);
        } else {
          fanOverride = false;
          brewing = false;
          fastWaterReadings = false;
        }
      }
    } else if (brewieData[3] == '8') {
      // Load calibration constants to MCU
      calibrationSent = true;
      digitalWrite(POWER_LIGHT, HIGH);
      toLiter = atof(&brewieData[brewieCommand[1][0]]);
      toLiterNull = atof(&brewieData[brewieCommand[2][0]]);
      mashDelta = atof(&brewieData[brewieCommand[3][0]]);
      boilDelta = atof(&brewieData[brewieCommand[4][0]]);
      float boilingPoint = atof(&brewieData[brewieCommand[5][0]]);
      if (boilingPoint < 86.0) {
        boilingPoint = 100.0;
      }
      brewie->SetBoilingPoint(boilingPoint);
      Power_On();
    } else if (brewieData[3] == '9') {
      if (commandNum == 98) {
        if (currStep != -1) {
          if (brewieCommand[0][0] == 0) {
            brewiePause = true; 
            Close_All_Valves();
            hopTanksOpen = 0;
          } 
        } 
        if (brewieData[brewieCommand[1][0]] == '1') {
          digitalWrite(DRAIN_LIGHT, HIGH);
        } else if (brewieData[brewieCommand[1][0]] == '0') {
          digitalWrite(DRAIN_LIGHT, LOW);
        }
      }
      if (commandNum == 99) {
        if (brewieCommand[0][0] == 1) {
          Power_Off();
        } else {
          Close_All_Valves();
          Brewie_Reset();
          EnableNotifications(false);
          hopTanksOpen = 0;
        }
      }
    }
  }

  if (boilPump->isRunning()) {
    if (hopTanksOpen > 0) {
      boilPump->setPumpSpeed(75+50*(hopTanksOpen-1));
    }
  }
}

uint8_t floatToStringAppend(float* data, char* str) {
  dtostrf(*data, 6, 6, str);
  char start = 6;
  start += sprintf(&str[start], "\t");
  return start;
}

void Brewie_Step() {
  if (brewieStepBuffer[0] == -1) {
    for (uint8_t go = 0; go < 22; go++) {
      brewieStepBuffer[go] = 0;
    }
    bool negativeField = false;
    for (uint8_t commands = 1; commands <= brewieCommand[0][0]; commands++) {
      for (uint8_t len = 0; len < brewieCommand[commands][1]; len++) {
        uint8_t b = brewieData[brewieCommand[commands][0]+len];
        // Numeric P103 fields should never carry '-'. If the host planner
        // emitted a negative (seen with unsorted hop schedules), skip the
        // sign byte so the magnitude parses correctly, and flag P303.
        if (b == '-') {
          negativeField = true;
          continue;
        }
        brewieStepBuffer[commands-1] += b - 0x30;
        if (brewieCommand[commands][1] - len > 1) {
          brewieStepBuffer[commands-1] *= 10;
        }
      }
    }
    newStep = true;
    // Signal that a new step was received from the previous step request
    brewieStepRequestFlag = false;
    if (negativeField) {
      AddNotification("P303");
    }
  } else {
    if (AddNotification("E300")) {
      Brewie_Pause();
    }
  }
}

void Step_Change() {
  if (brewing && !spargeFlowFault && !thermalFaultLatch && !valveFaultLatch) {
    if (!stepActive && newStep) {
      if (brewieStepBuffer[0] >= 0) {
        for (uint8_t go = 0; go < 22; go++) {
          brewieStep[go] = brewieStepBuffer[go];
          brewieStepBuffer[go] = 0;
        }
        brewieStepBuffer[0] = -1;
        // A newly accepted recipe step must not inherit autonomous routing.
        if (spargeOverride || brewieWaterFill) {
          mashPump->setPumpSpeed(0);
          boilPump->setPumpSpeed(0);
          digitalWrite(INLET_1, LOW);
          digitalWrite(INLET_2, LOW);
          RBLog(RB_TRANSFER_STOP, 2, spargeOverride, brewieWaterFill);
        }
        spargeOverride = false;
        brewieWaterFill = false;
        // Reset internal state while both autonomous modes are inactive.
        Run_Sparge();
        Fill_Boil_Tank();
        leftTime = brewieStep[STEP_TIME];
        stepTime = 0;
        brewiePause = false;
        newStep = false;
        RBLog(RB_STEP_ACCEPT, brewieStep[0]);
        Process_Step();
      }
      waterOverride = false;
    } /*else if (!newStep && !stepActive) {       // Might not be necessary now that I check for this in main loop
      if (brewieStepBuffer[0] == -1) {
        currStep = -1;
      }
    }*/
  }
}

void Process_Step() {
  if (valveFaultLatch) return;
  // Skip steps if they seem to be of no practical use
  bool zeroTimeStep = false;
  // Autonomous routing modifies local actuator requests, not recipe data.
  int16_t effective_STEP_MASH_PUMP = brewieStep[STEP_MASH_PUMP];
  int16_t effective_STEP_BOIL_PUMP = brewieStep[STEP_BOIL_PUMP];
  int16_t effective_STEP_MASH_INLET = brewieStep[STEP_MASH_INLET];
  int16_t effective_STEP_BOIL_RETURN = brewieStep[STEP_BOIL_RETURN];
  int16_t effective_STEP_MASH_RETURN = brewieStep[STEP_MASH_RETURN];
  int16_t effective_STEP_BOIL_INLET = brewieStep[STEP_BOIL_INLET];
  currStep = brewieStep[0];
  RBLog(RB_RECIPE_PUMPS, effective_STEP_MASH_PUMP, effective_STEP_BOIL_PUMP,
        brewieStep[STEP_PRIMARY], brewieStep[STEP_SECONDARY]);
  RBLog(RB_RECIPE_VALVES, effective_STEP_MASH_INLET, effective_STEP_BOIL_RETURN,
        effective_STEP_MASH_RETURN, effective_STEP_BOIL_INLET);

  float mashSetTemp = (float)brewieStep[STEP_MASH_TEMP]/10.0;
  float boilSetTemp = (float)brewieStep[STEP_BOIL_TEMP]/10.0;
  
  brewie->SetHeating();

  digitalWrite(INLET_1, LOW);
  digitalWrite(INLET_2, LOW);
  //spargeOverride = false;
  //brewieWaterFill = false;

  // Decide what the step goal is
  switch(brewieStep[STEP_PRIMARY]) {
    case 0: // No known step
      break;
    case 1: // Water inlet
      // Run water fill routine
      brewieWaterFill = true;
      break;
    case 2: // Mash Temp
      break;
    case 3: // Boil Temp
      break;
    case 4: // Mash Pump Empty (armed after final speed assignment)
      break;
    case 5: // Boil Pump Empty (armed after final speed assignment)
      break;
    case 6: // Run for time
      // If boil step, circulate to prevent scorching
      if (brewieStep[STEP_TIME] == 0) {
        zeroTimeStep = true;
      }
      break;
    case 7: // Hard Boil
      // Circulate to prevent scorching
      brewieStep[STEP_BOIL_TEMP] = 1000;
      boilSetTemp = ((float)brewieStep[STEP_BOIL_TEMP])/10.0;
      break;
    case 8: // Last Step? Prompt? Pause?
      /*if (brewieStep[STEP_TIME] == 0) {
        lastStep = true;
        requestNextStep = true;
      }*/
      break;
    case 9: // Might not exist
      break;
    case 10: // Cool Step/Unclogging step
      brewie->SetCooling();
      break;
    default: 
      break;
  }
  switch(brewieStep[STEP_SECONDARY]) {
    case 0: // Anything to process?
      break;
    case 1: // Unknown!
      break;
    case 2: // Sparge and Water Calibration (Same as P205?)
      if (effective_STEP_MASH_PUMP > 0) {
        spargeOverride = true;
        spargePumpSpeed = effective_STEP_MASH_PUMP;
        // Override sparge valve and pump settings since they change on their own
        effective_STEP_MASH_PUMP = 0;
        effective_STEP_BOIL_PUMP = 0;
        effective_STEP_MASH_INLET = 0;
        effective_STEP_BOIL_RETURN = 0;
        effective_STEP_MASH_RETURN = 0;
        effective_STEP_BOIL_INLET = 0;
      }
      break;
    case 3: // Hop Additions (the valve dance?)
      brewieStep[STEP_BOIL_TEMP] = 1000;
      boilSetTemp = ((float)brewieStep[STEP_BOIL_TEMP])/10.0;
      break;
    case 4: //  Enable water inlet with no water quantity specified
      // Applied after valve commands complete successfully.
      break;
    case 5: // Boil initial fill? (Water for mash tank)
      //mashingWater = brewieStep[STEP_WATER]/10.0;
      break;
    case 6: // Boil sparge fill? (Water for boil tank) Run for time? (from unclogging program)
      //spargeWater = brewieStep[STEP_WATER]/10.0;
      break;
    case 8: // Unclogging last step?
      break;
    default: 
      break;
  }

  // Turn off pumps during valve setup
  if (effective_STEP_MASH_RETURN == 0) {
    mashPump->setPumpSpeed(0);
  }
  if (effective_STEP_BOIL_RETURN == 0) {
    boilPump->setPumpSpeed(0);
  }

  // Process valves, but no need to if the step is useless (mainly opening hop valves for no reason)
  if (zeroTimeStep == false) {
    // Valves
    setValve(VALVE_MASH_RET, effective_STEP_MASH_RETURN);
    if (valveFaultLatch) return;
    setValve(VALVE_BOIL_RET, effective_STEP_BOIL_RETURN);
    if (valveFaultLatch) return;
    setValve(VALVE_MASH_IN, effective_STEP_MASH_INLET);
    if (valveFaultLatch) return;
    setValve(VALVE_BOIL_IN, effective_STEP_BOIL_INLET);
    if (valveFaultLatch) return;
    setValve(VALVE_COOL, brewieStep[STEP_COOL_VALVE]);
    if (valveFaultLatch) return;
    setValve(VALVE_HOP_1, brewieStep[STEP_HOP_1]);
    if (valveFaultLatch) return;
    setValve(VALVE_HOP_2, brewieStep[STEP_HOP_2]);
    if (valveFaultLatch) return;
    setValve(VALVE_HOP_3, brewieStep[STEP_HOP_3]);
    if (valveFaultLatch) return;
    setValve(VALVE_HOP_4, brewieStep[STEP_HOP_4]);
    if (valveFaultLatch) return;
    setValve(VALVE_OUTLET, brewieStep[STEP_OUTLET]); 
    if (valveFaultLatch) return;
  }

  mashPump->setPumpSpeed(effective_STEP_MASH_PUMP);
  boilPump->setPumpSpeed(effective_STEP_BOIL_PUMP);
  uint8_t pumpOutMode = 0;
  if (brewieStep[STEP_PRIMARY] == 4 && effective_STEP_MASH_PUMP > 0) {
    mashPump->setPumpOut();
    pumpOutMode = 1;
  } else if (brewieStep[STEP_PRIMARY] == 5 && effective_STEP_BOIL_PUMP > 0) {
    boilPump->setPumpOut();
    pumpOutMode = 2;
  }
  RBLog(RB_PUMP_MODE, pumpOutMode, effective_STEP_MASH_PUMP, effective_STEP_BOIL_PUMP);
  RBLog(zeroTimeStep ? RB_VALVES_SKIPPED : RB_EFFECTIVE_VALVES,
        effective_STEP_MASH_INLET, effective_STEP_BOIL_RETURN,
        effective_STEP_MASH_RETURN, effective_STEP_BOIL_INLET);
  RBLog(RB_EFFECTIVE_PUMPS, effective_STEP_MASH_PUMP, effective_STEP_BOIL_PUMP,
        spargeOverride, brewieWaterFill);

  // Secondary 4 preserves its inlet request, but only after route setup.
  if (brewieStep[STEP_SECONDARY] == 4 && brewieStep[STEP_WATER_INLET] == 1) {
    digitalWrite(INLET_1, HIGH);
  }
  // Turn on water, for automatic cleaning
  if (brewieStep[STEP_WATER] == 0) {
    if (brewieStep[STEP_WATER_INLET] == 1) {
      digitalWrite(INLET_1, HIGH);
    }
  }
  brewie->setTemperatures(mashSetTemp, boilSetTemp);
  
  stepActive = true;
}

bool Step_Complete() {
  bool stepComplete = false;
  if (currStep >= 0) {
    if (stepActive) {
      switch(brewieStep[STEP_PRIMARY]) {
        case 1: // Water inlet, fill to volume, check for water
          if (waterFilled) {
            digitalWrite(INLET_1, LOW);
            stepActive = false;
            brewieWaterFill = false;
            waterFilled = false;
            boilTankVolume = (float)massSensor/toLiter;
          }
          break;
        case 2: // Run to Mash Temperature
          if (brewie->MashTempReached()) {
            stepActive = false;
          }
          break;
        case 3: // Run to Boil Temperature
          if (brewie->BoilTempReached()) {
            stepActive = false;
          }
          break;
        case 4: // Run until Mash Pump empty
          if (mashPump->pumpIsDry()) {
            stepActive = false;
            setValve(VALVE_MASH_RET, VALVE_CLOSE);
            if (valveFaultLatch) return false;
            boilTankVolume += mashTankVolume;
            mashTankVolume = 0.0;
          }
          break;
        case 5: // Run until Boil Pump empty
          if (boilPump->pumpIsDry()) {
            stepActive = false;
            setValve(VALVE_BOIL_RET, VALVE_CLOSE);
            if (valveFaultLatch) return false;
            mashTankVolume = boilTankVolume;
            boilTankVolume = 0.0;
          }
          break;
        case 6: // Run until time complete
          if (leftTime == 0) {
            if (spargeOverride) {
              mashPump->setPumpSpeed(0);
              boilPump->setPumpSpeed(0);
              digitalWrite(INLET_1, LOW);
              digitalWrite(INLET_2, LOW);
              RBLog(RB_TRANSFER_STOP, 3, spargeOverride, brewieWaterFill);
            }
            stepActive = false;
            spargeOverride = false;
          }
          break;
        case 7: // Something to do with total boil time? Force boil? No boil over?
          if (brewie->BoilTempReached()) {
            if (brewieStep[STEP_BOIL_TEMP] > 990) {
              stepActive = false;
            } else {
              brewieStep[STEP_BOIL_TEMP] = 990;
              brewie->setTemperatures(0, ((float)brewieStep[STEP_BOIL_TEMP])/10.0);
            }
          }
          break;
        case 8: // User Interaction
          // Requires user interaction (Never finishes, except calibration and unclogging)
          if (brewieStep[STEP_TIME] < 800) {
            if (leftTime == 0) {
              stepActive = false;
            }
          }
          break;
        case 9: // Water level outlet
          break;
        case 10: // Cooling
          if (brewie->BoilTempReached()) {
            stepActive = false;
          }
          break;
      }
      if (stepActive == false) {
        requestNextStep = true;
        stepComplete = true;
        RBLog(RB_STEP_COMPLETE, brewieStep[STEP_PRIMARY]);
      }
    }
  }
  return stepComplete;
}

void Process_Temperature() {
  //Process 1-Wire Temperatures
  if (powerOn) {
    mashTemp = MashTemp->getTempC(mashAddress);
    boilTemp = BoilTemp->getTempC(boilAddress);
    
    if (mashTemp > -127.0) {
      mashTemp += mashDelta;
    } else {
      if (AddNotification("E115")) {
        Brewie_Pause();
      }
      delete MashTemp;
      MashTempPin->reset();
      MashTemp = new DallasTemperature(MashTempPin);
      MashTemp->begin();
      MashTemp->getAddress(mashAddress, 0);
      MashTemp->setCheckForConversion(true);
      MashTemp->setWaitForConversion(false);
    }
    MashTemp->requestTemperaturesByAddress(mashAddress);

    if (boilTemp > -127.0) {
      boilTemp += boilDelta;
    } else {
      if (AddNotification("E116")) {
        Brewie_Pause();
      }
      delete BoilTemp;
      BoilTempPin->reset();
      BoilTemp = new DallasTemperature(BoilTempPin);
      BoilTemp->begin();
      BoilTemp->getAddress(boilAddress, 0);
      BoilTemp->setCheckForConversion(true);
      BoilTemp->setWaitForConversion(false);
    }
    BoilTemp->requestTemperaturesByAddress(boilAddress);
  }
}

void Process_Sensors() {
  static uint32_t sensorTime = millis();
  static uint32_t sensorArray[5] = { 0, 0, 0, 0, 0 };
  static uint16_t samples = 0;
  static uint32_t massAve = 0;
  static uint8_t massSamp = 0;
  static uint32_t massTime = millis();
  static uint32_t peakTempLast = 0; 
  static uint32_t peakTime = 0;
  static uint32_t peakTime2 = 0;
  static uint8_t peakDetectState = 0;
  //static uint16_t peakSamples = 0;

  float timeDiff = millis() - sensorTime;
  if (timeDiff > 900) {
    sensorTime = millis();
    //Serial.println(samples);

    if (samples > 500) {
      float numSamps = (float)samples;
      acCurrent = ((float)(sensorArray[0]))/numSamps/12.0;
      acMeasure += acCurrent/3600.0*(float)machineVoltage*((float)timeDiff/1000.0);             // Convert back to per sample period basis
      boardTemp = (uint16_t)((((float)analogRead(BOARD_TEMP)*5.0/1023.0)/6.1-0.07)*1000.0);
      inlet1A   = ((float)sensorArray[1])/numSamps;
      inlet2A   = ((float)sensorArray[2])/numSamps;
      boilPumpA = ((float)sensorArray[3])/numSamps;
      mashPumpA = ((float)sensorArray[4])/numSamps;
  
      for (uint8_t clr = 0; clr < 5; clr++) {
        sensorArray[clr] = 0;
      }
      
      samples = 0;
    }
  }
  
  // Process Analog Inputs
  uint16_t acTemp = analogRead(AC_MEAS);
  if (acTemp > 7) {
    acTemp -= 8;
    float peakTemp = (float)acTemp/12.0;
    
    switch(peakDetectState) {
      case 0:
        if (acTemp > 50) {
          // Above noise floor
          //peakStartTime = micros;
          peakDetectState++;
          peakTime = TCNT3;//micros();
          //TCNT3 = 0;
        }
        break;
      case 1:
        if (acTemp > peakTempLast) {
          // Rising current
          peakTempLast = peakTemp;
        } else if (acTemp < (peakTempLast-40)) {
          // Falling current
          peakDetectState++;
        }
        break;
      case 2:
        if (acTemp < 5) {
          // Above noise floor
          //peakEndTime = micros;
          peakDetectState++;
          peakTempLast = 0;
        } 
        break;
      case 3:
        // Round 2
        if (acTemp > 50) {
          // Above noise floor
          //peakStartTime2 = micros;
          peakDetectState++;
          //peakTime2 = TCNT3;
          TCNT3 = 2100;
        }
        break;
      case 4:
        if (acTemp > peakTempLast) {
          // Rising current
          peakTempLast = acTemp;
        } else if (acTemp < (peakTempLast-40)) {
          // Falling current
          peakDetectState++;
          
        }
        break;
      case 5:
        if (acTemp < 5) {
          // Above noise floor
          //peakEndTime = micros;
          //peakDetectState = 0;
          peakTempLast = 0;
          lineFrequency = 250000.0/((float)(peakTime2-peakTime));
        } 
        break;
    }
    
  } else {
    acTemp = 0;
  }
  uint16_t cycleCurrent = 0;
  sensorArray[0] += acTemp;
  uint16_t tempCurrent = analogRead(I_INLET1);
  cycleCurrent += tempCurrent;
  sensorArray[1] += tempCurrent;
  tempCurrent = analogRead(I_INLET2);
  cycleCurrent += tempCurrent;
  sensorArray[2] += tempCurrent;
  tempCurrent = analogRead(I_BOIL_PUMP);
  cycleCurrent += tempCurrent;
  sensorArray[3] += tempCurrent;
  /*if (tempCurrent > 950) {
    Serial.println("!High Current on Boil Pump");
    boilPump->setPumpSpeed(0);
  }*/
  tempCurrent = analogRead(I_MASH_PUMP);
  /*if (tempCurrent > 950) {
    Serial.println("!High Current on Mash Pump");
    mashPump->setPumpSpeed(0);
  }*/
  cycleCurrent += tempCurrent;
  sensorArray[4] += tempCurrent;
  samples++;

  /*if (cycleCurrent > 1800) {
    Serial.println("!Power brownout imminent!");
  }*/

  // Pressure sensor seems to take > 100ms to take a reading
  // Process I2C Weight/Pressure Sensors
  if (millis() - massTime > 44) {
    massTime = millis();

    uint8_t errorCode = PressureReadAll(&massFast, &massTemp, massAddress);
    if (errorCode != 0) {
      massSensor = errorCode;
      TWIInit();
    }

    uint8_t massPlusStatus = (massFast >> 14);
    uint8_t massStatus = (massPlusStatus & 0x03);
    
    // Check status flags for new data or error
    if (massStatus == 0 && errorCode == 0) {
      validMass = true;
      massFast = massFast & 0x3FFF;
      massTempInC = ((float)massTemp/256.0 - 70.0);
      
      // Mass temp sensor is slow to react, but tank temperature is too fast. Split difference?
      float tempAdjust = boilTemp;//(massTempInC + boilTemp)/2.0;
      if (boilTemp > (massTempInC + 5.0)) {
        tempAdjust = massTempInC;
      }
      if (tempAdjust > 0.0) {
        massOffset = (int16_t)(((tempAdjust - pressureTempCal)*toLiter)*0.15);
      } else {
        massOffset = 0;
      }
      if (massFast > massOffset) {
        massFast -= massOffset;
      } else {
        massFast = 0;
      }
      // Don't add to main water level accumulator if reading isn't going to be accurate
      if (boilPump->pumpTach() < 5 && !boilPump->isRunning()) {
        massAve += massFast;
        massSamp++;
      }
    }

    if (massSamp > 7) {
      massSensor = (uint16_t)((float)massAve/(float)massSamp);
      if (fastWaterReadings) {
        int16_t adjMass = (int16_t)massSensor - (int16_t)toLiterNull;
        if (adjMass < 0) {
          adjMass = 0;
        }
        waterVolume = (float)adjMass/toLiter;
      } else {
        if (massSensor > ((uint16_t)toLiterNull)) {
          massSensor -= (uint16_t)toLiterNull;
        } else {
          massSensor = 0;
        }
        waterVolume = (float)massSensor/toLiter;
      }
      massAve = 0;
      massSamp = 0;
    }
  }
}

void Run_Sparge() {
  static uint16_t spargeNull = 0;
  static int16_t boilHigh  = 0;
  static int16_t boilLow = 0;
  static int16_t boilStart = 0;
  static uint16_t mashSide = 2000;
  static uint8_t spargeStep = 0;
  static uint32_t spargeTime = 0;
  static uint16_t flowResult = 0;
  static uint16_t mashFlowResult = 0;
  static float mashTotalFlow = 0.0;
  const uint8_t rbPreviousSparge = spargeStep;
  if (spargeOverride && !brewiePause) {
    switch (spargeStep) {
      case 0:
        mashSide = 2000;
        mashPump->pumpFlowReset();
        boilPump->pumpFlowReset();
        spargeTime = millis();
        spargeStep++;
        break;
      case 1:
        if (millis() - spargeTime > 4000) {
          spargeNull = massSensor;
          // Worth it???
          if (spargeNull < (uint16_t)(22*toLiter)) {
            spargeStep++;
          } else {
            // Too much water error
            if (AddNotification("E012")) {
              Brewie_Pause();
            }
          }
        }
        break;
      case 2:
        if (spargeNull < (uint16_t)(22*toLiter)) {
          // Run mash pump to boil side
          setValve(VALVE_BOIL_RET, VALVE_CLOSE);
          if (valveFaultLatch) return;
          setValve(VALVE_MASH_IN, VALVE_CLOSE);
          if (valveFaultLatch) return;
          setValve(VALVE_MASH_RET, VALVE_OPEN);
          if (valveFaultLatch) return;
          setValve(VALVE_BOIL_IN, VALVE_OPEN); 
          if (valveFaultLatch) return;
          mashPump->setPumpSpeed(spargePumpSpeed);
          spargeTime = millis();
          spargeStep++;
        } else {
          // Too much water error
          if (AddNotification("E012")) {
            Brewie_Pause();
          }
        }
        break;
      case 3:
        if (mashPump->pumpFlow() > mashSide) {
          spargeStep++;
          mashPump->setPumpSpeed(0);
          setValve(VALVE_MASH_RET, VALVE_CLOSE);
          if (valveFaultLatch) return;
          setValve(VALVE_BOIL_IN, VALVE_CLOSE);
          if (valveFaultLatch) return;
          spargeTime = millis();
        } else if (millis() - spargeTime > 60000) {
          mashPump->setPumpSpeed(0);
          boilPump->setPumpSpeed(0);
          spargeOverride = false;
          spargeStep = 0;
          spargeFlowFault = true;
          Brewie_Pause();
          Serial.println("!Sparge flow timeout");
          RBLog(RB_SPARGE_TIMEOUT, rbPreviousSparge, 1, spargeFlowFault);
        }
        break;
      case 4:
        // Run boil pump to mash side
        if (millis() - spargeTime > 4000) {
          boilHigh = massSensor;
          setValve(VALVE_BOIL_RET, VALVE_OPEN);
          if (valveFaultLatch) return;
          setValve(VALVE_MASH_IN, VALVE_OPEN);
          if (valveFaultLatch) return;
          boilPump->setPumpSpeed(spargePumpSpeed);
          spargeTime = millis();
          spargeStep++;
        }
        break;
      case 5:
        // Stop when pump ticks are equal
        if (boilPump->pumpFlow() > 2000) {
          spargeStep++;
        } else if (millis() - spargeTime > 60000) {
          mashPump->setPumpSpeed(0);
          boilPump->setPumpSpeed(0);
          spargeOverride = false;
          spargeStep = 0;
          spargeFlowFault = true;
          Brewie_Pause();
          Serial.println("!Sparge flow timeout");
          RBLog(RB_SPARGE_TIMEOUT, rbPreviousSparge, 1, spargeFlowFault);
        }
        break;
      case 6:
        // Stop
        boilPump->setPumpSpeed(0);
        setValve(VALVE_BOIL_RET, VALVE_CLOSE);
        if (valveFaultLatch) return;
        setValve(VALVE_MASH_RET, VALVE_OPEN);
        if (valveFaultLatch) return;
        setValve(VALVE_BOIL_IN, VALVE_CLOSE);
        if (valveFaultLatch) return;
        setValve(VALVE_MASH_IN, VALVE_OPEN);
        if (valveFaultLatch) return;
        mashFlowResult = mashPump->pumpFlow();
        mashTotalFlow = mashPump->flowTotal();
        mashPump->setPumpSpeed(spargePumpSpeed);
        spargeTime = millis();
        spargeStep++;
        break;
      case 7:
        // Wait for things to settle
        if (millis() - spargeTime > 4000) {
          boilLow = spargeNull;
          spargeStep++;
        }
        break;
      case 8:
        // Wait for things to settle
        if (millis() - spargeTime > 15000) {
          spargeStep++;
        }
        break;
      case 9:
      {
        // Adjust sparge routine to even out water level
        int16_t tachDiff = (int16_t)(boilPump->pumpFlow() - (mashSide - mashFlowResult));
        int16_t deltaBoil = boilHigh - boilLow;
        int16_t deltaMash = boilHigh - boilStart;
        boilStart = boilLow;
        mashSide = mashSide/2 + 1000 + (deltaMash - deltaBoil) + (int16_t)(spargeNull - massSensor)*2;
        if (mashSide < 800) {
          mashSide = 800;
        } else if (mashSide > 3200) {
          mashSide = 3200;
        }
        // Retain existing calibration when no valid positive flow sample exists.
        if (toLiter > 0 && boilPump->flowTotal() > 0 && deltaBoil > 0) {
          boilPump->setFlowScale(((float)deltaBoil/toLiter)/boilPump->flowTotal()*1000.0);
          RBLog(RB_CALIBRATION, 0, 1, deltaBoil);
        } else {
          RBLog(RB_CALIBRATION, 0, 0, deltaBoil);
        }
        if (toLiter > 0 && mashTotalFlow > 0 && deltaMash > 0) {
          mashPump->setFlowScale(((float)deltaMash/toLiter)/mashTotalFlow*1000.0);
          RBLog(RB_CALIBRATION, 1, 1, deltaMash);
        } else {
          RBLog(RB_CALIBRATION, 1, 0, deltaMash);
        }
        Serial.print("Sparge Null: ");
        Serial.print(spargeNull);
        Serial.print("Mash Adjustment: ");
        Serial.print(mashSide);
        Serial.print(" Mash Side: ");
        Serial.println(deltaMash);
        Serial.print(" Boil Side: ");
        Serial.println(deltaBoil);
        spargeStep = 2;
        mashPump->pumpFlowReset();
        boilPump->pumpFlowReset();
        break;
      }
      default:
        spargeStep = 0;
        break;
    } 
  } else {
    spargeStep = 0;
  }
  if (rbPreviousSparge != spargeStep) {
    RBLog(RB_SPARGE_STATE, rbPreviousSparge, spargeStep, massSensor, spargePumpSpeed);
  }
}

// Automatic water fill:
// TO-DO:
//  There should be clear filling goals, like 50% initially, and clear over and under bounds.
//  Converting units is a pain, and every cycle it should convert units to raw units to make things simpler.
//  Maybe like stock firmware, the pump should run to verify that it is empty. But, if we can get a baseline
//    calibration for temperature, we can know that ~1-2L is just a temperature artifact.
//  Pump running for 2 minutes to cool it down could probably be improved.
void Fill_Boil_Tank() {
  static uint8_t fillStep = 0;
  static uint8_t fillAttempts = 0;
  static float initialMass = 0;
  static float initialTemp = 0;
  static float fillTarget = 0;
  static uint32_t startTime = 0;
  static float massTempPrevious = 0;
  static uint32_t temperatureTime = 0;
  static uint32_t waterTimeout = 0;
  const uint8_t rbPreviousFill = fillStep;
  
  if (brewieWaterFill && !brewiePause) {
    //uint16_t fillTargetRaw = (fillTarget*toLiter)+toLiterNull;
    //int16_t offsetMass = massFast - (initialMass*toLiter + toLiterNull);
    switch (fillStep) {
      case 0:
        // Initialize variables
        fillAttempts = 0;
        initialMass = 0;
        initialTemp = 0;
        waterTime = millis();
        startTime = millis();
        waterTimeout = (uint32_t)brewieStep[STEP_WATER]*2000;
        fillStep++;
        break;
      case 1:
        // Wait to let water settle, just in case
        if (millis() - waterTime > 5000) {
          initialMass = (float)massSensor/toLiter;
          initialTemp = massTempInC;
          fillTarget = initialMass + 4.0;
          if (fillTarget >= ((float)brewieStep[STEP_WATER]/10.0)) {
            fillTarget = ((float)brewieStep[STEP_WATER]/10.0)-1.0;
            if (fillTarget < initialMass) {
              fillTarget = ((float)brewieStep[STEP_WATER]/10.0);
            }
          }
          Serial.print("Target Volume: ");
          Serial.println(fillTarget);
          fillStep++;
        }
        break;
      case 2:
        // Decide which path to follow based on initial conditions
        Serial.print("Initial Mass: ");
        Serial.println(initialMass);
        Serial.print("Initial Temp: ");
        Serial.println(initialTemp);
        // If the pressure sensor temperature is high, fill relative to the current volume
        if (initialTemp > 30.0) {
          waterTimeout = 15000;
          digitalWrite(INLET_1, HIGH);
          fillStep++;
          Serial.println("Temperature high, cooling down by circulating water");
        } else {
          if (initialMass < (fillTarget*0.96)) {
            digitalWrite(INLET_1, HIGH);
            fillStep++;
          } else if ((initialMass-0.5) > ((float)brewieStep[STEP_WATER]/10.0)) {
            fillStep = 13;
          } else {
            fillStep = 6;
          }
        }
        waterTime = millis();
        break;
      // Fill to volume
      case 3:
        if (millis() - waterTime > 1000) {
          if ((float)(massSensor/toLiter) < fillTarget*0.95) {
            // Water level still low
          } else {
            // Water at level, shut down
            fillStep = 4;
          }
          if (millis() - waterTime > waterTimeout) {
            fillStep = 4;
          }
        }
        break;
      case 4:
        // Shut down
        digitalWrite(INLET_1, LOW);
        fillStep++;
        waterTime = millis();
        break;
      case 5:
        // Wait 5 seconds, check water level, and adjust as needed
        if (millis() - waterTime > 5000) {
          // Restart if water level is still very low
          if ((float)(massSensor/toLiter) < fillTarget*0.65) {
            fillAttempts++;
            fillStep = 2;
          } else {
            fillStep = 6;
          }
          if (fillAttempts > 3) {
            fillStep = 12;
          }
          float flowRate = ((float)(massSensor/toLiter) - initialMass)/((float)(millis() - startTime))*60000.0;
          Serial.print("Filled: ");
          Serial.println((float)(massSensor/toLiter) - initialMass);
          Serial.print("Fill Rate: ");
          Serial.print(flowRate);
          Serial.println("L/min");
        }
        break;
      case 6:
        setValve(VALVE_BOIL_RET, VALVE_OPEN);
        if (valveFaultLatch) return;
        setValve(VALVE_BOIL_IN, VALVE_OPEN);
        if (valveFaultLatch) return;
        boilPump->setPumpSpeed(255);
        waterTime = millis();
        temperatureTime = waterTime;
        massTempPrevious = massTempInC;
        fillStep++;
        break;
      case 7:
        // Heat affects the accuracy, so run pump to acclimate
        //if (((millis() - waterTime) > 45000) && (massTemp < (waterInletTemp + 30)) || (millis() - waterTime) > 180000) {
        if (((millis() - waterTime) > 45000) && (massTempInC < (waterInletTemp + 2.0)) || (millis() - waterTime) > 180000) {
          if(boilPump->pumpIsDry()) {
            fillStep = 14;
          } else {
            fillStep++;
          }
          boilPump->setPumpSpeed(0);
          setValve(VALVE_BOIL_RET, VALVE_CLOSE);
          if (valveFaultLatch) return;
          setValve(VALVE_BOIL_IN, VALVE_CLOSE);
          if (valveFaultLatch) return;
          waterTime = millis();
          fillTarget = ((float)brewieStep[STEP_WATER]/10.0);
        }
        if (millis() - temperatureTime > 20000) {
          temperatureTime = millis();
          if (massTempInC > (massTempPrevious - 0.25)) {
            // Reached steady state
            waterInletTemp = massTempInC;
          }
          massTempPrevious = massTempInC;
        }
        if(boilPump->pumpIsDry()) {
          fillStep = 2;
          boilPump->setPumpSpeed(0);
          setValve(VALVE_BOIL_RET, VALVE_CLOSE);
          if (valveFaultLatch) return;
          setValve(VALVE_BOIL_IN, VALVE_CLOSE);
          if (valveFaultLatch) return;
        }
        break;
      case 8:
        // Passed all steps so far...
        if (millis() - waterTime > 8000) {
          waterTimeout = (uint32_t)brewieStep[STEP_WATER]*2000;
          //initialMass = (float)massSensor/toLiter;
          if (((float)massSensor/toLiter) < (fillTarget - 0.1)) {
            digitalWrite(INLET_1, HIGH);
            delay(250);
            fillStep++;
          } else if (((float)massSensor/toLiter - 0.5) > fillTarget) {
            fillStep = 13;
          } else {
            fillStep = 11;
          }
          waterTime = millis();
        }
        break;
      case 9:
        if ((float)(massSensor/toLiter) < (fillTarget - 0.05)) {
          // Water level still low
        } else {
          // Water at level, shut down
          fillStep++;
        }
        if (millis() - waterTime > (waterTimeout/4)) {
          fillStep++;
        }
        break;
      case 10:  
        // Shut down
        digitalWrite(INLET_1, LOW);
        fillStep++;
        waterTime = millis();
        break;
      case 11:
        // Wait 5 seconds, check water level, and adjust as needed
        if (millis() - waterTime > 5000) {
          if (fillAttempts > 6) {
            fillStep = 12;
          } else if (((float)massSensor/toLiter) < (fillTarget - 0.1)) {
            fillStep = 8;
            fillAttempts++;
          } else {
            // Filled to volume
            fillStep = 0;
            if (massTempInC < (massTempPrevious - 0.25)) {
              Serial.println("Temperature still changing");
              fillStep = 6;
            } else {
              waterFilled = true;
              brewieWaterFill = false;
              waterInletTemp = massTempInC;
            }
          }
          waterTime = millis();
        }
        break;
      case 12:
        // No Inlet
        brewieWaterFill = false;
        if (AddNotification("E005")) {
          Brewie_Pause();
        }
        fillStep = 0;
        break;
      case 13: 
        // Too much water
        if (waterOverride) {
          waterFilled = true;
          brewieWaterFill = false;
          fillStep = 0;
        } else {
          safetyShutdown = true;
          brewieWaterFill = false;
          if (AddNotification("E012")) {
            Brewie_Pause();
          }
          fillStep = 0;
        }
        break;
      case 14:
        // No Water Detected
        brewieWaterFill = false;
        if (AddNotification("E011")) {
          Brewie_Pause();
        }
        fillStep = 0;
        break;
      default:
        fillStep = 0;
        break;
    }
  } else {
    fillStep = 0;
    //fastWaterReadings = false;
  }
  if (rbPreviousFill != fillStep) {
    RBLog(RB_FILL_STATE, rbPreviousFill, fillStep, massSensor, brewieWaterFill);
  }
}

void Safety_Check() {
  static uint8_t safetyCheckCount = 0;
  static uint8_t currentStep = -1;
  static uint8_t heaterCheck = 0;
  float currentLimit = 0.0;

  if (currentStep != brewieStep[0]) {
    currentStep = brewieStep[0];
    safetyCheckCount = 0;
  }
  if (stepActive == false) {
    safetyCheckCount = 0;
  }

  if (machineVoltage == 240) {
    currentLimit = 12.0;
  } else {
    currentLimit = 20.0;
  }
  
  // Overcurrent check
  if (acCurrent > currentLimit) {
    // Shut down heaters immediately
    if (AddNotification("E210")) {
      Brewie_Pause();
    }
  } else if (acCurrent < 2.0) {
    // Heater undercurrent check (should be ~10-12 for 120V, 7-10 for 240V)
    if (brewie->MashHeaterOn()) {
      Serial.println("Say what?");
      if (digitalRead(POWER_LIGHT) == LOW) {
        digitalWrite(POWER_LIGHT, HIGH);
      } else {
        digitalWrite(POWER_LIGHT, LOW);
      }
    } else if (brewie->BoilHeaterOn()) {
      if (digitalRead(DRAIN_LIGHT) == LOW) {
        digitalWrite(DRAIN_LIGHT, HIGH);
      } else {
        digitalWrite(DRAIN_LIGHT, LOW);
      }
    } else {
      digitalWrite(POWER_LIGHT, LOW);
      digitalWrite(DRAIN_LIGHT, LOW);
    }
  } else {
    if (brewie->MashHeaterOn()) {
      heaterCheck+=2;
      digitalWrite(POWER_LIGHT, HIGH);
      //Serial.println("Mash Heater Test");
      if (machineVoltage == 0 && heaterCheck > 2) {
        if (acCurrent > 10) {
          machineVoltage = 120;
        } else {
          machineVoltage = 240;
        }
      }
    } else {
      if (heaterCheck > 0) {
        heaterCheck--;
      }
      digitalWrite(POWER_LIGHT, LOW);
    }
    if (brewie->BoilHeaterOn()) {
      heaterCheck+=2;
      digitalWrite(DRAIN_LIGHT, HIGH);
      //Serial.println("Boil Heater Test");
      if (machineVoltage == 0 && heaterCheck > 2) {
        if (acCurrent > 10) {
          machineVoltage = 120;
        } else {
          machineVoltage = 240;
        }
      }
    } else {
      if (heaterCheck > 0) {
        heaterCheck--;
      }
      digitalWrite(DRAIN_LIGHT, LOW);
    }
  }
  
  // Turn off boil heater if no water detected
  // Empty tank safety
  if (brewie->BoilHeaterOn()) {
    // Pressure sensor is too unreliable when pump is running or right after it's turned off
    if (boilPump->pumpTach() == 0) {
      if ((float)((massSensor)/toLiter) < 2.0) {
        safetyCheckCount++;
      }
    } else if (boilPump->pumpIsDry()) {
      if (AddNotification("E221")) {
        Brewie_Pause();
      }
    }
  }
  if (brewie->MashHeaterOn()) {
    if (mashPump->pumpIsDry()) {
      if (AddNotification("E220")) {
        Brewie_Pause();
      }
    }
  }

  // Internal temperature safety
  if (boardTemp > 350) {
    digitalWrite(VENT_FAN, HIGH);
    digitalWrite(POWER_FAN, HIGH);
    if (boardTemp > 400) {
      //safetyCheckCount++;
    }
  } else if (!brewing && !fanOverride && boardTemp < 320) {
    digitalWrite(VENT_FAN, LOW);
    digitalWrite(POWER_FAN, LOW);
  }
  
  // If error message happens at same time as next step, no message will appear on GUI at all!
  if (!brewiePause) {
    if (mashPump->pumpIsClogged()) {
      if (AddNotification("E009")) {
        Brewie_Pause();
      }
    }
    if (boilPump->pumpIsClogged()) {
      if (AddNotification("E010")) {
        Brewie_Pause();
      }
    }
    if (massSensor == 65535) {
      if (AddNotification("E118")) {
        Brewie_Pause();
      }
    }
  
    // Safety control for extremely long times
    if (totalTime > 60000) {
      totalTime = 59999;
      if (AddNotification("E301")) {
        Brewie_Pause();
      }
    }
    if (stepTime > 7200 && brewieStep[STEP_PRIMARY] != 6) {
      if (AddNotification("E302")) {
        Brewie_Pause();
      }
    }

  }
}

// Called synchronously by the main-loop valve driver after it deasserts servo
// power. No recursive valve movement and no dependency on notification capacity.
void Valve_Fault_Trip(uint8_t valve, uint16_t current, uint8_t target) {
  mashPump->setPumpSpeed(0);
  boilPump->setPumpSpeed(0);
  brewie->StopOutputsForValveFault();
  digitalWrite(INLET_1, LOW);
  digitalWrite(INLET_2, LOW);
  safetyShutdown = true;
  errorNotification = true;
  if (valve < 10) pendingValveFaults |= (uint16_t)(1U << valve);
  RBLog(RB_VALVE_FAULT, valve, valve < 10 ? valveError[valve] : 0, current, target);
  brewiePause = true;
  brewing = false;
  stepActive = false;
  brewieWaterFill = false;
  spargeOverride = false;
  requestNextStep = false;
  brewieStepRequestFlag = false;
  stepChangeState = 0;
  RBLog(RB_VALVE_TRIP, valveFaultLatch, valve);
}

// Read already-qualified flags before any recipe commands can reset them.
// This does not change the driver-level fault qualification.
void Check_Qualified_Thermal_Faults() {
  // Include powered manual/developer operation; a recipe is not required.
  if (!powerOn || thermalFaultLatch) return;
  uint8_t faults = 0;
  if (brewie->ReadCoolingError()) faults |= 1;
  if (brewie->ReadMashError()) faults |= 2;
  if (brewie->ReadBoilError()) faults |= 4;
  if (!faults) return;

  thermalFaultLatch |= faults;
  pendingThermalFaults |= faults;
  safetyShutdown = true;
  errorNotification = true;
  RBLog(RB_THERMAL_FAULT, faults, requestNextStep, brewieStepRequestFlag, notificationCount);
  // Stop regardless of notification queue capacity or configuration.
  // The legacy pause routine closes outputs only with a nonnegative recipe step.
  if (currStep < 0) Close_All_Valves();
  Brewie_Pause();
  requestNextStep = false;
  brewieStepRequestFlag = false;
  stepChangeState = 0;
  stepActive = false;
  brewing = false;
  brewieWaterFill = false;
  spargeOverride = false;
}

void Brewie_Status() {
  // Print out status info every second
  uint32_t currTime = millis();
  uint32_t timeDiff = currTime - statusTime;
  if (timeDiff >= 1000) {
    statusTime = currTime;
    uint8_t extraTime = (timeDiff/1000);
    leftOverTime += timeDiff % 1000;
    if (leftOverTime >= 1000) {
      extraTime++;
      leftOverTime = leftOverTime % 1000;
    }

    // Increment/Decrement times
    if (currStep > -1) {
      if (!brewiePause) {
        totalTime += extraTime;
        stepTime += extraTime;
        if (leftTime >= extraTime) {
          leftTime -= extraTime;
        }
      } else if (!pendingThermalFaults && !pendingValveFaults) {
        currStep = -2;
      }
    }
    
    if (powerButton) {
      AddNotification("P999");
      //sprintf(brewieMessage[messageCount], "P999");
      //messageCount++;
      powerButton = false;
    }
    if (drainButton) {
      AddNotification("P998");
      //sprintf(brewieMessage[messageCount], "P998");
      //messageCount++;
      drainButton = false;
    }

    Process_Temperature();
    brewie->Temperature_Average();
    Check_Qualified_Thermal_Faults();
    
    const bool rbMashWasDry = mashPump->pumpIsDry();
    const bool rbBoilWasDry = boilPump->pumpIsDry();
    mashPump->Pump_Speed_Control(mashPumpA);
    boilPump->Pump_Speed_Control(boilPumpA);
    if (!rbMashWasDry && mashPump->pumpIsDry()) {
      RBLog(RB_PUMP_DRY, 1, mashPump->isRunning(), mashPump->pumpDiag());
    }
    if (!rbBoilWasDry && boilPump->pumpIsDry()) {
      RBLog(RB_PUMP_DRY, 2, boilPump->isRunning(), boilPump->pumpDiag());
    }

    // Water Inlet functionality - Prevent Overflows
    if (brewing && !valveFaultLatch) {
      if (brewieStep[STEP_SECONDARY] == 4) {
        if (massSensor/toLiter > 10.0) {
          digitalWrite(INLET_1, LOW);
        } else if (massSensor/toLiter < 5.0) {
          if (brewieStep[STEP_WATER_INLET] == 1) {
            digitalWrite(INLET_1, HIGH);
          }
        }
      }
    }

    // Step Change State Machine
    // Brewie seems to like a delay between messaging and reporting, so requesting a new
    //  step should happen before incrementing steps, and pauses and errors/warnings 
    //  should also happen in the current step, before reporting a pause or reset condition.
    //  The current step variable gets updated in the step change functions, but the pause
    //  condition needs to get handled here.
    //
    //  This state machine essentially prevents new steps from being requested until the first
    //  request is either successful, or times out. This makes it so that when steps are finished
    //  immediately (like when the temperature is already above the set point) we don't get into a
    //  condition where a single request was sent when two steps were completed.
    switch(stepChangeState) {
      case 0:
        if (requestNextStep) {
          if (lastStep) {
            currStep = -1;
            lastStep = false;
          } else {
            brewieStepRequestFlag = true;
            // Add remaining time to keep total time "accurate"
            totalTime += leftTime;
            stepTime = 0;
            leftTime = 0;

            stepChangeState++;
            stepChangeTime = millis();
          }
        } else if (brewiePause && currStep > -1 && !pendingThermalFaults && !pendingValveFaults) {
          currStep = -2;
        } else {
          // If we are way into a step without a new one in the buffer, try getting the step again
          // (kind of a catch all, hopefully)
          if (!lastStep && brewieStepBuffer[0] == -1 && stepActive && stepTime > 10 && currStep > 0) {
            Serial.println("Missing next step, trying again...");
            requestNextStep = true;
          }
        }
        if (brewieStepRequestFlag == false) {
          // A new step was sent, out of turn?
          if (lastStep == true) {
            lastStep = false;
          }
        }
        break;
      // Request Step Change
      case 1:
        if (brewieStepRequestFlag == false) {
          // Successfully got next step
          stepChangeState = 0;
        } else if (millis() - stepChangeTime > 2000) {
          // 2 second timeout. Maybe out of steps
          stepChangeState = 0;
          lastStep = true;
        } else if (brewieStep[STEP_PRIMARY] == 8 && brewieStep[STEP_TIME] == 0) {
          currStep = -1;
          stepChangeState = 0;
          lastStep = true;
        }
        break;
    }

    if (!brewieStepRequestFlag) {
      Safety_Check();
    }
    // Safety Check turns off lights in favor or heater indication, so fake it out by turning them on again until machine has booted
    if (powerOn) {
      if (!calibrationSent) {
        digitalWrite(POWER_LIGHT, HIGH);
      }
    }
    Step_Change();
    
    Brewie_Status_Write();
   
    // Reset status strings and counts
    ClearNotifications();
    echoCount = 0;
    newCommand = false;
  }
}

void Initialize_2560() {
  PRR1 = (1<<PRUSART1) | (1<<PRUSART2) | (1<<PRUSART3);
  DIDR2 = 0x7F; // ADC8-14 are analog ins
  PORTK |= 0x80;  // ADC15 input high

  // Set unused pins to input high
  DDRA |= 0xFF;
  DDRE &= ~0xC8;
  PORTE |= 0xC8;
  DDRH &= ~0x3F;
  PORTH |= 0x3F;
  DDRB |= 0xF7;
  PORTB = 0x08;
  DDRG &= ~0x1C;
  PORTG |= 0x1C;
  DDRL &= ~0xDF;
  PORTL |= 0xDF;
  DDRD &= 0x03;
  PORTD |= 0x48;//0x20 and 0x10 causing a bleed?
  DDRC &= ~0x55;
  PORTC |= 0x55;
  DDRJ &= ~0x83;
  PORTJ |= 0x83;
  DDRF &= ~0xF8;
  PORTF |= 0xF8;

  // Set up Timer 3 for AC Line tracking
  TCCR3A = 0;
  TCCR3B = _BV(CS32) + _BV(CS30);
  //OCR3A = 65535;
  //OCR3B = 65535;
  TIMSK3 |= _BV(TOIE3);

  // Set up Timer 4 for Servos
  TCCR4A = _BV(WGM41);
  TCCR4B = _BV(WGM43) | _BV(WGM42) | _BV(CS41); 
  ICR4 = 40000;
  OCR4A = 2000;
  //TIMSK4 |= _BV(TOIE4) + _BV(OCIE4A);
  // Set up Valve pins + Inlets
  //DDRJ |= 0x7C;
  //DDRA |= 0xFF;
  //DDRC |= 0x02;

  // Set up Timer 5 for lights
  //TCCR5A = _BV(COM5C0);
  TCCR5B = _BV(WGM51) | _BV(CS50);
  ICR5 = 250;
  OCR5C = 1;
  TIMSK5 &= ~(_BV(TOIE5) + _BV(OCIE5C));

  pinMode(VENT_FAN, OUTPUT);
  pinMode(POWER_FAN, OUTPUT);
  pinMode(LED2, OUTPUT);
  pinMode(LED1, OUTPUT);
  pinMode(INLET_1, OUTPUT);
  pinMode(INLET_2, OUTPUT);

  // SPI for DAC
  pinMode(SPEED_CTRL_SCLK, OUTPUT);
  pinMode(SPEED_CTRL_MOSI, OUTPUT);
  pinMode(SPEED_CTRL_LDAC, OUTPUT);
  pinMode(SPEED_CTRL_CS, OUTPUT);
  digitalWrite(SPEED_CTRL_LDAC, LOW);  // ~LDAC (Leave low to have output latch at end of SPI transfer)
  digitalWrite(SPEED_CTRL_CS, HIGH); // DAC ~CS
  pinMode(50, INPUT);   //MISO, DAC doesn't send any data though
  pinMode(53, OUTPUT);  //Main ~CS, needs to be output for SPI to work

  pinMode(PWR_EN_SERVO, OUTPUT);
  digitalWrite(PWR_EN_SERVO, LOW);
  
  // Power Enable 12V
  //DDRH |= 0x80;
  pinMode(PWR_EN_5V, OUTPUT);
  pinMode(PWR_EN_ARM, OUTPUT);
  //pinMode(PWR_12V_SENSE, INPUT);
  digitalWrite(PWR_EN_5V, LOW);
  
  pinMode(MASH_PUMP_TACH, INPUT_PULLUP);
  pinMode(BOIL_PUMP_TACH, INPUT_PULLUP);
  SPI.beginTransaction(SPISettings(250000, MSBFIRST, SPI_MODE0));
  SPI.endTransaction();
  
  pinMode(POWER_BUTTON, INPUT);
  pinMode(DRAIN_BUTTON, INPUT);
  pinMode(POWER_LIGHT, OUTPUT);
  pinMode(DRAIN_LIGHT, OUTPUT);
  digitalWrite(POWER_LIGHT, LOW);
  digitalWrite(DRAIN_LIGHT, LOW);
  
  Serial.begin(115200);
  RBLog(RB_IDENTITY, 15, mcuVersion, (RB_BUILD_ID >> 16), RB_BUILD_ID & 0xFFFF);
  DDRE |= 0x02;
  PORTE &= ~0x02;

  TWIInit();

  attachInterrupt(digitalPinToInterrupt(BOIL_PUMP_TACH), boilTachISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(MASH_PUMP_TACH), mashTachISR, FALLING);

  MashTempPin = new OneWire(MASH_TEMP);
  BoilTempPin = new OneWire(BOIL_TEMP);

  statusTime = millis();

  mashPump = new Pump(MASH_PUMP, 1);
  boilPump = new Pump(BOIL_PUMP, 0);
  brewie = new Brewie;
  
  brewie->setTemperatureSensors(&mashTemp, &boilTemp);
  brewie->setPowerSensor(&acMeasure);

  mashPump->pumpTicks = &mashTicks;
  boilPump->pumpTicks = &boilTicks;

  ADCSRA = 0x86;

  Brewie_Reset();
  //PORTB = 0;
  //PORTJ = 0;
  DDRE |= 0x02;
  PORTE &= ~0x02;
}

void Close_All_Valves() {
  brewie->setTemperatures(0,0);
  digitalWrite(INLET_1, LOW);
  digitalWrite(INLET_2, LOW);
  mashPump->setPumpSpeed(0);
  boilPump->setPumpSpeed(0);
  setValve(VALVE_OUTLET, VALVE_CLOSE);
  setValve(VALVE_MASH_RET, VALVE_CLOSE);
  setValve(VALVE_BOIL_RET, VALVE_CLOSE);
  setValve(VALVE_BOIL_IN, VALVE_CLOSE);
  setValve(VALVE_MASH_IN, VALVE_CLOSE);
  setValve(VALVE_HOP_1, VALVE_CLOSE);
  setValve(VALVE_HOP_2, VALVE_CLOSE);
  setValve(VALVE_HOP_3, VALVE_CLOSE);
  setValve(VALVE_HOP_4, VALVE_CLOSE);
  setValve(VALVE_COOL, VALVE_CLOSE);
}

void Brewie_Reset() {
  const bool rbHadFault = spargeFlowFault;
  const uint8_t rbHadThermalFault = thermalFaultLatch;
  thermalFaultLatch = 0;
  pendingThermalFaults = 0;
  spargeFlowFault = false;
  currStep = -1;
  brewieStep[0] = -1;
  brewieStepBuffer[0] = -1;
  totalTime = 0;
  stepTime = 0;
  leftTime = 0;
  lastStep = false;
  brewing = false;
  brewieWaterFill = false;
  spargeOverride = false;
  safetyShutdown = false;
  stepActive = false;
  requestNextStep = false;
  brewieStepRequestFlag = false;
  stepChangeState = 0;
  brewie->Reset();
  mashPump->setPumpSpeed(0);
  boilPump->setPumpSpeed(0);
  digitalWrite(INLET_1, LOW);
  digitalWrite(INLET_2, LOW);
  if (valveFaultLatch) { brewiePause = true; safetyShutdown = true; }
  RBLog(RB_RESET, rbHadFault, rbHadThermalFault, valveFaultLatch);
}

void Power_On() {
  digitalWrite(POWER_LIGHT, HIGH);
  if (!powerOn) {
    PORTH |= 0x80;
    Brewie_Reset();
    delay(200);
    digitalWrite(PWR_EN_5V, HIGH);
    delay(200);
    digitalWrite(PWR_EN_5V, LOW);
    digitalWrite(PWR_EN_ARM, HIGH);
    delay(500);
    Close_All_Valves();
    powerOn = true;
    TIMSK5 |= _BV(TOIE5) + _BV(OCIE5C);
    DDRE &= ~0x02;

    Serial.print("!Scanning I2C...");
    uint8_t iAddress = ScanTWI();
    Serial.println("done");
    if (iAddress > 1 && iAddress < 128) {
      //massAddress = iAddress; 
      Serial.print("!Pressure sensor found at address: 0x");
      Serial.println(iAddress, HEX);
    } else {
      Serial.println("!Pressure sensor not found!");
    }
  }
}

void Power_Off() {
  Brewie_Reset();
  setValve(VALVE_OUTLET, VALVE_CLOSE);
  setValve(VALVE_MASH_IN, VALVE_OPEN);
  setValve(VALVE_BOIL_IN, VALVE_OPEN);
  setValve(VALVE_HOP_1, VALVE_OPEN);
  setValve(VALVE_HOP_2, VALVE_OPEN);
  setValve(VALVE_HOP_3, VALVE_OPEN);
  setValve(VALVE_HOP_4, VALVE_OPEN);
  setValve(VALVE_COOL, VALVE_OPEN); 
  setValve(VALVE_MASH_RET, VALVE_OPEN);
  setValve(VALVE_BOIL_RET, VALVE_OPEN);
  digitalWrite(VENT_FAN, LOW);
  digitalWrite(POWER_FAN, LOW);
  digitalWrite(PWR_EN_SERVO, LOW);
  PORTH &= ~0x80;
  digitalWrite(PWR_EN_ARM, LOW);
  digitalWrite(PWR_EN_5V, LOW);
  digitalWrite(POWER_LIGHT, LOW);
  calibrationSent = false;
  powerOn = false;
  TIMSK5 &= ~(_BV(TOIE5) + _BV(OCIE5C));
  digitalWrite(LED1, LOW);
  digitalWrite(LED2, LOW);
  PORTB &= ~0x11;
  DDRE |= 0x02;
  PORTE &= ~0x02;
  EnableNotifications(false);
}

void Brewie_Pause() {
  const bool rbWasPaused = brewiePause;
  brewiePause = true;
  if (currStep >= 0) {
    //brewiePause = true;
    brewieStep[STEP_TIME] = leftTime;
    //currStep = -2;
    Close_All_Valves();
    //brewieWaterFill = false;
    //spargeOverride = false;
    brewing = false;
  }
  if (!rbWasPaused) RBLog(RB_PAUSE, spargeFlowFault, safetyShutdown, brewing);
}

void Fast_Water_Readings() {
  if (fastWaterReadings && brewing) {
    if (validMass) {
      Serial.print("RL");
      Serial.println(massFast);
      validMass = false;
    }
  }
}

/*ISR(TIMER3_COMPA_vect){
  cli();
  PORTG |= 0x10;
  sei();
}

ISR(TIMER3_COMPB_vect){
  cli();
  PORTE |= 0x04;
  sei();
}*/

ISR(TIMER3_OVF_vect){
  cli();
  //boilTicks = 0;
  //mashTicks = 0;
  sei();
}

// Pulsing Interrupt
ISR(TIMER5_COMPC_vect){
  cli();
  //PORTL &= ~0x20;
  PORTF &= ~0x02;
  sei();
}

ISR(TIMER5_OVF_vect){
  cli();
  //PORTL |= 0x20;
  PORTF |= 0x02;
  if (OCR5A == 1) {
    OCR5C--;
    if (OCR5C == 10) {
      OCR5A = 0;
    }
  } else {
    OCR5C++;
    if (OCR5C == 250) {
      OCR5A = 1;
    }
  }
  sei();
}

// Tachometer Interrupts
void boilTachISR() {
  cli();
  boilTicks++;
  sei();
}

void mashTachISR() {
  cli();
  mashTicks++;
  sei();
}
