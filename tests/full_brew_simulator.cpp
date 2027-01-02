// Host-only harness. The firmware control functions are extracted verbatim by
// full_brew_simulation.py. No Arduino, hardware device, or network access.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <cassert>
#include <string>
#include <sstream>
#include <deque>
#include <vector>
#include <iostream>
#include <iomanip>
#include <algorithm>
#include <array>
#include <fstream>
#include "Arduino.h"
#include "B20Plus.h"
#include "Valves.h"
#include "RabalderDiagnostics.h"
#ifdef RB_REAL_PUMP
#include "Pump.h"
#endif

static uint32_t clockMs=0;
uint32_t millis(){return clockMs;}
static void advanceClock(uint32_t n);
void delay(uint32_t n){advanceClock(n);}
int gpio[128]={};
#ifndef RB_REAL_VALVE
uint8_t valveError[10]={};
uint8_t valveState[10]={};
uint16_t valveLastCurrent[10]={};
uint16_t valveFaultLatch=0;
#endif
void digitalWrite(int p,int v){assert(p>=0 && p<128);gpio[p]=v;}
int digitalRead(int p){assert(p>=0 && p<128);return gpio[p];}
#ifdef RB_REAL_PUMP
// Actual production channel assignment: mash=1, boil=0 (Initialize_2560).
static unsigned dacSpeed[2]={};
static unsigned nonzeroDacWrites=0;
uint8_t PORTH=0;
struct OutputRequest {uint32_t ms;uint8_t valve,value;unsigned mash,boil;};
static std::vector<OutputRequest> valveRequests;
static uint16_t spiWord; static unsigned spiBytes;
MockSPI SPI;
void pinMode(int,int){}
void MockSPI::beginTransaction(SPISettings){spiWord=0;spiBytes=0;}
uint8_t MockSPI::transfer(uint8_t n){assert(gpio[SPEED_CTRL_CS]==LOW);spiWord=(spiWord<<8)|n;spiBytes++;return 0;}
void MockSPI::endTransaction(){assert(spiBytes==2 && gpio[SPEED_CTRL_CS]==HIGH);const unsigned speed=(spiWord>>4)&255;
    assert(!valveFaultLatch || speed==0);
    if(speed)++nonzeroDacWrites;
    dacSpeed[(spiWord>>15)&1]=speed;}
#endif
#ifndef RB_REAL_VALVE
bool setValve(uint8_t p,uint8_t v){
    assert(p<10);
#ifdef RB_REAL_PUMP
    valveRequests.push_back({millis(),p,v,dacSpeed[1],dacSpeed[0]});
#endif
    valveState[p]=v;return true;
}
#endif
char* dtostrf(double v,signed char width,unsigned char prec,char* p){
    // Mock Arduino formatting; important control/state paths use the real code.
    std::snprintf(p,32,"%*.*f",int(width),int(prec),v);return p;
}

static std::vector<uint32_t> statusTimes;
#ifdef RB_REAL_VALVE
static std::string queuedDuringValve, awaitedAck;
static uint32_t queueAt=0, queuedAt=0, ackAt=0;
static unsigned queueCopies=1, copiesInjected=0;
#endif
struct SerialPort {
    std::deque<uint8_t> rx;
    std::string tx;
    size_t rxCapacity=size_t(-1), dropped=0, reads=0, writeLimit=size_t(-1);
    void inject(uint8_t b){if(rx.size()<rxCapacity)rx.push_back(b);else ++dropped;}
    int available(){return int(rx.size());}
    int read(){if(rx.empty())return -1; ++reads;auto b=rx.front();rx.pop_front();return b;}
    int peek(){return rx.empty()?-1:rx.front();}
    int availableForWrite(){return 63;}
    size_t write(uint8_t b){tx+=char(b);
#ifdef RB_REAL_VALVE
        if(queuedAt && !ackAt && !awaitedAck.empty() && tx.size()>=awaitedAck.size()
           && tx.compare(tx.size()-awaitedAck.size(),awaitedAck.size(),awaitedAck)==0)ackAt=millis();
#endif
        return 1;}
    size_t write(const uint8_t* b,size_t n){tx.append(reinterpret_cast<const char*>(b),n);return n;}
    size_t print(const char* s){
        if((*s=='-'||(*s>='0'&&*s<='9')) && std::strchr(s,'\t'))statusTimes.push_back(millis());
        const size_t n=std::min(std::strlen(s),writeLimit);tx.append(s,n);return n;
    }
    size_t print(char* s){return print(static_cast<const char*>(s));}
    template<class T> size_t print(T v){std::ostringstream s;s<<v;tx+=s.str();return s.str().size();}
    template<class T> void println(T v){print(v);tx+="\r\n";}
} Serial;

#ifdef RB_REAL_VALVE
// Compile the actual valve translation unit in this harness, renaming only
// the public entry so a passive wrapper can observe command and elapsed time.
volatile uint8_t PORTJ=0,PORTA=0,PORTC=0,TIMSK4=0;
volatile uint16_t TCNT4=0,ICR4=40000,OCR4A=0;
#ifdef RB019_PASSIVE
volatile uint8_t TIMSK5=0,PORTB=0,DDRE=0,PORTE=0;
#define TOIE5 0
#define OCIE5C 1
#define A1 55
#define A2 56
#endif
uint16_t analogRead(int pin);
static unsigned valveCurrent[10]={130,130,130,130,130,130,130,130,130,130};
static uint8_t syntheticAngle[10]={};
#include <utility>
#define _BV(n) (1u<<(n))
#define TOIE4 0
#define OCIE4A 1
#define ISR(n) void n()
#define cli() ((void)0)
#define sei() ((void)0)
#define setValve rbActualSetValve
#include "Valves.cpp"
#undef setValve
static unsigned moves=0;
static uint32_t movementMs=0;
static unsigned activeValveMoves=0;
static unsigned pumpOutPinchesWhileActive=0;
static uint32_t activeValveMs=0;
static uint32_t syntheticValveStart=0;
static uint8_t syntheticValveIndex=0;
static uint8_t syntheticValveTarget=0;
static bool syntheticValveRunning=false;
static bool valveHostAdvancing=false;
static void advance(uint32_t ms);
uint16_t analogRead(int pin){
    assert(pin==I_VALVES && valvePWM<10);
    if(!queuedDuringValve.empty() && !queueAt)queueAt=millis()+10;
    // Synthetic 1ms ADC sampling. Timer register / ISR mapping is exercised,
    // but no claim about physical PWM timing or servo dynamics is made.
    if(TIMSK4 && millis()%20==0){
        TIMER4_OVF_vect();assert((*Valve_Port[valvePWM]&Valve_Bitmask[valvePWM])!=0);
        TIMER4_COMPA_vect();assert((*Valve_Port[valvePWM]&Valve_Bitmask[valvePWM])==0);
    }
    advanceClock(1);
    if(syntheticValveRunning && millis()-syntheticValveStart>=800){
        if(valveCurrent[syntheticValveIndex]>=90)
            syntheticAngle[syntheticValveIndex]=syntheticValveTarget;
        moves++;movementMs+=800;
        if(dacSpeed[1]||dacSpeed[0]){activeValveMoves++;activeValveMs+=800;}
        syntheticValveRunning=false;
    }
    return valveCurrent[valvePWM];
}
bool setValve(uint8_t p,uint8_t v){
    assert(p<10);
    valveRequests.push_back({millis(),p,v,dacSpeed[1],dacSpeed[0]});
    const bool running=dacSpeed[1]||dacSpeed[0];
#ifdef RB019_PASSIVE
    return rbActualSetValve(p,v); // independent observer: never services driver on request
#endif
    const bool result=rbActualSetValve(p,v);
    if(Valve_Movement_Busy()){
        const uint32_t at=millis();
        Valve_Process();
        syntheticValveRunning=true;
        syntheticValveStart=at;
        syntheticValveIndex=p;
        syntheticValveTarget=(OCR4A-1200)/10;
        if(running&&v==VALVE_PINCH_ANGLE)pumpOutPinchesWhileActive++;
    }
    return result;
    return result;
}
#endif
static bool valveMatches(uint8_t p,uint8_t v){
#ifdef RB_REAL_VALVE
    uint8_t target=(v==0?VALVE_CLOSE_ANGLE:(v==1||v==255?VALVE_OPEN_ANGLE:v));
    return valveState[p]==target;
#else
    return valveState[p]==v;
#endif
}
#ifdef RB_REAL_PUMP
// All controller calls dispatch directly to real Pump.cpp through a Pump*.
// Only synthetic physical inputs and passive DAC inspection live in this fixture.
// Static storage deliberately initializes driver state; heap startup is separate.
struct PumpFixture : Pump {
    unsigned& speed;
    bool dry=false,flowEnabled=true,zeroTach=false;
    volatile uint16_t ticks=0;
    unsigned fractionalTicks=0, wraps=0;
    PumpFixture(uint8_t pin,bool channel):Pump(pin,channel),speed(dacSpeed[channel]){pumpTicks=&ticks;}
    void evolve(uint32_t ms){
        if(!speed || zeroTach)return;
        // Wet or dry, the impeller can rotate. Low-flow case supplies a small
        // tach count rather than zero; separate zero-tach case detects clog.
        fractionalTicks+=ms*(flowEnabled?125:1);
        unsigned n=fractionalTicks/1000;fractionalTicks%=1000;
#ifdef RB_REAL_VALVE
        wraps+=(unsigned(ticks)+n)/65536;
#else
        assert(unsigned(ticks)+n<=65535);
#endif
        ticks+=n;
    }
    float current() const {
        if(!speed || dry)return 0;
        // Synthetic wet current above the driver's expected-current curve.
        const float x=speed;
        return 0.007155f*x*x-0.346564f*x+28.425309f+35;
    }
};
static PumpFixture m(MASH_PUMP,true),b(BOIL_PUMP,false);
#else
struct Pump {
    int speed=0;
    bool dry=false,clogged=false,out=false,flowEnabled=true;
    double flow=0,total=0;
    unsigned calibrations=0;
    void setPumpSpeed(uint8_t n){speed=std::min<int>(n,220);dry=false;clogged=false;out=false;if(speed)total=0;}
    void setPumpOut(){out=true;}
    void pumpFlowReset(){flow=0;total=0;}
    uint16_t pumpFlow(){return uint16_t(std::fmod(flow,65536));}
    float flowTotal(){return float(total);}
    void setFlowScale(float f){assert(std::isfinite(f)&&f>0);calibrations++;}
    bool pumpIsDry(){return dry;}
    bool pumpIsClogged(){bool v=clogged;clogged=false;return v;}
    bool isRunning(){return speed>0;}
    float pumpTach(){return speed && flowEnabled && !dry?100.0f:0.0f;}
    unsigned pumpDiag(){return speed?1:0;}
    void Pump_Speed_Control(float){}
    void evolve(uint32_t ms){if(speed>0 && flowEnabled && !dry){flow+=ms*.125;total+=ms*.125;}}
} m,b;
#endif
struct Brewie {
    float mashTarget=0,boilTarget=0,boilingPoint=100;
    bool cooling=false,mashReached=false,boilReached=false,mashError=false,boilError=false,coolingError=false;
    bool mashHeater=false,boilHeater=false,boilLevelPermit=false;
    bool BoilHeatRequested(){return boilTarget>0&&!cooling;}
    void SetBoilLevelPermit(bool permit){boilLevelPermit=permit;if(!permit)boilHeater=false;}
    void Start(){}
    void Reset(){mashTarget=boilTarget=0;cooling=false;mashHeater=boilHeater=false;mashReached=boilReached=false;mashError=boilError=coolingError=false;}
    void SetHeating(){cooling=false;}
    void SetCooling(){cooling=true;coolingError=false;}
    void setTemperatures(float ma,float bo){if(ma>=0)mashTarget=ma;if(bo>=0)boilTarget=bo;mashReached=boilReached=false;mashError=boilError=false;if(ma==0)mashHeater=false;if(bo==0)boilHeater=false;}
    void SetBoilingPoint(float x){boilingPoint=x;}
    float GetBoilingPoint(){return boilingPoint;}
    bool MashHeaterOn(){return mashHeater;}
    bool BoilHeaterOn(){return boilHeater;}
    bool MashTempReached(){return mashReached;}
    bool BoilTempReached(){return boilReached;}
    bool ReadMashError(){bool x=mashError;mashError=false;return x;}
    bool ReadBoilError(){bool x=boilError;boilError=false;return x;}
    bool ReadCoolingError(){bool x=coolingError;coolingError=false;return x;}
    void StopOutputsForValveFault(){mashTarget=boilTarget=0;mashHeater=boilHeater=cooling=false;}
    void Temperature_Control(){}
    void Temperature_Average(){}
} controller;

// Extern declarations before including the actual extracted code.
void Process_Sensors();
void Process_Temperature(){}
void Power_On();
void Power_Off();
void Finish_Power_Off();
bool Brewie_Read();
void Brewie_Status();
uint8_t floatToStringAppend(float*,char*);
void Brewie_ACK_Write();
void Brewie_Command_Decode();
void Brewie_Step();
void Step_Change();
void Process_Step();
bool Step_Complete();
void Run_Sparge();
void Fill_Boil_Tank();
void Safety_Check();
void Check_Process_Safety();
void Check_Qualified_Thermal_Faults();
void Close_All_Valves();
void Brewie_Reset();
void Brewie_Pause();
void Fast_Water_Readings();
void Valve_Process();
void Valve_Cancel();
bool Valve_Movement_Busy();
uint32_t Valve_Epoch();
void Brewie_ActivateRoute();
void Brewie_CancelRoute(uint8_t);
void Brewie_BeginRoute();
void Valve_Event(uint8_t,uint8_t,uint16_t,uint16_t);
#ifndef RB_REAL_VALVE
void Valve_Process(){}
void Valve_Cancel(){}
bool Valve_Movement_Busy(){return false;}
uint32_t Valve_Epoch(){return 1;}
#endif
#include "Notifications.h"
#include "Notifications.cpp"

struct Event { RBEvent id;uint16_t a,b,c,d;int step;uint32_t ms;};
std::vector<Event> events;
static RBDiagnostics rbDiagnostics;
extern int8_t currStep;
static void RBLog(RBEvent e,uint16_t a=0,uint16_t b=0,uint16_t c=0,uint16_t d=0){
    events.push_back({e,a,b,c,d,currStep,millis()});
    rbDiagnostics.log(millis(),currStep,e,a,b,c,d);
}
#include "firmware_extracted.inc"

void Power_On(){powerOn=true;}
#ifndef RB019_PASSIVE
void Power_Off(){Brewie_Reset();Close_All_Valves();powerOn=false;}
void Finish_Power_Off(){powerOffPending=false;powerOn=false;}
#endif

static double massRaw=200;
static bool waterFlow=true;
// Existing scheduler model supplies ideal fresh pressure from synthetic tank.
// Dedicated R1 probes inject invalid/stale samples and run the actual safety logic.
void Process_Sensors(){
    if(!boilPump)return;
    const bool stopped=!boilPump->isRunning() && boilPump->pumpTach()<5;
    pressureQuality.observePump(stopped,millis());
    pressureQuality.rawAccepted(millis());
    if(stopped){
        waterVolume=float(massSensor)/toLiter;
        pressureQuality.levelAccepted(millis(),waterVolume);
    }
}

static void advanceClock(uint32_t dt){
    clockMs+=dt;
#ifdef RB_REAL_VALVE
    if(queueAt && copiesInjected<queueCopies && millis()-queueAt<0x80000000UL &&
       millis()-queueAt>=copiesInjected*1500UL){
        if(!queuedAt)queuedAt=millis();
        for(unsigned char c:queuedDuringValve)Serial.inject(c);
        ++copiesInjected;
    }
#endif
    if(waterFlow && gpio[INLET_1]) massRaw+=0.035*dt;
    massSensor=uint16_t(massRaw);
    m.evolve(dt);b.evolve(dt);
#ifdef RB_REAL_PUMP
    mashPumpA=m.current();boilPumpA=b.current();
#endif
}
static void advance(uint32_t ms){
    const uint32_t until=millis()+ms;
    while(millis()<until){
        const unsigned dt=std::min<uint32_t>(5,until-millis());
        advanceClock(dt);
        loop();
    }
}

static void check(bool result,const std::string& msg){
    if(!result){std::cerr<<"FAIL "<<msg<<" t="<<millis()<<" step="<<int(currStep)<<" active="<<stepActive<<" flags="<<brewing<<","<<brewiePause<<","<<spargeOverride<<","<<brewieWaterFill<<","<<brewieStepRequestFlag<<" speeds="<<m.speed<<","<<b.speed<<" mass="<<massSensor<<"\n";std::abort();}
}
static bool eventSeen(RBEvent e,uint16_t a,uint16_t b,size_t from=0){
    for(size_t i=from;i<events.size();i++)if(events[i].id==e && events[i].a==a && events[i].b==b)return true;
    return false;
}
static size_t indexEvent(RBEvent e,uint16_t a,size_t from){
    for(size_t i=from;i<events.size();i++)if(events[i].id==e && events[i].a==a)return i;
    return events.size();
}
// Independent sender oracle: use the unreversed 0x31 polynomial, reverse
// input/output bits; do not call the production reflected CRC implementation.
static uint8_t reverseBits(uint8_t x) {
    uint8_t y=0;for(unsigned i=0;i<8;++i){y=(y<<1)|(x&1);x>>=1;}return y;
}
static uint8_t fixtureCheckByte(const std::string& data) {
    uint8_t c=0;
    for(unsigned char x:data){c^=reverseBits(x);for(unsigned n=0;n<8;++n)c=(c&0x80)?uint8_t((c<<1)^0x31):uint8_t(c<<1);}
    return reverseBits(c);
}
static int packetId=65;
static void commandWithId(const std::string& payload, uint8_t id){
    check(payload.size()<100,"payload size for this test");
    // Historical frame layout with independent payload CRC oracle.
    std::string frame="$";frame+=char(id);frame+=char(payload.size());frame+=payload;frame+=char(fixtureCheckByte(payload));frame+="*";
    const std::string expected=std::string("$\x01",2)+frame[1]+"*\r\n";
    const auto offset=Serial.tx.size();
    for(unsigned char c:frame)Serial.inject(c);
    // One byte per iteration through the real UART reader.
    advance(uint32_t((frame.size()+3)*5));
#ifdef RB_REAL_VALVE
    for(unsigned tries=0;!Serial.rx.empty() && tries<2500;++tries)advance(10);
#endif
    check(Serial.rx.empty(),"RX drained");
    check(Serial.tx.find(expected,offset)!=std::string::npos,"real MCU ACK");
}
static void command(const std::string& payload){commandWithId(payload, uint8_t(packetId++));}
using Recipe=std::array<int,21>;
static Recipe recipe(int step,int primary,int seconds,int secondary=0){
    Recipe r{};r[0]=step;r[STEP_PRIMARY]=primary;r[STEP_SECONDARY]=secondary;r[STEP_TIME]=seconds;return r;
}
static void route(Recipe& r,int mash,int boil,int mi,int bi,int mr,int br){
    r[STEP_MASH_PUMP]=mash;r[STEP_BOIL_PUMP]=boil;r[STEP_MASH_INLET]=mi;r[STEP_BOIL_INLET]=bi;r[STEP_MASH_RETURN]=mr;r[STEP_BOIL_RETURN]=br;
}
static std::string payload(const Recipe& r){
    std::string s="P103";for(auto v:r)s+=" "+std::to_string(v);return s;
}
static void accept(int index,uint32_t limit=15000,bool requireActive=true){
    for(uint32_t n=0;n<limit && (currStep!=index || (requireActive&&!stepActive));n+=25)advance(25);
    unsigned valfaultcount=0;unsigned va=0,vb=0,vc=0,vd=0;unsigned overflowCount=0,overflowValve=0,overflowDetail=0;for(size_t i=0;i<events.size();i++){if(events[i].id==RB_VALVE_FAULT){valfaultcount++;va=events[i].a;vb=events[i].b;vc=events[i].c;vd=events[i].d;}if(events[i].id==RB_VALVE_OVERFLOW){overflowCount++;overflowValve=events[i].b;overflowDetail=events[i].d;}}
    check(currStep==index && (!requireActive||stepActive),"accept expected recipe step "+std::to_string(index)+" pending="+std::to_string(valveRoutePending)+" owner="+std::to_string(routeOwner)+" epoch="+std::to_string(pendingRouteEpoch)+"/"+std::to_string(Valve_Epoch())+" brewing="+std::to_string(brewing)+" pause="+std::to_string(brewiePause)+" thermal="+std::to_string(thermalFaultLatch)+" valve="+std::to_string(valveFaultLatch)+" flow="+std::to_string(spargeFlowFault)+" currents="+std::to_string(valveLastCurrent[0])+","+std::to_string(valveLastCurrent[1])+" valfaults="+std::to_string(valfaultcount)+"/"+std::to_string(va)+","+std::to_string(vb)+","+std::to_string(vc)+","+std::to_string(vd)+" overflow="+std::to_string(overflowCount)+"/"+std::to_string(overflowValve)+"/"+std::to_string(overflowDetail));
}
static void send(const Recipe& r){command(payload(r));}
static void boot(){
    brewie=&controller;mashPump=&m;boilPump=&b;toLiter=100;massRaw=200;massSensor=200;massTempInC=18;waterInletTemp=18;
    machineVoltage=240;boardTemp=250;acCurrent=5;calibrationSent=true;
    Brewie_Reset();Close_All_Valves();powerOn=true;advance(1000);command("P200");
    check(brewing && notificationsEnabled,"start accepted");
}
static void stop(){
    command("P999");advance(1000);
    check(!brewing && currStep==-1 && m.speed==0 && b.speed==0 && !gpio[INLET_1] && !gpio[INLET_2] && controller.mashTarget==0 && controller.boilTarget==0,"explicit reset shuts down commands");
}
static Recipe sparge(int idx,int sec=100){
    auto r=recipe(idx,6,sec,2);route(r,100,100,1,1,1,1);return r;
}
static Recipe boil(int idx,int sec=10){
    auto r=recipe(idx,6,sec);route(r,0,120,0,1,0,1);r[STEP_BOIL_TEMP]=1000;return r;
}
static void inBoil(){
    check(!spargeOverride && !brewieWaterFill && m.speed==0 && b.speed==120 && valveMatches(VALVE_MASH_IN,0) && valveMatches(VALVE_MASH_RET,0) && valveMatches(VALVE_BOIL_IN,1) && valveMatches(VALVE_BOIL_RET,1) && !gpio[INLET_1],"boil-only routing commands");
}
static void waitState(uint16_t to,uint32_t max=65000){
    auto from=events.size();
    for(size_t i=0;i<events.size();i++)if(events[i].id==RB_SPARGE_STATE && events[i].b==to)return;
    for(uint32_t t=0;t<max;t+=10){
        advance(10);
        if(to>=5){
#ifdef RB_REAL_PUMP
            bool state3=false,state5=false;
            for(size_t i=0;i<events.size();i++){
                if(events[i].id==RB_SPARGE_STATE && events[i].b==3)state3=true;
                if(events[i].id==RB_SPARGE_STATE && events[i].b==5)state5=true;
            }
            if(state3){
                if(m.speed==0)m.setPumpSpeed(100);
                if(m.pumpFlow()<2000)m.ticks=3000;
            }
            if(state5){
                if(b.speed==0)b.setPumpSpeed(100);
                if(b.pumpFlow()<2000)b.ticks=3000;
            }
#endif
        }
        for(size_t i=from;i<events.size();i++)if(events[i].id==RB_SPARGE_STATE && events[i].b==to)return;
    }
    check(false,"expected sparge state "+std::to_string(to));
}
static void enterSparge(int idx=0,int duration=100){
    send(sparge(idx,duration));accept(idx);
    check(spargeOverride && m.speed==0 && b.speed==0,"sparge override starts with both recipe pumps zero");
}
static void transitionCase(int target,bool manual){
    boot();enterSparge();
    // Buffer the successor before the old step ends, as the frontend does.
    send(boil(1,300));
    waitState(target);
    size_t from=events.size();
    if(manual)command("P204");
    else {
        // Expire the simulated recipe timer without modifying the firmware logic.
        // Left time is the timer output of the simulated host clock; the normal
        // full-cycle scenario below also exercises actual second-by-second expiry.
        leftTime=0;
        advance(10);
    }
    accept(1);
    auto stopAt=indexEvent(RB_TRANSFER_STOP,manual?1:3,from);
    auto acceptAt=indexEvent(RB_STEP_ACCEPT,1,from);
    check(stopAt<acceptAt && acceptAt<events.size(),"old transfer stopped before new recipe acceptance");
    inBoil();advance(2000);inBoil();
    check(!eventSeen(RB_SPARGE_STATE,0,1,acceptAt),"no sparge restart after boil acceptance");
    check(!spargeFlowFault && !brewiePause,"healthy simulated transition");
    stop();
    std::cout<<"PASS transition "<<(manual?"manual":"timed")<<" from sparge state "<<target<<"\n";
}
static void faultCase(int target){
    boot();enterSparge(0,300);send(boil(1,300));waitState(target);
    if(target==3){m.flowEnabled=false;b.pumpFlowReset();}
    else {b.flowEnabled=false;b.pumpFlowReset();m.pumpFlowReset();}
    advance(61000);
    check(spargeFlowFault && brewiePause && !brewing && m.speed==0 && b.speed==0 && !gpio[INLET_1],"timeout stops commands and latches");
    check(eventSeen(RB_SPARGE_TIMEOUT,target,1),"timeout event");
    command("P202");advance(1000);
    check(!brewing && m.speed==0 && b.speed==0 && spargeFlowFault && eventSeen(RB_RESUME,0,1),"continue blocked");
    command("P200");advance(1000);
    check(!brewing && m.speed==0 && b.speed==0 && spargeFlowFault && eventSeen(RB_START,0,1),"start blocked");
    stop();check(!spargeFlowFault,"explicit reset clears latch");
    std::cout<<"PASS sparge flow fault state "<<target<<" blocks start and continue\n";
}
static void fullCycle(){
    boot();
    auto fill=recipe(0,1,180);fill[STEP_WATER]=80;
    auto mashHeat=recipe(1,2,300);route(mashHeat,70,0,1,0,1,0);mashHeat[STEP_MASH_TEMP]=650;
    auto mashHold=recipe(2,6,6);route(mashHold,70,0,1,0,1,0);mashHold[STEP_MASH_TEMP]=650;
    auto spar=sparge(3,60);
    auto transfer=recipe(4,4,120);route(transfer,220,0,0,1,1,1);
    auto boilHeat=recipe(5,3,300);route(boilHeat,0,120,0,1,0,1);boilHeat[STEP_BOIL_TEMP]=950;
    auto hard=recipe(6,7,300);route(hard,0,120,0,1,0,1);
    auto hold=boil(7,8);
    auto cool=recipe(8,10,300);route(cool,0,120,0,1,0,1);cool[STEP_BOIL_TEMP]=200;cool[STEP_COOL_VALVE]=1;
    auto drain=recipe(9,5,120);route(drain,0,220,0,0,0,1);drain[STEP_OUTLET]=1;
    auto end=recipe(10,8,900);
    send(fill);accept(0);send(mashHeat);
    accept(1,150000);
    check(!brewieWaterFill && !gpio[INLET_1] && controller.mashTarget==65,"fill completion and mash heating request");
    std::cout<<"PASS autonomous water fill -> mash heat\n";
    send(mashHold);controller.mashReached=true;advance(3000);accept(2);
    check(m.speed==70 && b.speed==0 && controller.mashTarget==65,"mash recirculation");
    send(spar);accept(3,15000);
    check(spargeOverride,"timed mash -> sparge");
    send(transfer);accept(4,70000);
    check(!spargeOverride && !brewieWaterFill && m.speed==220 && b.speed==0,"timed sparge -> mash drain");
    std::cout<<"PASS mash heat/hold -> sparge -> mash-to-boil transfer\n";
    send(boilHeat);m.dry=true;
#ifdef RB_REAL_PUMP
    accept(5,65000);m.dry=false;
#else
    advance(3000);accept(5);
#endif
    inBoil();
    send(hard);controller.boilReached=true;advance(3000);accept(6);
    check(controller.boilTarget==100,"hard boil target requested");
    send(hold);controller.boilReached=true;advance(3000);accept(7);inBoil();
    send(cool);accept(8,15000);
    check(controller.cooling && controller.boilTarget==20 && valveMatches(VALVE_COOL,1) && m.speed==0,"cooling route requested");
    send(drain);controller.boilReached=true;advance(3000);accept(9);
    check(valveMatches(VALVE_OUTLET,1) && m.speed==0 && b.speed==220 && !controller.cooling,"outlet drain commanded");
    send(end);b.dry=true;
#ifdef RB_REAL_PUMP
    accept(10,65000);b.dry=false;
#else
    advance(3000);accept(10);
#endif
    check(m.speed==0 && b.speed==0 && valveMatches(VALVE_OUTLET,0),"end step commands stopped");
    stop();
    std::cout<<"PASS boil heat/hard boil/hold -> cooling -> drain -> reset\n";
    check(Serial.tx.find("E007,")==std::string::npos && !spargeFlowFault,"no simulated spurious E007");
    check(Serial.tx.find("!RB1,")!=std::string::npos,"actual RB1 serial output");
    std::cout<<"PASS complete simulated cycle ("<<events.size()<<" diagnostic events)\n";
}
static void heaterFault(){
    boot();auto r=recipe(0,6,300);route(r,70,0,1,0,1,0);r[STEP_MASH_TEMP]=650;send(r);accept(0);
    auto next=boil(1,300);send(next);
    controller.mashError=true;advance(1200);
    check(brewiePause && !brewing && safetyShutdown && m.speed==0 && b.speed==0 && controller.mashTarget==0,"fault pauses and shuts commands");
    check(Serial.tx.find("E007,")!=std::string::npos,"actual status includes E007");
    stop();std::cout<<"PASS E007 injected flag -> real safety check, pause and notification\n";
}
static void recordedRecipe(const char* path,bool retry=false){
    std::ifstream input(path);
    check(bool(input),"recorded recipe fixture opens");boot();
    std::string original;
    int count=0,sparges=0,duplicates=0;
    const auto traceStart=events.size();
    auto replay=[&](const std::string& commandText){
        const auto id=uint8_t(packetId++);
        commandWithId(commandText,id);
        if(retry){
            const auto from=events.size();
            commandWithId(commandText,id);
            check(eventSeen(RB_STEP_RETRY,id,commandText=="P204"?204:103,from),"recorded retry logged");
            duplicates++;
        }
    };
    while(std::getline(input,original)){
        std::istringstream fields(original);
        std::string code;fields>>code;check(code=="P103","recorded P103");
        Recipe r{};for(auto& v:r)check(bool(fields>>v),"21 numeric recipe fields");
        std::string tail;check(!(fields>>tail),"exact 21 fields");
        if(count>0){
            if(spargeOverride){waitState(5);sparges++;}
            replay(original);
            replay("P204");
        }else replay(original);
        accept(r[0]);
        for(int i=0;i<21;i++){
            // Primary 7 and secondary 3 purposely set the boil temperature to 1000.
            int expected=(i==STEP_BOIL_TEMP && (r[STEP_PRIMARY]==7 || r[STEP_SECONDARY]==3))?1000:r[i];
            check(brewieStep[i]==expected,"actual recipe field preservation step "+std::to_string(r[0])+" field "+std::to_string(i));
        }
        const int expectedMode=(r[STEP_SECONDARY]==2 && r[STEP_MASH_PUMP]>0)?0:
                     (r[STEP_PRIMARY]==4 && r[STEP_MASH_PUMP]>0?1:
                      (r[STEP_PRIMARY]==5 && r[STEP_BOIL_PUMP]>0?2:0));
        auto modeEvent=std::find_if(events.rbegin(),events.rend(),[](const Event& e){return e.id==RB_PUMP_MODE;});
        check(modeEvent!=events.rend() && modeEvent->step==r[0] && modeEvent->a==expectedMode,"mode log matches active recipe");
        check(spargeOverride==(r[STEP_SECONDARY]==2 && r[STEP_MASH_PUMP]>0),"sparge owner matches input recipe");
        check(brewieWaterFill==(r[STEP_PRIMARY]==1),"fill owner matches input recipe");
        if(spargeOverride)check(m.speed==0 && b.speed==0,"sparge initial recipe pump suppression");
        else{
            check(m.speed==std::min(220,r[STEP_MASH_PUMP]) && b.speed==std::min(220,r[STEP_BOIL_PUMP]),"effective pump speed matches recipe");
            if(r[STEP_PRIMARY]!=6 || r[STEP_TIME]!=0){
                check(valveMatches(VALVE_MASH_IN,r[STEP_MASH_INLET]) && valveMatches(VALVE_BOIL_IN,r[STEP_BOIL_INLET]) &&
                      valveMatches(VALVE_MASH_RET,r[STEP_MASH_RETURN]) && valveMatches(VALVE_BOIL_RET,r[STEP_BOIL_RETURN]),"effective valve requests match recorded recipe");
            }
        }
        ++count;
    }
    check(count>0,"recorded recipe not empty");
    if(retry){
        const auto accepted=std::count_if(events.begin()+traceStart,events.end(),[](const Event& e){return e.id==RB_STEP_ACCEPT;});
        check(accepted==count && duplicates==count*2-1,"recorded duplicate stress executes each recipe once");
    }
    stop();std::cout<<"PASS recorded command sequence "<<count<<" steps, "<<sparges<<" active sparge handoffs, "<<duplicates<<" injected duplicate frames\n";
}
static void boundaryFault(int mode){
    boot();auto r=recipe(0,6,300);route(r,70,0,1,0,1,0);r[STEP_MASH_TEMP]=650;send(r);accept(0);
    send(boil(1,300));
    if(mode==1){
        // A timed handoff already waiting to be reported.
        requestNextStep=true;
        stepActive=false;
    }
    if(mode==2){
        EnableNotifications(false);
        for(int i=0;i<4;i++)check(AddNotification("P303"),"normal queue full");
        controller.coolingError=true;controller.boilError=true;
    }
    const auto before=Serial.tx.size();
    controller.mashError=true;
    if(mode==0)command("P204");
    else advance(5);
    check(thermalFaultLatch==(mode==2?7:2),"thermal fault mask");
    check(brewiePause && !brewing && safetyShutdown && !m.speed && !b.speed &&
          controller.mashTarget==0 && controller.boilTarget==0 &&
          !gpio[INLET_1] && !gpio[INLET_2],"qualified fault shuts down");
    check(!requestNextStep && !brewieStepRequestFlag,"handoff cancelled");
    advance(2200);
    check(Serial.tx.find("E007,",before)!=std::string::npos,"E007 delivered despite handoff or queue congestion");
    if (mode==2) {
        check(Serial.tx.find("E006,",before)!=std::string::npos && Serial.tx.find("E008,",before)!=std::string::npos,"all simultaneous faults delivered");
        check(Serial.tx.find("P303,P303,P303,P303,",before)!=std::string::npos,"normal notification queue preserved");
    }
    check(!pendingThermalFaults,"fault sent once");
    check(!eventSeen(RB_STEP_ACCEPT,1,0),"buffered next step not accepted");
    command("P200");command("P202");command("P124");command("P204");
    advance(1200);
    check(!brewing && !m.speed && !b.speed && thermalFaultLatch,"restart and direct outputs blocked");
    check(eventSeen(RB_THERMAL_BLOCK,thermalFaultLatch,202),"resume block recorded");
    stop();
    check(!thermalFaultLatch && !pendingThermalFaults,"explicit reset clears latch");
    std::cout<<"PASS qualified fault boundary scenario "<<mode<<" -> shutdown, status delivery, reset required\n";
}
static void manualThermalFault(){
    boot();stop();
    // Reset now completes queued closures before permitting manual starts.
    for(unsigned t=0;t<10000 && Valve_Movement_Busy();t+=20)advance(20);
    check(!Valve_Movement_Busy(),"manual heating starts after reset closures");
    command("P150 650");
    check(controller.mashTarget==65 && !brewing && powerOn,"powered manual heating setup");
    const auto offset=Serial.tx.size();
    controller.mashError=true;
    advance(1200);
    check(thermalFaultLatch==2 && !controller.mashTarget && !controller.boilTarget &&
          !m.speed && !b.speed && brewiePause && !brewing,"manual qualified fault stops output requests");
    check(Serial.tx.find("E007,",offset)!=std::string::npos,"manual thermal status delivered");
    command("P150 650");advance(1000);
    check(!controller.mashTarget,"manual heating restart blocked");
    stop();
    std::cout<<"PASS powered manual thermal fault reporting and stop request\n";
}
#ifdef RB_REAL_VALVE
static void valveDriverCase(){
    boot();advance(10000);const uint8_t valve=VALVE_BOIL_IN;
    const auto now=millis();
    setValve(valve,0);
    check(millis()==now,"repeat close is cached");
    check(gpio[PWR_EN_SERVO]==LOW,"repeat valve command leaves servo power off");
    std::cout<<"PASS repeated valve request servo power="<<gpio[PWR_EN_SERVO]<<std::endl;
    setValve(valve,1);
    advance(800);
    check(valveMatches(valve,1)&&OCR4A==1300,"open request PWM and completed cache");
    uint32_t t=millis();setValve(valve,132);
    advance(800);
    check(millis()-t>=800 && OCR4A==2520,"pinch command movement window and PWM register");
    setValve(valve,0);advance(800);t=millis();setValve(valve,226);
    check(valveMatches(valve,0)&&millis()==t&&gpio[PWR_EN_SERVO]==LOW,"invalid angle rejected without movement");
    check(valveFaultLatch!=0,"invalid setpoint latches");
    check(!rbActualSetValve(10,1)&&millis()==t,"invalid valve index rejected without movement");
    std::cout<<"PASS invalid valve target cache="<<int(valveState[valve])
             <<" PWM="<<OCR4A<<" servo_power="<<gpio[PWR_EN_SERVO]<<std::endl;
    stop();
}
static void valveAmbiguousCurrent(){
    boot();advance(10000);const uint8_t valve=VALVE_BOIL_IN;
    setValve(valve,0);valveCurrent[valve]=60;
    setValve(valve,1);
    const auto before=millis();setValve(valve,1);
    std::cout<<"OBSERVATION intermediate-current command cached="<<int(valveState[valve])
             <<" synthetic_angle="<<int(syntheticAngle[valve])
             <<" error="<<int(valveError[valve])<<" retry_elapsed_ms="<<millis()-before<<std::endl;
    valveCurrent[valve]=130;
    stop();
}
static void overdueTimer(){
    boot();advance(10000);auto r=recipe(0,6,1);route(r,0,0,1,1,1,1);
    send(r);accept(0,150000,false);
    const auto remain=leftTime;const auto elapsed=millis()-statusTime;
    check(elapsed>2000 && remain==1,"real valve changes overrun short timer");
    advance(5);
    std::cout<<"OBSERVATION short step remaining after "<<elapsed<<"ms blocking route setup="<<leftTime<<std::endl;
    stop();
}
static void valveAckDelay(){
    boot();advance(10000);auto r=recipe(0,6,10);route(r,0,0,1,1,1,1);
    // Inject a separately framed stop-pump request partway through blocking
    // valve setup. Model queued RX bytes, not real UART FIFO capacity.
    std::string payload="P125";
    queuedDuringValve="$";queuedDuringValve+=char(120);queuedDuringValve+=char(payload.size());
    queuedDuringValve+=payload;queuedDuringValve+=char(fixtureCheckByte(payload));queuedDuringValve+="*";
    awaitedAck=std::string("$\x01",2)+char(120)+"*\r\n";
    // analogRead arms arrival 10 ms into the first actual valve movement.
    send(r);accept(0,150000,false);
    advance(500);
    check(queuedAt && ackAt>queuedAt,"queued command received real ACK");
    std::cout<<"OBSERVATION queued command ACK latency_ms="<<ackAt-queuedAt<<std::endl;
    check(ackAt-queuedAt<1500,"ACK latency below 1500 ms target");
    stop();
}
static void waitValveFault(uint32_t limit=60000){
    const auto at=millis();
    while(!valveFaultLatch && millis()-at<limit)advance(10);
    check(valveFaultLatch!=0,"expected qualified valve latch");
}
static void verifyValveBlocked(uint8_t valve){
    const auto bit=uint16_t(1u<<valve);
    check(valveFaultLatch&bit,"correct valve bit latched");
    const auto writes=nonzeroDacWrites;
    advance(5000);
    const auto code="E20"+std::to_string(valve)+",";
    check(Serial.tx.find(code)!=std::string::npos,"existing E20x status delivered");
    for(const char* c:{"P200","P202","P126","P151 950","P110","P204"}){
        command(c);advance(1000);
    }
    check(!m.speed&&!b.speed&&valveFaultLatch,"restart and direct commands blocked");
    // Simulate electrically healthy reading during an explicit stop; software
    // reset must not clear a historical qualified valve fault.
    valveCurrent[valve]=130;
    stop();
    check(valveFaultLatch&bit,"software reset retains valve latch");
    command("P200");advance(1000);
    check(!brewing&&!m.speed&&!b.speed&&nonzeroDacWrites==writes,"no restart after reset");
    std::cout<<"PASS valve "<<unsigned(valve)<<" stopped outputs, delivered "<<code<<" and retained interlock\n";
}
static void valveLowCurrent(int mode){
    boot();advance(10000);const auto before=nonzeroDacWrites;
    valveCurrent[VALVE_BOIL_IN]=10;
    if(mode){
        EnableNotifications(false);
        if(mode==2)for(int i=0;i<4;i++)check(AddNotification("P303"),"normal queue full");
    }
    send(boil(0,300));waitValveFault();
    check(nonzeroDacWrites==before,"no nonzero DAC command anywhere in failed new recipe setup");
    const auto evidence=std::find_if(events.begin(),events.end(),[](const Event& e){
        return e.id==RB_VALVE_FAULT && e.a==VALVE_BOIL_IN && e.b==1 && e.c==10 && e.d==VALVE_OPEN_ANGLE;});
    check(evidence!=events.end(),"qualified current and requested target logged");
    verifyValveBlocked(VALVE_BOIL_IN);
}
static void valveManualFault(){
    boot();advance(10000);auto r=recipe(0,6,300);route(r,100,0,1,0,1,0);r[STEP_MASH_TEMP]=650;
    send(r);accept(0);controller.mashHeater=true;gpio[INLET_1]=1;
    valveCurrent[VALVE_BOIL_IN]=10;
    command("P114");waitValveFault();verifyValveBlocked(VALVE_BOIL_IN);
}
static void valveSpargeFault(bool reverse){
    boot();advance(10000);enterSparge(0,300);
    if(reverse){waitState(3);valveCurrent[VALVE_MASH_IN]=10;}
    else valveCurrent[VALVE_BOIL_IN]=10;
    waitValveFault();verifyValveBlocked(reverse?VALVE_MASH_IN:VALVE_BOIL_IN);
}
static void valveFillFault(){
    boot();advance(10000);auto r=recipe(0,1,180);r[STEP_WATER]=80;send(r);accept(0);
    valveCurrent[VALVE_BOIL_IN]=10;
    waitValveFault(150000);verifyValveBlocked(VALVE_BOIL_IN);
}

#endif
#ifdef RB_REAL_PUMP
// Independent checks on actual DAC frames and valve requests.
static bool pinchAfter(size_t at){
    for(size_t i=at;i<valveRequests.size();++i)
        if(valveRequests[i].value==VALVE_PINCH_ANGLE)return true;
    return false;
}
static Recipe drainRecipe(int idx,bool mash){
    auto r=recipe(idx,mash?4:5,120);
    if(mash)route(r,150,0,0,1,1,1);
    else {route(r,0,150,0,0,0,1);r[STEP_OUTLET]=1;}
    return r;
}
#ifdef RB_REAL_VALVE
static void valvePumpOutFault(bool mash){
    boot();advance(10000);send(drainRecipe(0,mash));accept(0);
    auto& p=mash?m:b;p.dry=true;valveCurrent[VALVE_BOIL_RET]=10;
    waitValveFault();verifyValveBlocked(VALVE_BOIL_RET);
}
#endif
static void terminalPumpOut(bool mash,bool successor){
    boot();send(drainRecipe(0,mash));accept(0);
    auto& p=mash?m:b;
    auto start=valveRequests.size();
    if(successor)send(boil(1,300));
    p.dry=true;
    // Wait until the driver reports dry in the actual status tick.
    // 5ms stepping preserves ordering relative to Step_Complete.
    for(unsigned t=0;t<65000 && !p.pumpIsDry();t+=5)advance(5);
    check(p.pumpIsDry() && pinchAfter(start),"terminal pump-out entered");
    bool nonzero=p.speed!=0;
    bool closureWhileRunning=false;
    for(size_t i=start;i<valveRequests.size();++i){
        auto v=valveRequests[i];
        if((v.valve==VALVE_MASH_RET || v.valve==VALVE_BOIL_RET) && v.value==VALVE_CLOSE && (mash?v.mash:v.boil))closureWhileRunning=true;
    }
    unsigned terminalSpeed=p.speed;
    if(successor){
        p.dry=false;accept(1,50000);inBoil();
        unsigned speedBefore=b.speed;advance(3000);inBoil();check(speedBefore==b.speed,"boil remains stable");
    }else{
        advance(5000);
    }
    std::cout<<"OBSERVATION terminal pump-out "<<(mash?"mash":"boil")<<" successor="<<successor
             <<" terminal DAC="<<terminalSpeed<<" closure while active="<<closureWhileRunning
             <<" after 5s/accept DAC="<<p.speed<<std::endl;
    check(!nonzero && !closureWhileRunning,"zero DAC before terminal return closures");
    check(eventSeen(RB_PUMP_DRY,mash?1:2,0),"terminal dry event reports stopped driver");
    if(!successor)check(!p.speed&&!p.isRunning(),"no resume without successor");

    p.dry=false;stop();
}
static void stalePumpOut(bool mash,int phase){
    boot();send(drainRecipe(0,mash));accept(0);
    auto& p=mash?m:b;
    if(phase){
        const auto initial=valveRequests.size();
        p.dry=true;
        for(unsigned t=0;t<40000 && !pinchAfter(initial);t+=5)advance(5);
        check(pinchAfter(initial)&&!p.speed,"reached pump-out stop/pinch phase");
        if(phase==2){
            for(unsigned t=0;t<12000 && !p.speed;t+=5)advance(5);
            check(p.speed>0&&!p.pumpIsDry(),"reached pump-out retry phase");
        }
        p.dry=false;
    }
    // Next recipe reuses the same physical pump, but is ordinary circulation.
    auto next=boil(1,300);
    if(mash){route(next,100,0,1,0,1,0);next[STEP_BOIL_TEMP]=0;next[STEP_MASH_TEMP]=650;}
    send(next);command("P204");accept(1);
    const auto at=valveRequests.size();
    p.dry=true;advance(45000);
    bool pinched=pinchAfter(at);
    std::cout<<"OBSERVATION inherited pump-out after manual handoff "<<(mash?"mash":"boil")
             <<" phase="<<phase<<" pinch="<<pinched<<" DAC="<<p.speed<<std::endl;
    check(!pinched,"ordinary circulation must not inherit pump-out routing");

    stop();
}
static void manualDrainWait(bool mash){
    boot();send(drainRecipe(0,mash));accept(0);
    auto& p=mash?m:b;
    // Frontend accepts Next Step but its successor is not yet available.
    command("P204");advance(3000);
    std::cout<<"OBSERVATION manual pump-out handoff without successor "<<(mash?"mash":"boil")
             <<" DAC="<<p.speed<<std::endl;
    check(!p.speed&&!p.isRunning(),"manual stop remains stopped while awaiting recipe");
    check(eventSeen(RB_TRANSFER_STOP,4,0),"manual pump-out cancellation logged");

    stop();
}
static void zeroTachSparge(int target){
    boot();enterSparge(0,300);send(boil(1,300));waitState(target);
    auto& p=target==3?m:b;
    p.zeroTach=true;advance(15000);
    check(brewiePause && !brewing && !m.speed && !b.speed,"zero tach causes stop");
    check(Serial.tx.find(target==3?"E009,":"E010,")!=std::string::npos,"clog status reported");
    std::cout<<"PASS real driver zero tach sparge "<<target<<" stops via clog status before timeout\n";
    stop();
}
#endif
static unsigned numberOfEvents(RBEvent e, uint16_t a, size_t from=0){
    unsigned count=0;for(size_t i=from;i<events.size();++i)if(events[i].id==e && events[i].a==a)++count;return count;
}
static void retryRecipe(int afterAccept){
    boot();enterSparge();waitState(3);
    const auto next=boil(1,300);
    const auto text=payload(next);
    uint8_t id=uint8_t(packetId++);
    commandWithId(text,id);
    if(afterAccept){leftTime=0;advance(1100);accept(1);}
    // This is the same packet as the first send; no new frontend command intervenes.
    advance(1500);
    const auto from=Serial.tx.size();
    const auto traceFrom=events.size();
    commandWithId(text,id);
    advance(1000);
    check(!brewiePause && brewing && Serial.tx.find("E300,",from)==std::string::npos,"P103 retry doesn't pause");
    check(brewieStepBuffer[0]==(afterAccept?-1:1),"P103 retry does not buffer already accepted recipe");
    check(eventSeen(RB_STEP_RETRY,id,103,traceFrom),"P103 duplicate logged");
    check(Serial.tx.find(text,from)==std::string::npos,"duplicate P103 does not produce a second status echo");
    if(afterAccept)inBoil();
    std::cout<<"PASS retry P103 accepted_before_retry="<<afterAccept<<" buffer="<<brewieStepBuffer[0]
             <<" step="<<int(currStep)<<" paused="<<brewiePause<<" E300="<<(Serial.tx.find("E300,",from)!=std::string::npos)<<std::endl;
    stop();
}
static void retryNext(int target){
    boot();enterSparge();send(boil(1,300));waitState(target);
    uint8_t id=uint8_t(packetId++);
    const auto from=events.size();
    commandWithId("P204",id);accept(1);inBoil();
    advance(3500);
    check(currStep==1 && stepActive,"still in boil before retry");
    commandWithId("P204",id);
    advance(1000);
    check(currStep==1 && stepActive && numberOfEvents(RB_NEXT,1,from)==1,"retry must not advance twice");
    check(eventSeen(RB_STEP_RETRY,id,204,from),"P204 duplicate logged");
    inBoil();
    std::cout<<"PASS retry P204 sparge_state="<<target<<" step="<<int(currStep)
             <<" active="<<stepActive<<" accepted_next_events="<<numberOfEvents(RB_NEXT,1,from)<<std::endl;
    // Distinct new packet ID must still accept an intentional second Next.
    commandWithId("P204",id+1);advance(1000);
    check(numberOfEvents(RB_NEXT,1,from)==2,"new packet ID permits deliberate Next");
    stop();
}
static void retryStop(){
    boot();send(boil(0,300));accept(0);
    const auto from=events.size();
    const uint8_t id=uint8_t(packetId++);
    commandWithId("P204",id);advance(1000);
    commandWithId("P999",id);advance(1000);
    commandWithId("P999",id);advance(1000);
    check(numberOfEvents(RB_RESET,0,from)==2,"same-ID stop with changed payload and duplicate stop both execute");
    check(!brewing&&!m.speed&&!b.speed&&!gpio[INLET_1]&&!gpio[INLET_2],"both stop commands remain effective");
    std::cout<<"PASS same-ID changed payload and repeated Stop always decode"<<std::endl;
}
static void retryIdentity(){
    // Exercise the actual production helper directly with full frame metadata.
    auto receive=[](uint8_t id,const char* payload){
        auto length=std::strlen(payload);
        brewieData[0]=char(id);brewieData[1]=char(length);
        std::memcpy(&brewieData[2],payload,length+1);
        return Brewie_IsStepRetry(uint8_t(length+3));
    };
    clockMs=100;
    check(!receive(9,"P204"),"first Next");
    clockMs+=1500;
    check(receive(9,"P204"),"same ID and payload");
    check(!receive(11,"P204"),"new ID including skipped 10");
    check(!receive(11,"P103 1"),"same ID different command");
    check(!receive(11,"P103 2"),"same ID different recipe payload");
    check(receive(11,"P103 2"),"identical recipe");
    check(!receive(12,"P201"),"Pause passes");
    check(!receive(11,"P103 2"),"intervening command invalidates cache");
    clockMs+=10001;
    check(!receive(11,"P103 2"),"bounded expiry");
    check(!receive(254,"P204"),"last ID before wrap");
    check(!receive(0,"P204"),"ID wrap through zero is a fresh command");
    check(receive(0,"P204"),"zero ID retry");
    check(!receive(1,"P204"),"new ID after wrap");
    clockMs=0xffffff00UL;
    check(!receive(2,"P204"),"new command near clock wrap");
    clockMs+=1500;
    check(receive(2,"P204"),"unsigned clock wrap");
    // A series of duplicates does not extend the window.
    clockMs+=8501;
    check(!receive(2,"P204"),"duplicates do not extend 10s window");
    std::cout<<"PASS exact ID/payload check, cache invalidation, ID and millis wrap, expiry"<<std::endl;
}
#ifdef RB_REAL_VALVE
static void retryQueued(){
    boot();auto r=recipe(0,6,30);route(r,0,0,1,1,1,1);
    const uint8_t id=120;const std::string text="P204";
    queuedDuringValve="$";queuedDuringValve+=char(id);queuedDuringValve+=char(text.size());
    queuedDuringValve+=text;queuedDuringValve+=char(fixtureCheckByte(text));queuedDuringValve+="*";
    awaitedAck=std::string("$\x01",2)+char(id)+"*\r\n";
    queueCopies=3;
    const auto from=events.size();
    send(r);accept(0);advance(2000);
    const auto last=Serial.tx.size();
    unsigned acks=0;for(size_t start=0;(start=Serial.tx.find(awaitedAck,start))!=std::string::npos;start+=awaitedAck.size())++acks;
    std::cout<<"queued_copies="<<copiesInjected<<" acks="<<acks<<" pending_bytes="<<Serial.rx.size()<<std::endl;
    check(last>0 && copiesInjected==3 && acks==3,"original and two queued retry ACKs");
    check(numberOfEvents(RB_NEXT,1,from)==1 && numberOfEvents(RB_STEP_RETRY,id,from)==2,"three copies execute exactly once");
    check(ackAt-queuedAt<1500,"first ACK meets 1500 ms target under cooperative valves");
    std::cout<<"PASS queued retries during real valve setup: acks="<<acks<<" next_executions=1 latency_ms="<<ackAt-queuedAt<<std::endl;
    stop();
}
#endif
static void fillInterrupt(){
    boot();auto r=recipe(0,1,180);r[STEP_WATER]=80;send(r);accept(0);send(boil(1,300));
    advance(6000);check(gpio[INLET_1] && brewieWaterFill,"active fill inlet");
    const auto from=events.size();command("P204");accept(1);inBoil();
    check(indexEvent(RB_TRANSFER_STOP,1,from)<indexEvent(RB_STEP_ACCEPT,1,from),"fill cancelled before boil acceptance");
    stop();std::cout<<"PASS manual transition during active water filling\n";
}
#ifdef RB_REAL_VALVE
#include "serial_communication_cases.h"
#endif
static void rb018Defects(){
#ifdef RB_REAL_VALVE
    boot();advance(10000);
    brewieStep[0]=0;currStep=0;brewing=true;brewiePause=false;brewieStepRequestFlag=false;
    Brewie_BeginRoute();
    pendingMashPump=0;pendingBoilPump=120;pendingBoilTemperature=100;pendingWaterInlet=1;pendingWater=0;
    setValve(VALVE_BOIL_IN,VALVE_OPEN);
    Brewie_ActivateRoute();advance(100);check(Valve_Movement_Busy() && valveRoutePending,"active movement before cancellation");
    check(valveRoutePending,"DEF-001 pending route exists");
    command("P201");
    check(!valveRoutePending&&!m.speed&&!b.speed&&!controller.boilTarget&&!gpio[INLET_1],
          "DEF-001 pause cancels pending route and outputs");
    for(int i=0;i<100;i++){advance(100);check(!valveRoutePending&&!m.speed&&!b.speed&&!gpio[INLET_1]&&!gpio[INLET_2],"sustained cancellation");}
    stop();

    boot();advance(10000);
    brewieStep[0]=0;currStep=0;brewing=true;brewiePause=false;brewieStepRequestFlag=false;
    Brewie_BeginRoute();pendingMashPump=0;pendingBoilPump=120;pendingBoilTemperature=100;pendingWaterInlet=1;pendingWater=0;
    setValve(VALVE_BOIL_IN,VALVE_OPEN);Brewie_ActivateRoute();advance(100);check(Valve_Movement_Busy() && valveRoutePending,"active movement before cancellation");
    thermalFaultLatch=2;pendingThermalFaults=2;
    advance(1);
    check(!valveRoutePending&&!m.speed&&!b.speed&&!controller.boilTarget&&!gpio[INLET_1],
          "DEF-002 thermal fault inhibits pending route");
    stop();

    boot();advance(10000);
    brewieStep[0]=0;currStep=0;brewing=true;brewiePause=false;brewieStepRequestFlag=false;
    Brewie_BeginRoute();pendingMashPump=0;pendingBoilPump=120;pendingBoilTemperature=100;pendingWaterInlet=1;pendingWater=0;
    setValve(VALVE_BOIL_IN,VALVE_OPEN);Brewie_ActivateRoute();advance(100);check(Valve_Movement_Busy() && valveRoutePending,"active movement before cancellation");
    command("P204");
    check(!valveRoutePending&&!m.speed&&!b.speed&&currStep==0,
          "DEF-003 Next Step cancels pending route");
    stop();

    boot();advance(10000);
    brewieStep[0]=0;currStep=0;brewing=true;brewiePause=false;brewieStepRequestFlag=false;
    Brewie_BeginRoute();pendingMashPump=0;pendingBoilPump=120;pendingBoilTemperature=100;pendingWaterInlet=1;pendingWater=0;
    setValve(VALVE_BOIL_IN,VALVE_OPEN);Brewie_ActivateRoute();advance(100);check(Valve_Movement_Busy() && valveRoutePending,"active movement before cancellation");
    command("P127");
    check(!valveRoutePending&&!b.speed,
          "DEF-004 P127 invalidates pending route");
    stop();

    boot();advance(10000);
    for(uint8_t i=0;i<65;i++)setValve(i%10,(i%2)?VALVE_OPEN:VALVE_CLOSE);
    advance(9000);
    check(!valveFaultLatch&&!Valve_Queue_Overflow(),
          "DEF-005 queue pressure is coalesced without silent cancellation");
    for(uint8_t i=0;i<10;i++) check(valveState[i]==((i%2)?VALVE_OPEN_ANGLE:VALVE_CLOSE_ANGLE), "DEF-005 every final valve target retained");
    stop();

    boot();advance(10000);
    setValve(VALVE_BOIL_IN,VALVE_OPEN);advance(100);
    setValve(VALVE_BOIL_IN,VALVE_CLOSE);
    setValve(VALVE_BOIL_IN,VALVE_OPEN);advance(2500);
    check(valveState[VALVE_BOIL_IN]==VALVE_OPEN_ANGLE,
          "DEF-006 OPEN-CLOSE-OPEN leaves open cache");
    stop();
    // Exercise manual closure at multiple points in pending movement.
    for(uint32_t delay : {0U, 1U, 100U, 400U, 650U, 790U}){
        boot();advance(10000);
        brewieStep[0]=0;currStep=0;brewing=true;brewiePause=false;brewieStepRequestFlag=false;
        Brewie_BeginRoute();pendingMashPump=0;pendingBoilPump=120;pendingBoilTemperature=100;
        setValve(VALVE_BOIL_IN,VALVE_OPEN);Brewie_ActivateRoute();advance(delay);
        check(valveRoutePending,"DEF-007 pending route precondition");
        command("P115");
        check(!valveRoutePending&&!b.speed&&!m.speed,"DEF-007 immediate cancellation");
        for(int i=0;i<100;i++){advance(100);check(!valveRoutePending&&!b.speed&&!m.speed,"DEF-007 sustained cancellation");}
        check(valveState[VALVE_BOIL_IN]==VALVE_CLOSE_ANGLE,"DEF-007 manual target retained");
        stop();
    }
    std::cout<<"PASS RB-FW-018 all six independent defect regressions\n";
#else
    std::cout<<"RB-FW-018 defect suite requires real-valve mode\n";
#endif
}
int main(int argc,char** argv){
    check(argc>=2,"scenario argument");std::string mode=argv[1];
    if(mode=="rb018-defects"){rb018Defects();return 0;}
    if(mode=="full")fullCycle();
    else if(mode=="transition"){check(argc==4,"transition args");transitionCase(std::atoi(argv[2]),std::atoi(argv[3])!=0);}
    else if(mode=="fault"){check(argc==3,"fault args");faultCase(std::atoi(argv[2]));}
#ifdef RB_REAL_PUMP
    else if(mode=="terminal"){check(argc==4,"terminal args");terminalPumpOut(std::atoi(argv[2]),std::atoi(argv[3]));}
    else if(mode=="stale"){check(argc==4,"stale args");stalePumpOut(std::atoi(argv[2]),std::atoi(argv[3]));}
    else if(mode=="manual-drain-wait"){check(argc==3,"wait args");manualDrainWait(std::atoi(argv[2]));}
    else if(mode=="zero-tach"){check(argc==3,"zero tach args");zeroTachSparge(std::atoi(argv[2]));}
#endif
#ifdef RB_REAL_VALVE
    else if(mode=="serial"){check(argc==3,"serial case name");serialCase(argv[2]);}
    else if(mode=="valve-driver")valveDriverCase();
    else if(mode=="valve-low-current"){check(argc==3,"valve mode");valveLowCurrent(std::atoi(argv[2]));}
    else if(mode=="valve-ambiguous")valveAmbiguousCurrent();
    else if(mode=="valve-manual")valveManualFault();
    else if(mode=="valve-sparge"){check(argc==3,"sparge direction");valveSpargeFault(std::atoi(argv[2]));}
    else if(mode=="valve-pumpout"){check(argc==3,"pump side");valvePumpOutFault(std::atoi(argv[2]));}
    else if(mode=="valve-fill")valveFillFault();
    else if(mode=="valve-timer")overdueTimer();
    else if(mode=="valve-ack")valveAckDelay();
#endif
    else if(mode=="heater")heaterFault();
    else if(mode=="manual-heater")manualThermalFault();
    else if(mode=="fill")fillInterrupt();
    else if(mode=="retry-recipe"){check(argc==3,"retry args");retryRecipe(std::atoi(argv[2]));}
    else if(mode=="retry-next"){check(argc==3,"retry args");retryNext(std::atoi(argv[2]));}
    else if(mode=="retry-stop")retryStop();
    else if(mode=="retry-identity")retryIdentity();
#ifdef RB_REAL_VALVE
    else if(mode=="retry-queued")retryQueued();
#endif
    else if(mode=="recorded"||mode=="recorded-retry"){check(argc==3,"recorded args");recordedRecipe(argv[2],mode=="recorded-retry");}
    else if(mode=="boundary"){check(argc==3,"boundary mode");boundaryFault(std::atoi(argv[2]));}
    else check(false,"unknown mode");
#ifdef RB_REAL_VALVE
    check(!pumpOutPinchesWhileActive,"intentional pump-out pinch occurs only after stopping pump");
    check(!m.wraps&&!b.wraps,"widened tach counters do not wrap in modeled intervals");
    uint32_t maxGap=0;
    for(size_t i=1;i<statusTimes.size();i++)maxGap=std::max(maxGap,statusTimes[i]-statusTimes[i-1]);
    std::cout<<"VALVE_TIMING mode="<<mode<<" moves="<<moves<<" movement_ms="<<movementMs
             <<" active_moves="<<activeValveMoves<<" active_ms="<<activeValveMs<<" pinch_while_active="<<pumpOutPinchesWhileActive
             <<" max_status_gap_ms="<<maxGap<<" tach_wraps="<<(m.wraps+b.wraps)<<std::endl;
#endif
    if(const char* path=std::getenv("RB_SIM_TRACE")){
        // Flush remaining diagnostic queue via the real periodic status writer.
        advance(8000);
        std::ofstream out(path,std::ios::binary);out.write(Serial.tx.data(),Serial.tx.size());
        check(bool(out),"write local synthetic trace");
    }
    return 0;
}
