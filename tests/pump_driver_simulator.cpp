#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>
#include "Pump.h"
#include "Valves.h"

uint8_t PORTH=0;
static uint32_t now=0;
static unsigned speed[2]={}, spiBytes=0;
static uint16_t spiWord=0;
uint8_t valveState[10]={};
bool Valve_Movement_Busy(){return false;}
uint16_t valveFaultLatch=0;
uint8_t gpio[128]={};
std::vector<std::pair<uint8_t,uint8_t>> valveRequests;
MockSPI SPI;
uint32_t millis(){return now;}
void pinMode(uint8_t,uint8_t){}
void digitalWrite(uint8_t pin,uint8_t value){assert(pin<128);gpio[pin]=value;}
bool setValve(uint8_t valve,uint8_t value){
    assert(valve<10);valveState[valve]=value;valveRequests.emplace_back(valve,value);return true;
}
void MockSPI::beginTransaction(SPISettings){spiWord=0;spiBytes=0;}
uint8_t MockSPI::transfer(uint8_t n){assert(gpio[SPEED_CTRL_CS]==LOW);spiWord=(spiWord<<8)|n;spiBytes++;return 0;}
void MockSPI::endTransaction(){assert(spiBytes==2 && gpio[SPEED_CTRL_CS]==HIGH);speed[(spiWord>>15)&1]=(spiWord>>4)&255;}
// Static zero-initialization is deliberate; not a heap-initialization test.
static Pump mash(MASH_PUMP,false),boil(BOIL_PUMP,true);
static volatile uint16_t mashTicks=0,boilTicks=0;
void tick(Pump& pump,volatile uint16_t& ticks,uint16_t tach,float current){
    now+=1000;ticks=tach;pump.Pump_Speed_Control(current);
}
int main(){
    mash.pumpTicks=&mashTicks;boil.pumpTicks=&boilTicks;
    mash.setPumpSpeed(0);boil.setPumpSpeed(0);
    mash.setPumpSpeed(255);boil.setPumpSpeed(95);
    assert(speed[0]==220 && speed[1]==95);
    mash.setPumpSpeed(0);assert(speed[0]==0&&speed[1]==95&&!mash.isRunning());
    std::cout<<"PASS independent DAC channels, command clamp, stop\n";
    boil.setPumpSpeed(100);boil.pumpFlowReset();
    for(int i=0;i<10;i++)tick(boil,boilTicks,70,100);
    assert(boil.pumpFlow()==700 && boil.flowTotal()>0 && std::isfinite(boil.flowTotal()));
    assert(boil.pumpTach()==70 && !boil.pumpIsDry());
    for(int i=0;i<10;i++)tick(boil,boilTicks,0,100);
    assert(boil.pumpIsClogged());
    std::cout<<"PASS flow accumulation and tachometer clog indication\n";
    // Delayed status: 125 pulses/s for four seconds, formerly truncated at 255.
    boil.setPumpSpeed(100);boil.pumpFlowReset();
    now+=4000;boilTicks=500;boil.Pump_Speed_Control(100);
    assert(boil.pumpFlow()==500&&boil.pumpTach()==125&&boilTicks==0);
    // Same-millisecond call must not discard a pulse or divide by zero.
    boilTicks=1;boil.Pump_Speed_Control(100);assert(boilTicks==1&&boil.pumpFlow()==500);
    tick(boil,boilTicks,126,100);assert(boil.pumpFlow()==626);
    std::cout<<"PASS widened tach sample preserves 500 delayed pulses and zero-elapsed input\n";
    boil.setPumpSpeed(0);boil.setPumpSpeed(100);
    bool dryStop=false,retry=false;
    for(int i=0;i<40;i++){
        tick(boil,boilTicks,0,0);
        if(!speed[1])dryStop=true;
        if(dryStop && speed[1])retry=true;
    }
    assert(dryStop&&retry);
    boil.setPumpSpeed(0);
    for(int i=0;i<25;i++)tick(boil,boilTicks,0,0);
    assert(!speed[1]&&!boil.isRunning());
    std::cout<<"PASS dry-run retry characterized; explicit stop prevents subsequent retries\n";
    // Existing pump-out algorithm can modify both pumps' shared return valves.
    boil.setPumpSpeed(120);boil.setPumpOut();
    bool pinched=false,terminal=false;
    for(int i=0;i<60;i++){
        tick(boil,boilTicks,0,0);
        if(valveState[VALVE_BOIL_RET]==VALVE_PINCH_ANGLE && valveState[VALVE_MASH_RET]==VALVE_PINCH_ANGLE)pinched=true;
        if(pinched && boil.pumpIsDry() && valveState[VALVE_BOIL_RET]==VALVE_CLOSE && valveState[VALVE_MASH_RET]==VALVE_CLOSE){
            terminal=true;
            assert(!speed[1]&&!boil.isRunning());
            std::cout<<"OBSERVATION pump-out terminal dry flag: DAC remains "<<(speed[1]?"nonzero":"zero")<<"; running="<<boil.isRunning()<<"\n";
            break;
        }
    }
    assert(pinched&&terminal);
    for(int i=0;i<25;i++)tick(boil,boilTicks,0,0);
    assert(!speed[1]&&!boil.isRunning()&&boil.pumpIsDry());
    // An ordinary speed command after an armed pump-out cancels the mode.
    boil.setPumpSpeed(120);boil.setPumpOut();
    boil.setPumpSpeed(100);
    const auto at=valveRequests.size();
    for(int i=0;i<40;i++)tick(boil,boilTicks,70,0);
    assert(valveRequests.size()==at);
    std::cout<<"PASS terminal latch stays stopped and ordinary command cancels pump-out routing\n";
    boil.setPumpSpeed(0);
    assert(!speed[1]&&!boil.isRunning());
    std::cout<<"PASS pump-out shared return routing observed; explicit stop verified\n";
}
