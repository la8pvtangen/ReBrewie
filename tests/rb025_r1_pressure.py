"""Production Pressure.cpp with deterministic mock AVR TWI registers; no I/O."""
import subprocess,tempfile,os
from pathlib import Path
with tempfile.TemporaryDirectory() as d:
 p=Path(d)
 (p/'Arduino.h').write_text(r'''
#pragma once
#include <stdint.h>
enum {TWINT=7,TWSTA=5,TWSTO=4,TWEN=2,TWEA=6};
uint32_t millis();void delay(unsigned long);
extern uint8_t TWDR,TWSR,TWBR;
struct Register {uint8_t v=0;operator uint8_t() const{return v;} Register& operator=(uint8_t);};
extern Register TWCR;
''')
 (p/'test.cpp').write_text(r'''
#include <Arduino.h>
#include "Pressure.h"
#include <cassert>
#include <cstdio>
uint8_t TWDR,TWSR,TWBR;Register TWCR;
static unsigned timeMs,phase;static int failPhase,timeoutPhase;static unsigned stops;
static uint8_t statuses[]={0x08,0x18,0x28,0x10,0x40,0x50,0x50,0x50,0x58};
static uint8_t data[]={0x12,0x34,0x56,0x78};
uint32_t millis(){return timeMs++;}void delay(unsigned long t){timeMs+=t;}
Register& Register::operator=(uint8_t cmd){
 v=cmd;
 if(!(cmd&(1<<TWINT)))return *this;
 if(cmd&(1<<TWSTO)){++stops;if(timeoutPhase!=9)v=0;return *this;}
 assert(phase<9);
 if(int(phase)==timeoutPhase)v&=~(1<<TWINT);
 TWSR=int(phase)==failPhase?0:statuses[phase];
 if(phase>=5)TWDR=data[phase-5];
 ++phase;return *this;
}
void probe(int bad,int timeout){
 phase=stops=timeMs=0;failPhase=bad;timeoutPhase=timeout;
 int16_t pressure=123;uint16_t temp=456;
 auto r=PressureReadAll(&pressure,&temp,25);
 assert(stops==1&&timeMs<250);
 if(bad<0&&timeout<0)assert(!r&&pressure==0x1234&&temp==0x5678);
 else assert(r&&pressure==123&&temp==456);
}
int main(){
 probe(-1,-1);
 for(int i=0;i<9;i++){probe(i,-1);probe(-1,i);}
 probe(-1,9);
 puts("PASS 20 production pressure transport probes: complete transaction, each bad status, each timeout, STOP timeout; outputs atomic");
}
''')
 exe=p/'test'
 subprocess.run(['g++','-std=c++17','-fsanitize=address,undefined','-no-pie','-I'+d,'-IReBrewie',str(p/'test.cpp'),'ReBrewie/Pressure.cpp','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True,env={**os.environ,"ASAN_OPTIONS":"detect_leaks=0:halt_on_error=1","UBSAN_OPTIONS":"halt_on_error=1"})
