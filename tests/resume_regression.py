import pathlib,subprocess,tempfile
s=pathlib.Path("ReBrewie/ReBrewie.ino").read_text()
start=s.split("if (commandNum == 0) {            // Start",1)[1].split("} else if (commandNum == 1) {     // Pause",1)[0]
resume=s.split("} else if (commandNum == 2) {     // Continue",1)[1].split("} else if (commandNum == 4) {     // Next step",1)[0]
prefix=r'''
#include <cassert>
#include <cstdio>
#include "rb_test_support.h"
uint16_t valveFaultLatch=0;
uint8_t thermalFaultLatch=0,processFaultLatch=0;
bool manualRouteHold=false,spargeFlowFault=false,brewing=false,brewiePause=true,safetyShutdown=false,errorNotification=false,waterOverride=false,brewieStepRequestFlag=false;
const uint8_t mcuVersion=7;
int totalTime=0,acMeasure=0,processed=0,started=0,pauses=0,notifications=0;
enum {VENT_FAN,POWER_FAN,HIGH};
void digitalWrite(int,int){}
void EnableNotifications(bool v){notifications=v?1:-1;}
void Process_Step(){processed++;}
void Brewie_Pause(){pauses++;brewing=false;brewiePause=true;}
struct B {void Start(){started++;}} b;
B *brewie=&b;
struct S {void println(const char*){}} Serial;
'''
suffix=r'''
int main(){
 spargeFlowFault=true;Resume();assert(pauses==1 && !brewing && brewiePause && !processed && !notifications);
 assert(rbHas(RB_RESUME,0,1)); puts("fault blocks Continue PASS");
 Start();assert(pauses==2 && !brewing && !started && !notifications);
 assert(rbHas(RB_START,0,1)); puts("fault blocks Start PASS");
 spargeFlowFault=false;Resume();assert(brewing && !brewiePause && processed==1 && notifications==1);
 assert(rbHas(RB_RESUME,1,0)); puts("normal Continue PASS");
}
'''
with tempfile.TemporaryDirectory() as d:
 p=pathlib.Path(d)/"test.cpp";p.write_text(prefix+"\nvoid Start(){"+start+"}\nvoid Resume(){"+resume+"}\n"+suffix)
 exe=pathlib.Path(d)/"test"
 subprocess.run(["g++","-std=c++17","-Itests",str(p),"-o",str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
