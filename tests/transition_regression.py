import pathlib, subprocess, tempfile
s=pathlib.Path("ReBrewie/ReBrewie.ino").read_text()
manual=s.split("} else if (commandNum == 4) {     // Next step",1)[1].split("} else if (commandNum == 5)",1)[0]
auto=s[s.index("void Step_Change() {"):s.index("void Process_Step() {")]
prefix=r'''
#include <cstdint>
#include <cstdio>
#include "rb_test_support.h"
#include "RBRouteLifecycle.h"
uint16_t valveFaultLatch=0;
#include <cassert>
bool brewieStepRequestFlag=false,lastStep=false,requestNextStep=false,stepActive=true,brewieWaterFill=false,spargeOverride=true;
uint8_t thermalFaultLatch=0,processFaultLatch=0;
bool spargeFlowFault=false;
bool valveRoutePending=false,manualRouteHold=false;
bool Valve_Movement_Busy(){return false;}
uint16_t routeIdentity=0;
bool brewing=true,newStep=false,brewiePause=false,waterOverride=false;
int currStep=0;
int brewieStep[22],brewieStepBuffer[22],leftTime=0,stepTime=0;
enum {STEP_TIME=1,STEP_PRIMARY=2,INLET_1=0,INLET_2=1,LOW=0};
int inlet[2]={1,1};
void digitalWrite(int p,int v){inlet[p]=v;}
struct Pump {int speed=0;void setPumpSpeed(int v){speed=v;}} m,b;
Pump *mashPump=&m,*boilPump=&b;
void Brewie_CancelRoute(uint8_t){valveRoutePending=false;spargeOverride=false;brewieWaterFill=false;m.speed=b.speed=0;inlet[0]=inlet[1]=0;}
int calls=0, resets=0;
void Run_Sparge(){assert(!spargeOverride && !brewieWaterFill);resets++;}
void Fill_Boil_Tank(){assert(!spargeOverride && !brewieWaterFill);resets++;}
void Process_Step(){assert(resets==2);assert(!spargeOverride && !brewieWaterFill);assert(m.speed==0 && b.speed==0);calls++;b.speed=120;stepActive=true;}
'''
suffix=r'''
int main(){
 for(int scenario=0;scenario<6;scenario++){
  rbEvents.clear(); bool manual=scenario<3;
  spargeOverride=scenario%3!=2;brewieWaterFill=scenario%3==2;
  m.speed=scenario%3==0?100:0;b.speed=scenario%3==1?100:0;
  inlet[0]=inlet[1]=1;stepActive=true;newStep=false;calls=0;resets=0;
  if(manual){Next();assert(!stepActive && !spargeOverride && !brewieWaterFill);assert(!m.speed && !b.speed && !inlet[0] && !inlet[1]);Step_Change();assert(calls==0);}
  else stepActive=false;
  newStep=true;brewieStepBuffer[0]=7;Step_Change();
  assert(rbHas(RB_STEP_ACCEPT,7,0)); rbBefore(RB_TRANSFER_STOP,RB_STEP_ACCEPT);
  assert(calls==1 && b.speed==120 && !m.speed && !inlet[0] && !inlet[1]);
  printf("transition scenario %d PASS\n",scenario);
 }
 rbEvents.clear();spargeFlowFault=true;stepActive=false;newStep=true;calls=0;brewieStepBuffer[0]=7;Step_Change();assert(calls==0 && newStep && rbEvents.empty());puts("fault blocks buffered recipe PASS");
}
'''
with tempfile.TemporaryDirectory() as d:
 p=pathlib.Path(d)/"test.cpp";p.write_text(prefix+"\nvoid Next(){"+manual+"}\n"+auto+suffix)
 exe=pathlib.Path(d)/"test"
 subprocess.run(["g++","-std=c++17","-Itests","-IReBrewie",str(p),"-o",str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
