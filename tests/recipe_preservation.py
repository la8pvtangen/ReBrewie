import pathlib,re,subprocess,tempfile
s=pathlib.Path("ReBrewie/ReBrewie.ino").read_text()
p=s[s.index("void Process_Step() {"):s.index("bool Step_Complete() {")]
fields=sorted(set(re.findall(r"brewieStep\[(STEP_[A-Z_0-9]+)\]",p)))
valves=sorted(set(re.findall(r"setValve\((VALVE_[A-Z_0-9]+),",p)))
prefix=r'''
#include <cstdint>
#include <cassert>
#include <cstdio>
#include "rb_test_support.h"
uint16_t valveFaultLatch=0;
uint8_t thermalFaultLatch=0,processFaultLatch=0;
bool spargeFlowFault=false;
bool valveRoutePending=false;
uint16_t routeIdentity=0;
void Brewie_BeginRoute(){}
int16_t brewieStep[32];
bool spargeOverride=false,brewieWaterFill=false,stepActive=false;
int currStep=0,spargePumpSpeed=0;
enum {INLET_1,INLET_2,LOW=0,HIGH=1};
void digitalWrite(int,int){}
struct Pump {int speed=0;void setPumpSpeed(int v){speed=v;}void setPumpOut(){}} m,b;
Pump *mashPump=&m,*boilPump=&b;
struct Brewie {void SetHeating(){} void SetCooling(){} void setTemperatures(float,float){}} br;
Brewie *brewie=&br;
int valve[16];
void setValve(int i,int v){valve[i]=v;}
int16_t pendingMashPump=0,pendingBoilPump=0,pendingPumpOutMode=0;
float pendingMashTemperature=0,pendingBoilTemperature=0;
uint8_t pendingSecondary=0,pendingWaterInlet=0,pendingWater=0;
bool pendingSpargeOverride=false,pendingWaterFill=false;
bool Valve_Movement_Busy(){return false;}
void Brewie_ActivateRoute(){valveRoutePending=false;spargeOverride=pendingSpargeOverride;brewieWaterFill=pendingWaterFill;stepActive=true;mashPump->setPumpSpeed(pendingMashPump);boilPump->setPumpSpeed(pendingBoilPump);}
'''
prefix+="\nenum { UNUSED=0,"+",".join(fields)+"};\nenum {"+",".join(valves)+"};\n"
suffix=r'''
int main(){
 brewieStep[STEP_PRIMARY]=6;brewieStep[STEP_TIME]=60;
 brewieStep[STEP_SECONDARY]=2;
 brewieStep[STEP_MASH_PUMP]=100;brewieStep[STEP_BOIL_PUMP]=100;
 brewieStep[STEP_MASH_INLET]=1;brewieStep[STEP_BOIL_RETURN]=1;
 brewieStep[STEP_MASH_RETURN]=1;brewieStep[STEP_BOIL_INLET]=1;
 for(int i=0;i<2;i++){
  rbEvents.clear();spargeOverride=false;Process_Step();
  assert(rbHas(RB_RECIPE_PUMPS,100,100) && rbHas(RB_EFFECTIVE_PUMPS,0,0));
  assert(spargeOverride && spargePumpSpeed==100 && m.speed==0 && b.speed==0);
  assert(brewieStep[STEP_MASH_PUMP]==100 && brewieStep[STEP_BOIL_PUMP]==100);
  assert(brewieStep[STEP_MASH_INLET]==1 && brewieStep[STEP_BOIL_RETURN]==1 && brewieStep[STEP_MASH_RETURN]==1 && brewieStep[STEP_BOIL_INLET]==1);
  assert(!valve[VALVE_MASH_IN] && !valve[VALVE_BOIL_RET] && !valve[VALVE_MASH_RET] && !valve[VALVE_BOIL_IN]);
  printf("sparge initialization %d PASS\n",i);
 }
 spargeOverride=false;brewieStep[STEP_SECONDARY]=0;brewieStep[STEP_MASH_PUMP]=0;
 brewieStep[STEP_BOIL_PUMP]=120;brewieStep[STEP_MASH_INLET]=0;brewieStep[STEP_MASH_RETURN]=0;
 rbEvents.clear();Process_Step();
 assert(rbHas(RB_RECIPE_PUMPS,0,120) && rbHas(RB_EFFECTIVE_PUMPS,0,120));
 assert(!spargeOverride && m.speed==0 && b.speed==120 && !valve[VALVE_MASH_IN] && valve[VALVE_BOIL_IN]==1 && valve[VALVE_BOIL_RET]==1);
 puts("ordinary boil routing PASS");
}
'''
with tempfile.TemporaryDirectory() as d:
 f=pathlib.Path(d)/"test.cpp";f.write_text(prefix+p+suffix)
 exe=pathlib.Path(d)/"test"
 subprocess.run(["g++","-std=c++17","-Itests",str(f),"-o",str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
