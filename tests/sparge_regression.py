"""Offline host test: extract actual Run_Sparge, compile with mocked actuators."""
import pathlib, subprocess, tempfile
source = pathlib.Path("ReBrewie/ReBrewie.ino").read_text()
start = source.index("void Run_Sparge() {")
end = source.index("// Automatic water fill:", start)
routine = source[start:end]
prefix = r'''
#include <cstdint>
#include <cstdio>
#include "rb_test_support.h"
uint16_t valveFaultLatch=0;
#include <cstdlib>
#include <cmath>
using namespace std;
uint32_t clock_ms=0;
uint32_t millis(){return clock_ms;}
bool spargeOverride=true, brewiePause=false, spargeFlowFault=false;
bool Valve_Movement_Busy(){return false;}
uint16_t massSensor=1000;
float toLiter=100;
uint8_t spargePumpSpeed=100;
struct Pump {
 int speed=0; uint16_t flow=0; int calibrations=0; float total=0;
 void pumpFlowReset(){flow=0;}
 bool isRunning(){return speed!=0;}
 void setPumpSpeed(int v){speed=v;}
 uint16_t pumpFlow(){return flow;}
 float flowTotal(){return total;}
 void setFlowScale(float v){if(!isfinite(v) || v<=0) abort(); calibrations++;}
};
Pump m,b; Pump *mashPump=&m,*boilPump=&b;
enum {VALVE_BOIL_RET,VALVE_MASH_IN,VALVE_MASH_RET,VALVE_BOIL_IN,VALVE_CLOSE,VALVE_OPEN};
void setValve(int,int){}
bool AddNotification(const char*){return true;}
void Brewie_Pause(){brewiePause=true;m.speed=b.speed=0;}
struct SerialMock {template<class T> void print(T){} template<class T> void println(T){} } Serial;
'''
suffix = r'''
int main(int argc,char** argv){
 int scenario=atoi(argv[1]);
 Run_Sparge(); clock_ms=4001; Run_Sparge(); Run_Sparge();
 if(m.speed==0) return 2;
 assert(rbHas(RB_SPARGE_STATE,2,3));
 if(scenario==0){
   clock_ms+=60001; Run_Sparge(); Run_Sparge();
 }else{
   m.flow=2001; m.total=scenario==3?2001:0;
   Run_Sparge(); clock_ms+=4001; massSensor=1200; Run_Sparge();
   if(m.speed!=0 || b.speed==0) return 3;
   if(scenario==1){clock_ms+=60001; Run_Sparge(); Run_Sparge();}
   else{
     b.flow=2001; b.total=scenario==3?2001:0;
     Run_Sparge(); Run_Sparge(); clock_ms+=4001; Run_Sparge();
     clock_ms+=15001; Run_Sparge(); Run_Sparge();
     printf("calibration scenario=%d mash=%d boil=%d pause=%d\\n",scenario,m.calibrations,b.calibrations,brewiePause);
     assert(rbHas(RB_CALIBRATION,0,scenario==3) && rbHas(RB_CALIBRATION,1,scenario==3));
     return (!brewiePause && !spargeFlowFault && m.calibrations==(scenario==3) && b.calibrations==(scenario==3))?0:4;
   }
 }
 printf("timeout scenario=%d mash=%d boil=%d pause=%d\\n",scenario,m.speed,b.speed,brewiePause);
 assert(rbHas(RB_SPARGE_TIMEOUT,scenario==0?3:5,1));
 return (m.speed==0 && b.speed==0 && brewiePause && spargeFlowFault)?0:1;
}
'''
with tempfile.TemporaryDirectory() as d:
 p=pathlib.Path(d)/"test.cpp"
 p.write_text(prefix+routine+suffix)
 exe=pathlib.Path(d)/"test"
 subprocess.run(["g++","-std=c++17","-Itests",str(p),"-o",str(exe)],check=True)
 for scenario in range(4):
  subprocess.run([str(exe),str(scenario)],check=True)
