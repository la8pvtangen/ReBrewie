"""Offline host test: extract actual Run_Sparge, compile with mocked actuators."""
import pathlib, subprocess, tempfile
source = pathlib.Path("ReBrewie/ReBrewie.ino").read_text()
start = source.index("void Run_Sparge() {")
end = source.index("// Automatic water fill:", start)
routine = source[start:end]
prefix = r'''
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cmath>
using namespace std;
uint32_t clock_ms=0;
uint32_t millis(){return clock_ms;}
bool spargeOverride=true, brewiePause=false;
uint16_t massSensor=1000;
float toLiter=100;
uint8_t spargePumpSpeed=100;
struct Pump {
 int speed=0; uint16_t flow=0;
 void pumpFlowReset(){flow=0;}
 void setPumpSpeed(int v){speed=v;}
 uint16_t pumpFlow(){return flow;}
 float flowTotal(){return flow;}
 void setFlowScale(float v){if(!isfinite(v)) abort();}
};
Pump m,b; Pump *mashPump=&m,*boilPump=&b;
enum {VALVE_BOIL_RET,VALVE_MASH_IN,VALVE_MASH_RET,VALVE_BOIL_IN,VALVE_CLOSE,VALVE_OPEN};
void setValve(int,int){}
bool AddNotification(const char*){return true;}
void Brewie_Pause(){brewiePause=true;m.speed=b.speed=0;}
struct SerialMock {template<class T> void print(T){} template<class T> void println(T){} } Serial;
'''
suffix = r'''
int main(){
 Run_Sparge(); clock_ms=4001; Run_Sparge(); Run_Sparge();
 if(m.speed==0) return 2;
 clock_ms+=60001; Run_Sparge(); Run_Sparge();
 printf("timeout mash=%d boil=%d pause=%d\n",m.speed,b.speed,brewiePause);
 return (m.speed==0 && b.speed==0 && brewiePause)?0:1;
}
'''
with tempfile.TemporaryDirectory() as d:
 p=pathlib.Path(d)/"test.cpp"
 p.write_text(prefix+routine+suffix)
 exe=pathlib.Path(d)/"test"
 subprocess.run(["g++","-std=c++17",str(p),"-o",str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
