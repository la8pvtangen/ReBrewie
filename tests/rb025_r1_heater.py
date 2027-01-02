"""Verbatim production heater permission and output decisions, mocked SSR."""
from pathlib import Path
import tempfile,subprocess
s=Path("ReBrewie/Brewie.cpp").read_text()
def extract(start,end):
 a=s.index(start);return s[a:s.index(end,a+len(start))]
source=r'''
#include <cassert>
#include <cstdio>
struct Heater {bool on=false;void turnOn(){on=true;}void turnOff(){on=false;}};
struct Brewie{
 Heater b,m;Heater* BoilHeater=&b,*MashHeater=&m;
 bool _boilHeatSet=true,_boilCooling=false,_boilLevelPermit=false,
 _boilHeaterEnable=true,_mashHeatSet=false,_mashHeaterEnable=false;
 int _boilHeaterControl=10;
 bool BoilHeatRequested();
 void SetBoilLevelPermit(bool);
 void Temperature_Control();
};
void Brewie::Temperature_Control(){
'''
source+=extract("  // Turn on heaters if permitted","void Brewie::Control_Calculation()")
source+=extract("bool Brewie::BoilHeatRequested()","bool Brewie::MashTempReached()")
source+=r'''
int main(){
 Brewie c;
 c.Temperature_Control();assert(!c.b.on&&c.BoilHeatRequested());
 c.SetBoilLevelPermit(true);c.Temperature_Control();assert(c.b.on);
 c.SetBoilLevelPermit(false);assert(!c.b.on&&!c._boilHeaterEnable&&!c._boilHeaterControl);
 c.SetBoilLevelPermit(true);c.Temperature_Control();assert(!c.b.on);
 c._boilHeaterEnable=true;c.Temperature_Control();assert(c.b.on);
 c._boilCooling=true;c.Temperature_Control();assert(!c.b.on&&!c.BoilHeatRequested());
 c._boilCooling=false;c._mashHeaterEnable=true;c.Temperature_Control();assert(!c.b.on);
 puts("PASS actual production heater output gate, immediate inhibit, no restart before control calculation, cooling and mash exclusion");
}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d)/'test.cpp';p.write_text(source)
 exe=Path(d)/'test';subprocess.run(['g++','-std=c++17',str(p),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
