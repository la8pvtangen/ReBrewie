"""Extract the production direct-off helper and both entry guards; use fake
heater drivers. This verifies commands, not physical SSR or contact state."""
from pathlib import Path
import tempfile
import subprocess
s = Path("ReBrewie/Brewie.cpp").read_text()
def extract(start, end):
    return s[s.index(start):s.index(end, s.index(start) + len(start))]
helper = extract("void Brewie::StopOutputsForValveFault()", "void Brewie::setTemperatures")
set_guard = extract("void Brewie::setTemperatures(", "  _boilTempReached = false;")
control_guard = extract("void Brewie::Temperature_Control()", "  // Process temperature control")
prefix = r'''
#include <cassert>
#include <cstdint>
#include <cstdio>
uint16_t valveFaultLatch=1;
constexpr int INLET_2=2, LOW=0;
int inlet=1;
void digitalWrite(int pin,int value){assert(pin==INLET_2);inlet=value;}
struct Heater {bool on=true;unsigned stops=0;void turnOff(){on=false;++stops;}};
struct Brewie {
 Heater mash,boil; Heater *MashHeater=&mash,*BoilHeater=&boil;
 float _mashSetTemp=70,_boilSetTemp=100;
 bool _mashHeatSet=true,_boilHeatSet=true,_boilCooling=true,
 _mashHeaterEnable=true,_boilHeaterEnable=true,_boilCoolingEnable=true,
 _mashError=true,_boilError=true;
 unsigned _mashHeaterControl=30,_boilHeaterControl=40,_boilCoolingControl=50;
 void StopOutputsForValveFault();
 void setTemperatures(float,float);
 void Temperature_Control();
 void verify() {
  assert(!_mashSetTemp && !_boilSetTemp);
  assert(!_mashHeatSet && !_boilHeatSet && !_boilCooling);
  assert(!_mashHeaterEnable && !_boilHeaterEnable && !_boilCoolingEnable);
  assert(!_mashHeaterControl && !_boilHeaterControl && !_boilCoolingControl);
  assert(!mash.on && !boil.on && !inlet && _mashError && _boilError);
 }
};
'''
suffix = r'''
int main(){
 Brewie direct; direct.StopOutputsForValveFault();direct.verify();
 assert(direct.mash.stops==1 && direct.boil.stops==1);
 Brewie set;inlet=1;set.setTemperatures(80,100);set.verify();
 Brewie periodic;inlet=1;periodic.Temperature_Control();periodic.verify();
 puts("PASS production heater stop helper and guards (mock output drivers)");
}
'''
# Marker assertions ensure the latched branches return before ordinary control.
with tempfile.TemporaryDirectory() as d:
    p=Path(d)/"test.cpp"
    p.write_text(prefix+helper+set_guard+'assert(false); }\n'+control_guard+'assert(false); }\n'+suffix)
    exe=Path(d)/"test"
    subprocess.run(["g++","-std=c++17",str(p),"-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
