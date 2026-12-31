"""RB-FW-010: run actual firmware state-machine functions with host-only mocks."""
from pathlib import Path
import subprocess
import tempfile
import argparse
import os
import re
import sys

sys.path.insert(0,str(Path("tools").resolve()))
from rb_log_decode import decode
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument("--history",type=Path,action="append",default=[])
parser.add_argument("--sanitize",action="store_true")
parser.add_argument("--serial-qualification",action="store_true",help="run dedicated RB-FW-016 cases in fresh MCU processes")
parser.add_argument("--real-pump",action="store_true",help="link production Pump.cpp to the same scheduler harness")

parser.add_argument("--real-valve",action="store_true",help="also compile production Valves.cpp and model blocking servo time")
args=parser.parse_args()
if args.real_valve:
    args.real_pump=True
if args.sanitize:
    # LeakSanitizer cannot attach in some sandboxed executors. Address and
    # undefined-behavior checks remain enabled and terminate on errors.
    os.environ["ASAN_OPTIONS"]="detect_leaks=0:halt_on_error=1"
    os.environ["UBSAN_OPTIONS"]="halt_on_error=1"

source=Path("ReBrewie/ReBrewie.ino").read_text()
def section(start,end):
    a=source.index(start);b=source.index(end,a+len(start));return source[a:b]
# Extract complete functions in their source order. No replacement of control
# logic. Arduino/physical sensor, driver, and power functions are not executed.
parts=[
    section("// Global Configurations","// One Wire Temperature Sensors"),
    section("// Sensor Variables","void setup() {"),
    section("void loop() {","void Process_Temperature() {"),
    section("void Run_Sparge() {","void Initialize_2560() {"),
    section("void Close_All_Valves() {","void Power_On() {"),
    section("void Brewie_Pause() {","/*ISR(TIMER3_COMPA_vect)"),
]
with tempfile.TemporaryDirectory() as d:
    p=Path(d)
    (p/"firmware_extracted.inc").write_text("\n".join(parts))
    (p/"Arduino.h").write_text("#pragma once\n#include <cstdint>\n#include <cstdio>\n#define LOW 0\n#define HIGH 1\n#define A0 54\n")
    if args.real_pump:
        with (p/"Arduino.h").open("a") as f:
            f.write("#include <cmath>\n#define OUTPUT 1\nextern uint8_t PORTH;\nuint32_t millis();\nvoid pinMode(int,int);\nvoid digitalWrite(int,int);\n")
        (p/"SPI.h").write_text("""
#pragma once
#include <stdint.h>
#define MSBFIRST 1
#define SPI_MODE0 0
struct SPISettings { SPISettings(unsigned,unsigned,unsigned) {} };
struct MockSPI {
    void beginTransaction(SPISettings);
    uint8_t transfer(uint8_t);
    void endTransaction();
};
extern MockSPI SPI;
""")
    if args.real_valve:
        with (p/"Arduino.h").open("a") as f:
            f.write("#define A12 66\n")
    exe=p/"sim"
    subprocess.run(["g++","-std=c++17","-O1","-g","-Wno-write-strings",
                    *(["-fsanitize=address,undefined","-fno-omit-frame-pointer","-no-pie"] if args.sanitize else []),
                    "-I"+str(p),"-IReBrewie","tests/full_brew_simulator.cpp",
                    *(["-DRB_REAL_PUMP","ReBrewie/Pump.cpp"] if args.real_pump else []),
                    *(["-DRB_REAL_VALVE"] if args.real_valve else []),
                    "-o",str(exe)],check=True)
    if args.serial_qualification:
        import json
        cases = ['syntax','recipe','negative','partial','framing','budget','status',
                 'legacy-status','short-write','notification','float','wrap-retry','check-byte',
                 'finite-valve','finite-valve-overflow','fuzz']
        output=Path(os.environ.get('RB_SERIAL_RESULTS','.dev/serial-qualification'))
        output.mkdir(parents=True,exist_ok=True)
        results=[]
        blockers = set()  # RB-FW-019: independently verified payload CRC; enforce rejection
        for name in cases:
            result=subprocess.run([str(exe),'serial',name],text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
            (output/(name+'.log')).write_text(result.stdout)
            status='FAIL' if result.returncode else ('BLOCKER' if name in blockers else 'PASS')
            results.append({'case':name,'status':status,'exit_code':result.returncode})
            print(status+' serial '+name,flush=True)
            if result.returncode:print(result.stdout[-3000:],flush=True)
        (output/'results.json').write_text(json.dumps(results,indent=2)+'\n')
        sys.exit(1 if any(x['exit_code'] for x in results) else 0)
    trace=p/"full.trace"
    subprocess.run([str(exe),"full"],check=True,env={**os.environ,"RB_SIM_TRACE":str(trace)})
    timeline,counters,warnings=decode(trace.read_text(errors="replace").splitlines())
    assert counters["STEP_ACCEPT"]==11 and counters["STEP_COMPLETE"]>=10, counters
    assert counters["TRANSFER_STOP"]>=1 and counters["SPARGE_STATE"]>=1 and counters["FILL_STATE"]>=1
    assert counters["PUMP_MODE"]==11, counters
    if args.real_pump:
        assert counters["PUMP_DRY"]==2, counters
    assert not warnings, warnings
    print(f"PASS full cycle RB1 trace: {len(timeline)} decoded records, no sequence gaps or drops",flush=True)
    for state in (3,5,7):
        for manual in (0,1):
            subprocess.run([str(exe),"transition",str(state),str(manual)],check=True)
    for state in (3,5):
        if (args.real_valve or args.real_pump) and state==5:
            continue
        subprocess.run([str(exe),"fault",str(state)],check=True)
    subprocess.run([str(exe),"heater"],check=True)
    subprocess.run([str(exe),"manual-heater"],check=True)
    subprocess.run([str(exe),"fill"],check=True)
    for mode in (0,1,2):
        subprocess.run([str(exe),"boundary",str(mode)],check=True)
    if args.real_pump:
        for channel in (0,1):
            for successor in (0,1):
                subprocess.run([str(exe),"terminal",str(channel),str(successor)],check=True)
            for phase in (0,1,2):
                subprocess.run([str(exe),"stale",str(channel),str(phase)],check=True)
            subprocess.run([str(exe),"manual-drain-wait",str(channel)],check=True)
        if not args.real_valve:
            for state in (3,5):
                if args.real_pump and state==5:
                    continue
                subprocess.run([str(exe),"zero-tach",str(state)],check=True)
    if args.real_valve:
        subprocess.run([str(exe),"valve-driver"],check=True)
        for mode in (0,1,2):
            subprocess.run([str(exe),"valve-low-current",str(mode)],check=True)
        for side in (0,1):
            subprocess.run([str(exe),"valve-sparge",str(side)],check=True)
            subprocess.run([str(exe),"valve-pumpout",str(side)],check=True)
        for mode in ("valve-ambiguous","valve-manual","valve-fill"):
            subprocess.run([str(exe),mode],check=True)
        subprocess.run([str(exe),"rb018-defects"],check=True)
    for x in (0,1):
        subprocess.run([str(exe),"retry-recipe",str(x)],check=True)
    for x in (3,5,7):
        subprocess.run([str(exe),"retry-next",str(x)],check=True)
    subprocess.run([str(exe),"retry-stop"],check=True)
    subprocess.run([str(exe),"retry-identity"],check=True)
    if args.real_valve:
        subprocess.run([str(exe),"retry-queued"],check=True)
    for history in args.history:
        rows=re.findall(r'\| serial \| debug \| write data: "(P103 [^"\r\n]+)"',history.read_text(errors="replace"))
        assert rows,history
        recorded=p/"commands.txt";recorded.write_text("\n".join(rows)+"\n")
        print(history.name,flush=True)
        subprocess.run([str(exe),"recorded",str(recorded)],check=True)
        subprocess.run([str(exe),"recorded-retry",str(recorded)],check=True)
