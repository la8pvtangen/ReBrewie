"""RB-FW-019 independent probes: actual scheduler, valve and pump code, no hardware."""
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
parser.add_argument("--sanitize",action="store_true")
parser.add_argument("--real-pump",action="store_true",help="link production Pump.cpp to the same scheduler harness")

parser.add_argument("--real-valve",action="store_true",help="also compile production Valves.cpp and model blocking servo time")
parser.add_argument("--case", action="append", default=[])
args=parser.parse_args()
args.real_valve=True
args.sanitize=True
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
# logic. Physical inputs and register I/O are mocked; shutdown logic is real.
parts=[
    section("// Global Configurations","// One Wire Temperature Sensors"),
    section("// Sensor Variables","void setup() {"),
    section("void loop() {","void Process_Temperature() {"),
    section("void Run_Sparge() {","void Initialize_2560() {"),
    section("void Close_All_Valves() {","void Power_On() {"),
    section("void Power_Off() {","void Brewie_Pause() {"),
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
                    "-I"+str(p),"-IReBrewie","tests/rb019_probe.cpp","-DRB019_PASSIVE",
                    *(["-DRB_REAL_PUMP","ReBrewie/Pump.cpp"] if args.real_pump else []),
                    *(["-DRB_REAL_VALVE"] if args.real_valve else []),
                    "-o",str(exe)],check=True)

    cases=[(name,str(t)) for name in ("pause","thermal","next","pump-stop","manual-close","inlet-pending","manual-start") for t in (0,100,650,790)]
    cases += [(name,"0") for name in ("active-close","active-stop","buffered-stop","reset-close","queue","queue-edge","power-off","power-off-fault","sparge-natural","sparge-boil-fault","sparge-mash-fault","fill-closure","valve-fault","stop-with-fault","fault-idle","manual-resume","manual-next","cool-pending","invalid-valve","invalid-angle")]
    failed=[]
    for name,timing in cases:
        if args.case and name not in args.case:continue
        r=subprocess.run([str(exe),name,timing],text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
        print(("FAIL" if r.returncode else "PASS"), name, timing, r.stdout.strip(),flush=True)
        if r.returncode:failed.append((name,timing))
    print("FAILED:",failed,flush=True)
    sys.exit(bool(failed))
