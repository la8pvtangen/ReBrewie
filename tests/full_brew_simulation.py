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
args=parser.parse_args()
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
    exe=p/"sim"
    subprocess.run(["g++","-std=c++17","-O1","-g","-Wno-write-strings",
                    *(["-fsanitize=address,undefined","-fno-omit-frame-pointer","-no-pie"] if args.sanitize else []),
                    "-I"+str(p),"-IReBrewie","tests/full_brew_simulator.cpp","-o",str(exe)],check=True)
    trace=p/"full.trace"
    subprocess.run([str(exe),"full"],check=True,env={**os.environ,"RB_SIM_TRACE":str(trace)})
    timeline,counters,warnings=decode(trace.read_text(errors="replace").splitlines())
    assert counters["STEP_ACCEPT"]==11 and counters["STEP_COMPLETE"]>=10, counters
    assert counters["TRANSFER_STOP"]>=1 and counters["SPARGE_STATE"]>=1 and counters["FILL_STATE"]>=1
    assert not warnings, warnings
    print(f"PASS full cycle RB1 trace: {len(timeline)} decoded records, no sequence gaps or drops",flush=True)
    for state in (3,5,7):
        for manual in (0,1):
            subprocess.run([str(exe),"transition",str(state),str(manual)],check=True)
    for state in (3,5):
        subprocess.run([str(exe),"fault",str(state)],check=True)
    subprocess.run([str(exe),"heater"],check=True)
    subprocess.run([str(exe),"manual-heater"],check=True)
    subprocess.run([str(exe),"fill"],check=True)
    for mode in (0,1,2):
        subprocess.run([str(exe),"boundary",str(mode)],check=True)
    for history in args.history:
        rows=re.findall(r'\| serial \| debug \| write data: "(P103 [^"\r\n]+)"',history.read_text(errors="replace"))
        assert rows,history
        recorded=p/"commands.txt";recorded.write_text("\n".join(rows)+"\n")
        print(history.name,flush=True)
        subprocess.run([str(exe),"recorded",str(recorded)],check=True)
