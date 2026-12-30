"""Host-only characterization of real Pump.cpp, using synthetic input traces.

No physical pump, valve, heater, GPIO, or serial port is accessed.
Static-storage Pump objects intentionally start zero-initialized; this does
not validate the dynamic allocation and initialization used by the firmware.
"""
from pathlib import Path
import tempfile
import subprocess

with tempfile.TemporaryDirectory() as d:
    p=Path(d)
    (p/"Arduino.h").write_text("""
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <math.h>
#define HIGH 1
#define LOW 0
#define OUTPUT 1
extern uint8_t PORTH;
uint32_t millis();
void pinMode(uint8_t,uint8_t);
void digitalWrite(uint8_t,uint8_t);
""")
    (p/"SPI.h").write_text("""
#pragma once
#include <stdint.h>
#define MSBFIRST 1
#define SPI_MODE0 0
struct SPISettings { SPISettings(unsigned, unsigned, unsigned) {} };
struct MockSPI {
    void beginTransaction(SPISettings);
    uint8_t transfer(uint8_t);
    void endTransaction();
};
extern MockSPI SPI;
""")
    exe=p/"pump"
    subprocess.run(["g++","-std=c++17","-O1","-g","-fsanitize=undefined",
                    "-I"+str(p),"-IReBrewie","tests/pump_driver_simulator.cpp",
                    "ReBrewie/Pump.cpp","-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
