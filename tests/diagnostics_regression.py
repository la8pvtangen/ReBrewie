"""Compile the actual bounded logger, exercise UART backpressure, decode its output."""
import pathlib,subprocess,tempfile,sys
sys.path.insert(0,str(pathlib.Path("tools").resolve()))
from rb_log_decode import decode
src=r'''
#include "RabalderDiagnostics.h"
#include <cassert>
#include <string>
#include <iostream>
struct Port {
  int space=0;
  std::string bytes;
  int availableForWrite(){return space;}
  size_t write(const uint8_t* p,size_t n) {
    assert(n==52 && int(n)<=space);
    space-=n; bytes.append(reinterpret_cast<const char*>(p),n);
    return n;
  }
};
int main(){
  RBDiagnostics log; Port port;
  log.log(0,-1,RB_IDENTITY,8,7,0xABCD,0x1234);
  log.log(1,7,RB_CALIBRATION,1,0,uint16_t(-42));
  // No normal status means no diagnostic traffic.
  port.space=63; log.drain(port,2,7); assert(port.bytes.empty());
  const char status[]="0\t1\tV7\r\n";
  auto mark=[&](uint32_t ms){log.noteStatus(status,sizeof(status)-1,sizeof(status)-1,ms);};
  mark(2);
  port.space=0; log.drain(port,2,7);
  assert(port.bytes.empty());
  port.space=51; log.drain(port,2,7); assert(port.bytes.empty());
  port.space=63; log.drain(port,2,7); assert(port.bytes.size()==52);
  log.drain(port,2,7); assert(port.bytes.size()==52);
  port.space=63; log.drain(port,3,7); assert(port.bytes.size()==104);
  // Fill queue and force overflow. Preserve FIFO and explicitly report lost events.
  for(int i=0;i<15;i++) log.log(100+i,7,RB_NEXT,1);
  port.space=0; log.drain(port,200,7); assert(port.bytes.size()==104);
  for(int i=0;i<12;i++){
    if(i%3==0) mark(201+i);
    port.space=63;log.drain(port,201+i,7);
  }
  assert(port.bytes.size()==52*14);
  mark(300);port.space=63;log.drain(port,300,7);
  assert(port.bytes.size()==52*15);
  port.space=63;log.drain(port,301,7);assert(port.bytes.size()==52*15);
  log.log(302,8,RB_EFFECTIVE_PUMPS,0,120,0,0);
  port.space=63;log.drain(port,302,8);
  assert(port.bytes.size()==52*16);
  std::cout << port.bytes;
}
'''
with tempfile.TemporaryDirectory() as d:
 p=pathlib.Path(d)/"test.cpp"; p.write_text(src)
 exe=pathlib.Path(d)/"test"
 subprocess.run(["g++","-std=c++11","-Wall","-Wextra","-Werror","-IReBrewie",str(p),"-o",str(exe)],check=True)
 lines=subprocess.check_output([str(exe)],text=True).splitlines()
 assert all(len(line)==50 for line in lines)
 assert len(lines)==16
 wrapped=[f'12:00:00.001 | serial | debug | Received: "{line}\\r\\n"' for line in lines]
 events,counter,warnings=decode(wrapped)
 assert "build=abcd1234" in events[0] and "step=-1" in events[0]
 assert "mass_delta_raw=-42" in events[1]
 assert counter["NEXT"]==12 and counter["DROPPED"]==1
 assert "count=3" in events[-2] and "boil_command=120" in events[-1]
 assert len(warnings)==2 and any("sequence discontinuity" in w for w in warnings)
 assert any("3 dropped" in w for w in warnings)
 assert decode(["ordinary log"])[1]=={}
 assert decode(["!RB1,broken"])[2]
 print("RB1 52-byte framing / signed payload / build identity PASS")
 print("RB1 UART backpressure / FIFO order / bounded overflow PASS")
 print("RB1 raw and frontend-style log decoder / missing and malformed events PASS")
