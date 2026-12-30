"""RB-FW-009: offline replay of the observed 4.1.0 line-routing contract.

Optional: inspect the precise user-provided ARM binary and historical log files
locally. Neither the binary nor user's brew logs are included in this repository.
This is not execution of the original Qt application.
"""
import argparse
import hashlib
from pathlib import Path
import random
import re
import struct
import subprocess
import tempfile
import sys
sys.path.insert(0,str(Path("tools").resolve()))
from rb_log_decode import decode

FRONTEND_SHA256="d63680c8575529c9774a25f368897e68f7e135486acf3cf49654269df36aec5e"
SOURCE=r'''
#include "RabalderDiagnostics.h"
#include <cassert>
#include <string>
#include <iostream>
struct Port {
  int space=63;
  std::string bytes;
  int availableForWrite(){return space;}
  size_t write(const uint8_t* p,size_t n){
    assert(n==52 && int(n)<=space);
    space-=n; bytes.append(reinterpret_cast<const char*>(p),n);
    return n;
  }
};
int main(){
  RBDiagnostics log; Port p;
  const char s[]="7\t12\t2\t3\tP103,V7\r\n";
  const size_t n=sizeof(s)-1;
  for(int i=0;i<8;i++)log.log(i,7,RB_NEXT,1);
  auto drain=[&](uint32_t t){p.space=63;log.drain(p,t,7);};
  drain(0); drain(15000); assert(p.bytes.empty());
  log.noteStatus(s,n,n-1,15000); drain(15000); assert(p.bytes.empty());
  log.noteStatus("broken",6,6,15000); drain(15000); assert(p.bytes.empty());
  log.noteStatus(s,n,n,16000);
  p.space=51; log.drain(p,16001,7);assert(p.bytes.empty());
  drain(16005);drain(16010);drain(16015);drain(16020);
  assert(p.bytes.size()==3*52);
  // Even queued events cannot extend the connection timer without fresh status.
  for(uint32_t t=16025;t<32000;t+=100)drain(t);
  assert(p.bytes.size()==3*52);
  log.noteStatus(s,n,n,32000);drain(32000);drain(32024);
  drain(32025);drain(33000);assert(p.bytes.size()==5*52);
  // A short status write cancels any current window.
  log.noteStatus(s,n,n,34000);log.noteStatus(s,n,n-1,34001);
  drain(34002);assert(p.bytes.size()==5*52);
  // millis rollover; window remains bounded across the wrap.
  log.noteStatus(s,n,n,0xFFFFFFF8UL);drain(0xFFFFFFFCUL);
  drain(3);drain(18);assert(p.bytes.size()==7*52);
  log.noteStatus(s,n,n,100);drain(100);assert(p.bytes.size()==8*52);
  std::cout << p.bytes;
}
'''

def generated_frames():
    with tempfile.TemporaryDirectory() as d:
        src=Path(d)/"gate.cpp";src.write_text(SOURCE)
        exe=Path(d)/"gate"
        subprocess.run(["g++","-std=c++11","-Wall","-Wextra","-Werror","-IReBrewie",str(src),"-o",str(exe)],check=True)
        data=subprocess.check_output([str(exe)])
    frames=data.splitlines(keepends=True)
    assert len(frames)==8 and all(x.startswith(b"!RB1,") and len(x)==52 and x.endswith(b"\r\n") for x in frames)
    assert [int(x[5:13],16) for x in frames]==list(range(1,9))
    return frames

def replay(chunks):
    # Model only the line framing/prefix dispatch evidenced in the ARM code.
    # ACK integrity, @ CRC, full MachineState and Qt timer execution are out of scope.
    buffer=b""; output=[];debug=[]
    for chunk in chunks:
        buffer+=chunk
        while b"\n" in buffer:
            line,buffer=buffer.split(b"\n",1)
            line+=b"\n"
            if line.startswith(b"!"):debug.append(line)
            elif line.startswith(b"$"):output.append(("ACK",line))
            elif line.startswith(b"@"):output.append(("PACKET",line))
            else:output.append(("STATE",line))
    assert not buffer,"incomplete fixture"
    return output,debug

def mixed_replay(baseline,frames):
    baseline_output,baseline_debug=replay(baseline)
    mixed=[]
    for i,rec in enumerate(baseline):
        mixed.append(rec)
        if i%7==0:mixed.extend(frames)
    stream=b"".join(mixed)
    for size in (1,7,52,4096):
        result,debug=replay(stream[i:i+size] for i in range(0,len(stream),size))
        assert result==baseline_output
        assert [x for x in debug if not x.startswith(b"!RB1,")]==baseline_debug
    # Deliberately variable fragmentation, including splitting CR from LF.
    rng=random.Random(9);chunks=[];at=0
    while at<len(stream):
        size=rng.randint(1,137);chunks.append(stream[at:at+size]);at+=size
    result,debug=replay(chunks)
    assert result==baseline_output
    assert [x for x in debug if not x.startswith(b"!RB1,")]==baseline_debug
    assert len([x for x in debug if x.startswith(b"!RB1,")])==len(frames)*((len(baseline)+6)//7)
    return len(baseline_output),len(baseline_debug),len(debug)-len(baseline_debug)

def read_history(path):
    # These are host logs, not raw serial captures. Status fields were transformed
    # to semicolon-delimited debug text by the existing frontend.
    raw=path.read_bytes()
    matches=[]
    for m in re.finditer(rb'\| serial \| debug \| Received: "([!$][^\r\n]*)\r?\n"',raw):
        matches.append((m.start(),m.group(1)+b"\r\n"))
    for m in re.finditer(rb'\| control\.data \| debug \| "(-?\d+;[^\r\n"]*)"',raw):
        matches.append((m.start(),m.group(1).replace(b";",b"\t")+b"\r\n"))
    return [v for _,v in sorted(matches)]

def verify_binary(path):
    data=path.read_bytes()
    assert hashlib.sha256(data).hexdigest()==FRONTEND_SHA256,"unexpected frontend binary; reanalyze"
    assert data[:4]==b"\x7fELF" and struct.unpack_from("<H",data,18)[0]==40
    # Known ARM executable, .text/.rodata virtual addresses = file offset + 0x8000.
    # Verify the exact dispatch instructions and the timer-start instructions.
    words={
      0x40094:0xE5940020, # load RX timer object
      0x400a0:0xEBFF5AF2, # QTimer::start
      0x40104:0xE3590024, # cmp '$'
      0x40108:0x0A000125, # ACK branch
      0x4010c:0xE3590040, # cmp '@'
      0x40110:0x0A000181, # framed packet branch
      0x40114:0xE2599021, # subs first byte, '!'
      0x40118:0x13A09001,
      0x40130:0xE3590000, # debug flag
      0x40138:0x0A00009D, # branch to debug-only path
      0x402c4:0xEB01B421, # MachineState::update (non-debug path)
      0x40504:0xEAFFFEDA, # jump back to read loop, not MachineState::update
      0x3af18:0xE3031A98, # movw r1,15000 (RX timer interval)
    }
    for addr,word in words.items():
        assert struct.unpack_from("<I",data,addr-0x8000)[0]==word,hex(addr)
    assert data[0xce858-0x8000:0xce858-0x8000+9]==b"Received:"
    print("Exact ARM binary fingerprint, prefix dispatch, debug return, RX timer instructions PASS")

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frontend",type=Path)
    parser.add_argument("--history",type=Path,action="append",default=[])
    args=parser.parse_args()
    text=Path("ReBrewie/ReBrewie.ino").read_text()
    assert text.count("rbDiagnostics.noteStatus(")==1
    assert text.count("rbDiagnostics.drain(")==1
    status=text.split("void Brewie_Status_Write() {",1)[1].split("void Brewie_Command_Decode()",1)[0]
    assert "const size_t rbStatusWritten = Serial.print(statusMessage);" in status
    assert status.index("Serial.print(statusMessage)") < status.index("rbDiagnostics.noteStatus(")
    assert "if (!Serial.available()) rbDiagnostics.drain(" in text
    print("RB-FW-009 production integration: status write first, no independent drain path PASS")
    frames=generated_frames()
    print("RB-FW-009 status gate: startup, short write, no fresh status, 3-frame cap, time window, millis wrap PASS")
    fixture=[b"$\x01E*\r\n",b"7\t12\t2\t3\tP103,V7\r\n",b"!Existing MCU debug\r\n",
             b"8\t13\t3\t2\tE007,V7\r\n",b"$\x01F*\r\n",b"@synthetic-framed-record\r\n"]
    print("RB-FW-009 mixed line replay PASS:",mixed_replay(fixture,frames))
    wrapped=[f'12:00:00.001 | serial | debug | Received: "{x.decode().strip()}"' for x in frames]
    events,counter,warnings=decode(wrapped)
    assert len(events)==8 and counter["NEXT"]==8 and warnings==["no build identity captured (possibly a partial log)"]
    print("RB-FW-009 decoder retains all generated records PASS")
    if args.frontend:verify_binary(args.frontend)
    for p in args.history:
        recs=read_history(p)
        assert recs
        print(p.name,"history-model replay PASS (non-debug, original debug, injected):",mixed_replay(recs,frames))
if __name__=="__main__":main()
