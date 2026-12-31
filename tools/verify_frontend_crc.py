"""Offline RB-FW-019: verify frontend CRC evidence without executing the UI.
Input files remain local; output is aggregate counts, binary/table hashes, and
symbol address only. Read raw log bytes so CR-valued checks are not normalized.
"""
import argparse
import collections
import hashlib
import json
import re
import struct
import subprocess
from pathlib import Path

def crc_table():
    out=[]
    for n in range(256):
        c=n
        for _ in range(8):
            c=(c>>1)^0x8c if c&1 else c>>1
        out.append(c)
    return bytes(out)

def table_from_elf(path):
    raw=path.read_bytes()
    assert raw[:6]==b"\x7fELF\x01\x01", "expected little-endian ELF32"
    syms=subprocess.check_output(["readelf","-Ws",str(path)],text=True)
    matches=re.findall(r"^\s*\d+:\s+([0-9a-f]+)\s+256\s+OBJECT\s+\S+\s+\S+\s+\d+\s+crcTable\s*$",syms,re.M)
    assert matches and len(set(matches))==1, "unique crcTable symbol required"
    address=int(matches[0],16)
    phoff=struct.unpack_from("<I",raw,28)[0]
    entsize,num=struct.unpack_from("<HH",raw,42)
    for i in range(num):
        typ,offset,vaddr,_,filesz,_,_,_=struct.unpack_from("<8I",raw,phoff+i*entsize)
        if typ==1 and vaddr<=address and address+256<=vaddr+filesz:
            start=offset+address-vaddr
            return raw,raw[start:start+256],address,start
    raise ValueError("table not mapped into a file-backed LOAD segment")

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("frontend",type=Path)
    parser.add_argument("logs",nargs="+",type=Path)
    args=parser.parse_args()
    binary,table,address,offset=table_from_elf(args.frontend)
    assert table==crc_table(),"CRC table mismatch"
    counts=collections.Counter()
    by_command=collections.Counter()
    unique=set()
    # The logging stream may contain literal quotes, backslashes, CR or LF
    # inside the check byte. Use the actual frame length, not JSON escaping.
    pattern=r'\| serial \| debug \| send data: "'
    for path in args.logs:
        data=path.read_bytes().decode("utf-8","replace")
        for match in re.finditer(pattern,data):
            pos=match.end()
            if data[pos:pos+1]!="$" or pos+3>len(data):
                counts["unparseable"]+=1
                continue
            length=ord(data[pos+2])
            frame=data[pos:pos+length+5]
            if frame[-1:]!="*" or data[pos+length+5:pos+length+6]!='"':
                counts["unparseable"]+=1
                continue
            try:
                payload=frame[3:-2].encode("ascii")
            except UnicodeError:
                counts["unparseable"]+=1
                continue
            c=0
            for x in payload:
                c=table[c^x]
            observed=ord(frame[-2])
            if observed==c:
                counts["exact"]+=1
                unique.add((payload,c))
            elif observed==ord("?") and c>=128:
                counts["lossy_high_byte"]+=1
            else:
                counts["mismatch"]+=1
            by_command[payload.split(b" ")[0].decode("ascii")]+=1
    result={"frontend_sha256":hashlib.sha256(binary).hexdigest(),
            "crc_table_sha256":hashlib.sha256(table).hexdigest(),
            "crc_table_address":hex(address),"crc_table_file_offset":hex(offset),
            "algorithm":"CRC-8/MAXIM-DOW, payload only, init 0, xorout 0, reflected polynomial 0x8c",
            "checks":dict(counts),"distinct_exact_payloads":len(unique),
            "commands":dict(by_command)}
    print(json.dumps(result,indent=2))
    assert counts["exact"]>0 and counts["mismatch"]==0
if __name__=="__main__":
    main()
