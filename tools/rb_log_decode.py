#!/usr/bin/env python3
"""Read RB-FW-008 raw serial or BrewieApplication log text, without modifying it."""
import argparse
import re
from collections import Counter
from pathlib import Path

FIELDS = {
  1: ("IDENTITY", ("revision","mcu_protocol","build_hi","build_lo")),
  2: ("RESET", ("prior_sparge_latch","prior_thermal_mask","valve_latch")),
  3: ("START", ("accepted","sparge_latch")),
  4: ("RESUME", ("accepted","sparge_latch")),
  5: ("NEXT", ("accepted",)),
  6: ("TRANSFER_STOP", ("reason","sparge_was_active","fill_was_active")),
  7: ("STEP_ACCEPT", ("new_step",)),
  8: ("RECIPE_PUMPS", ("mash_request","boil_request","primary","secondary")),
  9: ("RECIPE_VALVES", ("mash_in","boil_return","mash_return","boil_in")),
  10: ("EFFECTIVE_PUMPS", ("mash_command","boil_command","sparge_owner","fill_owner")),
  11: ("EFFECTIVE_VALVES", ("mash_in_cmd","boil_return_cmd","mash_return_cmd","boil_in_cmd")),
  12: ("VALVES_SKIPPED", ("mash_in_request","boil_return_request","mash_return_request","boil_in_request")),
  13: ("SPARGE_STATE", ("old","new","mass_raw","sparge_speed_setting")),
  14: ("FILL_STATE", ("old","new","mass_raw","fill_active")),
  15: ("SPARGE_TIMEOUT", ("prior_state","stop_and_pause_requested","sparge_latch")),
  16: ("CALIBRATION", ("side","applied","mass_delta_raw")),
  17: ("STEP_COMPLETE", ("primary",)),
  18: ("PAUSE", ("sparge_latch","safety_shutdown","brewing")),
  19: ("DROPPED", ("count_hi","count_lo")),
  20: ("THERMAL_FAULT", ("fault_mask","next_requested","awaiting_recipe","queue_count")),
  21: ("THERMAL_BLOCK", ("fault_mask","command")),
  22: ("PUMP_MODE", ("pump_out_mode","mash_command","boil_command")),
  23: ("PUMP_DRY", ("side","running","driver_diag")),
  24: ("VALVE_FAULT", ("valve_index","error_count","current_adc","angle_evidence")),
  25: ("VALVE_TRIP", ("latch_mask","valve_index")),
  26: ("VALVE_BLOCK", ("latch_mask","command")),
  27: ("STEP_RETRY", ("packet_id","command","age_ms","payload_length")),
  28: ("ROUTE_BEGIN", ("route_id","owner","step","epoch")),
  29: ("ROUTE_ACTIVATE", ("route_id","owner","mash_command","boil_command")),
  30: ("ROUTE_CANCEL", ("route_id","owner","reason")),
  31: ("ROUTE_INHIBIT", ("route_id","owner","reason")),
  32: ("VALVE_QUEUE", ("epoch","queue_count","target","detail")),
  33: ("VALVE_MOVE", ("event","valve","target","detail")),
  34: ("VALVE_OVERFLOW", ("epoch","valve","target","queue_count")),
  35: ("ACTUATOR", ("route_id","pump_out_mode","secondary","water_inlet")),
  36: ("TRANSITION", ("kind","from_step","to_step")),
}
FRAME = re.compile(r"!RB1,([0-9A-F]{8}),([0-9A-F]{8}),([0-9A-F]{2}),([0-9A-F]{4}),([0-9A-F]{4}),([0-9A-F]{4}),([0-9A-F]{4}),([0-9A-F]{4})(?=$|[\s\"\\])")
def signed16(x):
    return x-65536 if x>=32768 else x

def decode(lines):
    last=None
    counter=Counter()
    warnings=[]
    timeline=[]
    for number,line in enumerate(lines,1):
        for fragment in line.split("!RB1")[1:]:
            m=FRAME.match("!RB1"+fragment)
            if not m:
                warnings.append(f"line {number}: malformed or incomplete RB1 record")
                continue
            seq,ms,code,step,*values=(int(x,16) for x in m.groups())
            if last is not None and seq != (last+1)&0xffffffff:
                if seq==1:
                    warnings.append(f"line {number}: new sequence, possible MCU reboot")
                else:
                    warnings.append(f"line {number}: sequence discontinuity {last} -> {seq}")
            last=seq
            name,keys=FIELDS.get(code,(f"UNKNOWN_{code}",("a","b","c","d")))
            if code not in FIELDS: warnings.append(f"line {number}: unknown event {code}")
            if code==1:
                detail=f"revision={values[0]} mcu_protocol={values[1]} build={values[2]:04x}{values[3]:04x}"
            elif code==19:
                n=(values[0]<<16)|values[1]
                detail=f"count={n}"
                warnings.append(f"line {number}: MCU reported {n} dropped diagnostic records")
            else:
                if code==16: values[2]=signed16(values[2])
                if code in (8,9,10,11,12):
                    # Recipe/pump fields are signed int16_t; owner flags remain 0/1.
                    values=[signed16(v) for v in values]
                detail=" ".join(f"{key}={value}" for key,value in zip(keys,values))
            host_time=line.split(" | ",1)[0] if " | " in line else ""
            timeline.append(f"{host_time} seq={seq} uptime_ms={ms} step={signed16(step)} {name} {detail}".lstrip())
            counter[name]+=1
    if counter and not counter["IDENTITY"]:
        warnings.append("no build identity captured (possibly a partial log)")
    return timeline,counter,warnings

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log",type=Path)
    args=parser.parse_args()
    with args.log.open(encoding="utf-8",errors="replace") as f:
        timeline,counter,warnings=decode(f)
    print("\n".join(timeline))
    if not counter:
        print("No RB1 diagnostic events found; this log cannot verify RB-FW-008.")
    else:
        print("\nEvent totals:", ", ".join(f"{k}={v}" for k,v in sorted(counter.items())))
    for warning in warnings: print("WARNING:",warning)
    print("Software requests/state only, not verified physical actuator positions or water flow.")
    return 0 if counter and not warnings else 2
if __name__=="__main__":
    raise SystemExit(main())
