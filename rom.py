# rom_sweep_with_stm32.py
# Discover DH hand range of motion (ROM) by actively sweeping axes,
# while also listening to STM32 serial for human-hand signals.
#
# CSV columns include time, axis, targets/feedback/current and the
# latest STM32 snapshot (FLEX T..P + OPP if available).
#
# Usage example:
#   python rom_sweep_with_stm32.py \
#     --hand-port COM5 --hand-baud 115200 --id 1 \
#     --stm32-port COM4 --stm32-baud 115200 \
#     --speed 60 --accel 40 --force 80 --curr-th 350 \
#     --csv rom_sweep.csv --json rom_summary.json
#
# The STM32 side can print any of:
#   1) JSON lines like: {"dbg":"thumb","flex":0.42,"opp":0.31}
#   2) Plain text:       FLEX 0..1: T=0.12 I=0.05 M=0.03 R=0.01 P=0.00
# (Both will be parsed. If you later add a JSON with all flex[] + opp,
# we’ll capture that too.)

import argparse, time, csv, sys, math, json, threading, re, queue, signal
from typing import Optional, List, Tuple
import serial
from pymodbus.client import ModbusSerialClient
from pymodbus.framer import FramerType

# ---------- Hand Modbus map (matches your bridge.py) ----------
HOME_REG       = 0x0100
HOME_STATE     = 0x0200

POS_REG_BASE   = 0x0101
FORCE_REG_BASE = 0x0107
SPEED_REG_BASE = 0x010D
ACCEL_REG_BASE = 0x0113

POS_FB_BASE    = 0x0207
SPEED_FB_BASE  = 0x020D
CURR_FB_BASE   = 0x0213

AXES = 6  # A1..A6

# ---------- Helpers ----------
def u16_to_s16(v): return v - 0x10000 if v >= 0x8000 else v
def parse_pos(raw):  return None if raw == 0xFFFF else raw * 0.01
def parse_spd(raw):  return None if raw == 0xFFFF else max(0.0, min(100.0, raw / 10.0))
def parse_cur(raw):  return None if raw == 0xFFFF else u16_to_s16(raw)
# ---- Version-agnostic Modbus wrappers (pymodbus 2.x vs 3.x) ----
def _read_holding_registers(client, address, count, dev_id):
    try:
        # pymodbus >=3.x
        return client.read_holding_registers(address=address, count=count, device_id=dev_id)
    except TypeError:
        # pymodbus 2.x
        return client.read_holding_registers(address=address, count=count, unit=dev_id)

def _write_register(client, address, value, dev_id):
    try:
        return client.write_register(address=address, value=value, device_id=dev_id)
    except TypeError:
        return client.write_register(address=address, value=value, unit=dev_id)

def _write_registers(client, address, values, dev_id):
    try:
        return client.write_registers(address=address, values=values, device_id=dev_id)
    except TypeError:
        return client.write_registers(address=address, values=values, unit=dev_id)

# Re-export the simple helpers the rest of the script uses:
def rd(client, addr, n=1, dev_id=1):
    return _read_holding_registers(client, addr, n, dev_id)

def wr(client, addr, v, dev_id=1):
    return _write_register(client, addr, v, dev_id)

def wr_regs(client, addr, values, dev_id=1):
    return _write_registers(client, addr, values, dev_id)

def wait_homing(client, dev_id=1, timeout=20.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        r = rd(client, HOME_STATE, 1, dev_id)
        if not r.isError():
            s = r.registers[0]
            if all(((s >> (2*i)) & 0b11) == 0b01 for i in range(AXES)):
                return True
        time.sleep(0.1)
    return False

def read_feedback_block(client, dev_id=1):
    pos = rd(client, POS_FB_BASE, AXES, dev_id)
    spd = rd(client, SPEED_FB_BASE, AXES, dev_id)
    cur = rd(client, CURR_FB_BASE, AXES, dev_id)
    if pos.isError() or spd.isError() or cur.isError():
        raise RuntimeError("feedback read error")
    pos_mm = [parse_pos(v) for v in pos.registers]
    spd_pc = [parse_spd(v) for v in spd.registers]
    cur_ma = [parse_cur(v) for v in cur.registers]
    return {"pos_mm": pos_mm, "speed_pct": spd_pc, "current_mA": cur_ma}

def set_motion_params(client, speed=60, accel=40, force=80, dev_id=1):
    spd_regs = [int(speed)] * AXES
    acc_regs = [int(accel)] * AXES
    frc_regs = [int(force)] * AXES
    if wr_regs(client, SPEED_REG_BASE, spd_regs, dev_id).isError():  raise RuntimeError("speed write failed")
    if wr_regs(client, ACCEL_REG_BASE, acc_regs, dev_id).isError():  raise RuntimeError("accel write failed")
    if wr_regs(client, FORCE_REG_BASE, frc_regs, dev_id).isError():  raise RuntimeError("force write failed")

def set_axis_pos(client, axis, pos_mm, dev_id=1):
    idx = axis - 1
    val = int(round(pos_mm * 100))
    if wr(client, POS_REG_BASE + idx, val, dev_id).isError():
        raise RuntimeError(f"write pos axis{axis} failed")

# ---------- STM32 serial listener ----------
class Stm32Snapshot:
    """Holds latest snapshot and rolling min/max for mapping later."""
    def __init__(self):
        self.lock = threading.Lock()
        self.last_ts = None
        self.flex = [None]*5  # T..P (0..1)
        self.opp  = None      # 0..1
        self.min_flex = [math.inf]*5
        self.max_flex = [-math.inf]*5
        self.min_opp  = math.inf
        self.max_opp  = -math.inf

    def update(self, flex_list=None, opp=None, thumb_only_flex=None):
        with self.lock:
            self.last_ts = time.time()
            if flex_list is not None:
                for i,v in enumerate(flex_list[:5]):
                    if v is None: continue
                    self.flex[i] = v
                    self.min_flex[i] = min(self.min_flex[i], v)
                    self.max_flex[i] = max(self.max_flex[i], v)
            if thumb_only_flex is not None:
                self.flex[0] = thumb_only_flex
                self.min_flex[0] = min(self.min_flex[0], thumb_only_flex)
                self.max_flex[0] = max(self.max_flex[0], thumb_only_flex)
            if opp is not None:
                self.opp = opp
                self.min_opp = min(self.min_opp, opp)
                self.max_opp = max(self.max_opp, opp)

    def snapshot(self):
        with self.lock:
            return {
                "ts": self.last_ts,
                "flex": list(self.flex),
                "opp": self.opp
            }

    def ranges(self):
        with self.lock:
            rng = {
                "flex_min": [None if m==math.inf else m for m in self.min_flex],
                "flex_max": [None if M==-math.inf else M for M in self.max_flex],
                "opp_min": None if self.min_opp==math.inf else self.min_opp,
                "opp_max": None if self.max_opp==-math.inf else self.max_opp,
            }
            return rng

STM_FLEX_LINE = re.compile(r"FLEX 0\.\.1:\s*T=([-0-9.]+)\s*I=([-0-9.]+)\s*M=([-0-9.]+)\s*R=([-0-9.]+)\s*P=([-0-9.]+)")

def stm32_listener(port: str, baud: int, sink: Stm32Snapshot, stop_evt: threading.Event):
    try:
        ser = serial.Serial(port, baud, timeout=0.1)
    except Exception as e:
        print(f"[STM32] Could not open {port}: {e}. Continuing without STM32.", file=sys.stderr)
        return
    buf = b""
    print(f"[STM32] Listening on {port} @ {baud}…")
    while not stop_evt.is_set():
        try:
            b = ser.read(512)
            if not b:
                continue
            buf += b
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                s = line.strip().decode(errors="ignore")
                if not s:
                    continue
                # Try JSON first
                try:
                    obj = json.loads(s)
                    # Accept {"dbg":"thumb","flex":x,"opp":y} (from your firmware)
                    if isinstance(obj, dict):
                        if "flex01" in obj and isinstance(obj["flex01"], list):
                            sink.update(flex_list=[float(x) for x in obj["flex01"][:5]],
                                        opp=float(obj.get("opp01")) if obj.get("opp01") is not None else None)
                        elif obj.get("dbg") == "thumb":
                            tf = obj.get("flex")
                            to = obj.get("opp")
                            sink.update(thumb_only_flex=float(tf) if tf is not None else None,
                                        opp=float(to) if to is not None else None)
                        continue
                except Exception:
                    pass
                # Try the plain text FLEX line:
                m = STM_FLEX_LINE.search(s)
                if m:
                    vals = [float(x) for x in m.groups()]
                    sink.update(flex_list=vals)
        except Exception as e:
            print(f"[STM32] read error: {e}", file=sys.stderr)
            time.sleep(0.1)
    try:
        ser.close()
    except Exception:
        pass

# ---------- Sweep logic ----------
def go_and_settle(client, axis, target, curr_thr, settle_tol, settle_time, dev_id=1):
    set_axis_pos(client, axis, target, dev_id)
    last_pos = None
    last_t   = None
    while True:
        fb = read_feedback_block(client, dev_id)
        p = fb["pos_mm"][axis-1]
        c = fb["current_mA"][axis-1]
        if p is None:
            time.sleep(0.05)
            continue
        if c is not None and curr_thr is not None and c >= curr_thr:
            return p, c, "current_limit"
        now = time.time()
        if last_pos is None:
            last_pos = p; last_t = now
        else:
            if (now - last_t) >= settle_time:
                if abs(p - last_pos) < settle_tol:
                    return p, c, "settled"
                last_pos = p; last_t = now
        time.sleep(0.05)

def sweep_axis(client,
               axis: int,
               center_mm: float,
               outward_mm: float,
               inward_mm: float,
               step=0.8,
               dwell=0.12,
               curr_thr=350,
               settle_tol=0.15,
               settle_time=0.45,
               dev_id=1,
               on_sample=None):
    """
    Sweep out and in from center. Calls on_sample(axis, dir, tgt, pos, cur, why) each step.
    Returns (min_mm, max_mm).
    """
    # Outward (toward larger mm)
    pos_out = None
    tgt = center_mm
    while tgt < outward_mm - step*0.5:
        tgt = min(outward_mm, tgt + step)
        p, c, why = go_and_settle(client, axis, tgt, curr_thr, settle_tol, settle_time, dev_id)
        pos_out = p if (pos_out is None or p > pos_out) else pos_out
        if on_sample: on_sample(axis, "out", tgt, p, c, why)
        if why == "current_limit":
            break
        time.sleep(dwell)

    # Inward (toward smaller mm)
    pos_in = None
    tgt = center_mm
    while tgt > inward_mm + step*0.5:
        tgt = max(inward_mm, tgt - step)
        p, c, why = go_and_settle(client, axis, tgt, curr_thr, settle_tol, settle_time, dev_id)
        pos_in = p if (pos_in is None or p < pos_in) else pos_in
        if on_sample: on_sample(axis, "in", tgt, p, c, why)
        if why == "current_limit":
            break
        time.sleep(dwell)

    # Fallback if we didn’t move
    if pos_out is None or pos_in is None:
        fb = read_feedback_block(client, dev_id)
        p = fb["pos_mm"][axis-1]
        if pos_out is None: pos_out = p
        if pos_in  is None: pos_in  = p

    return pos_in, pos_out

# ---------- Main ----------
def main():
    ap = argparse.ArgumentParser(description="Active ROM sweep for DH hand with STM32 listener")
    ap.add_argument("--hand-port", default="COM5")
    ap.add_argument("--hand-baud", type=int, default=115200)
    ap.add_argument("--id", type=int, default=1, help="Modbus device id")

    ap.add_argument("--stm32-port", default=None, help="STM32 VCP COM (optional)")
    ap.add_argument("--stm32-baud", type=int, default=115200)

    ap.add_argument("--speed", type=int, default=60)
    ap.add_argument("--accel", type=int, default=40)
    ap.add_argument("--force", type=int, default=80)
    ap.add_argument("--curr-th", type=int, default=350, help="mA limit to stop a sweep step")

    ap.add_argument("--csv", default="rom_sweep.csv")
    ap.add_argument("--json", default="rom_summary.json")
    args = ap.parse_args()

    # Connect Modbus
    client = ModbusSerialClient(
        port=args.hand_port,
        framer=FramerType.RTU,
        baudrate=args.hand_baud,
        bytesize=8,
        parity="N",
        stopbits=1,
        timeout=1.2,
    )
    if not client.connect():
        print(f"Failed to connect hand on {args.hand_port}", file=sys.stderr)
        sys.exit(1)

    # Start STM32 listener (optional)
    stm_sink = Stm32Snapshot()
    stop_evt = threading.Event()
    if args.stm32_port:
        t = threading.Thread(target=stm32_listener, args=(args.stm32_port, args.stm32_baud, stm_sink, stop_evt), daemon=True)
        t.start()
    else:
        t = None

    # Graceful Ctrl+C
    def sigint(_a,_b):
        stop_evt.set()
        try: client.close()
        except: pass
        sys.exit(0)
    signal.signal(signal.SIGINT, sigint)

    # Home closed and set motion params
    wr(client, HOME_REG, 0x0555, args.id)
    if not wait_homing(client, args.id, timeout=20.0):
        print("WARNING: homing not confirmed; proceeding.", file=sys.stderr)
    set_motion_params(client, speed=args.speed, accel=args.accel, force=args.force, dev_id=args.id)

    # Read start feedback
    fb0 = read_feedback_block(client, args.id)
    if any(p is None for p in fb0["pos_mm"]):
        print("ERROR: invalid feedback; aborting.", file=sys.stderr)
        stop_evt.set(); client.close(); sys.exit(2)

    # Soft bounds per axis (mm). Adjust if you know better limits.
    bounds = [
        (0.5,  24.0),  # A1 thumb flex
        (0.5,  18.0),  # A2 index
        (0.5,  18.0),  # A3 middle
        (0.5,  18.0),  # A4 ring
        (0.5,  18.0),  # A5 pinky
        (0.5,  34.0),  # A6 opposition
    ]

    # Prepare CSV
    csv_file = open(args.csv, "w", newline="")
    writer = csv.writer(csv_file)
    writer.writerow([
        "t_s","axis","dir","tgt_mm","pos_mm","current_mA","why",
        "stm_T","stm_I","stm_M","stm_R","stm_P","stm_OPP"
    ])
    t0 = time.time()

    def on_sample(axis, direction, tgt, pos, cur, why):
        snap = stm_sink.snapshot()
        row = [
            f"{time.time()-t0:.3f}", axis, direction, 
            f"{tgt:.3f}", f"{(pos if pos is not None else float('nan')):.3f}",
            str(cur if cur is not None else ""),
            why,
        ]
        flex = snap.get("flex") if snap else None
        opp  = snap.get("opp")  if snap else None
        if flex is None: flex = [None]*5
        row += [ (f"{x:.3f}" if x is not None else "") for x in flex ]
        row += [ (f"{opp:.3f}" if opp is not None else "") ]
        writer.writerow(row)
        csv_file.flush()

    results = []
    try:
        for axis in range(1, AXES+1):
            lo, hi = bounds[axis-1]
            start = fb0["pos_mm"][axis-1]
            # use a center inside bounds to avoid immediate limit hits
            center = min(max(start, lo + 0.25*(hi-lo)), hi - 0.25*(hi-lo))
            print(f"\nAxis{axis}: sweep (bounds {lo:.1f}..{hi:.1f} mm), center ~ {center:.2f} mm, curr_thr={args.curr_th} mA")
            # nudge to center
            set_axis_pos(client, axis, center, args.id)
            time.sleep(0.6)
            # sweep
            mn, mx = sweep_axis(
                client, axis,
                center_mm=center,
                outward_mm=hi, inward_mm=lo,
                step=0.8, dwell=0.12,
                curr_thr=args.curr_th,
                settle_tol=0.15, settle_time=0.45,
                dev_id=args.id,
                on_sample=on_sample
            )
            span = (mx - mn) if (mn is not None and mx is not None) else float('nan')
            print(f"Axis{axis}: min={mn:.2f} mm  max={mx:.2f} mm  span={span:.2f} mm")
            results.append((mn, mx, span))
            time.sleep(0.4)
    finally:
        csv_file.close()
        stop_evt.set()

    # Build JSON summary with STM32 ranges if present
    stm_rng = stm_sink.ranges()
    summary = {
        "axes": { f"A{i+1}": {"min_mm": results[i][0], "max_mm": results[i][1], "span_mm": results[i][2]}
                  for i in range(AXES) },
        "stm32_ranges": {
            "flex_min": stm_rng["flex_min"],  # [T,I,M,R,P] or None if not seen
            "flex_max": stm_rng["flex_max"],
            "opp_min":  stm_rng["opp_min"],
            "opp_max":  stm_rng["opp_max"],
        },
        # Quick linear map suggestion (human 0..1 → robot mm):
        # f_mm = A_min + u * (A_max - A_min)
        "suggested_linear_map": {
            "A1_thumb_flex": "mm = min1 + u_T * (max1 - min1)",
            "A2_index":      "mm = min2 + u_I * (max2 - min2)",
            "A3_middle":     "mm = min3 + u_M * (max3 - min3)",
            "A4_ring":       "mm = min4 + u_R * (max4 - min4)",
            "A5_pinky":      "mm = min5 + u_P * (max5 - min5)",
            "A6_opposition": "mm = min6 + u_OPP * (max6 - min6)"
        }
    }
    with open(args.json, "w") as f:
        json.dump(summary, f, indent=2)
    print(f"\nWrote CSV:  {args.csv}")
    print(f"Wrote JSON: {args.json}\n")

    print("=== ROM SUMMARY (mm) ===")
    for i,(mn,mx,sp) in enumerate(results, start=1):
        print(f"A{i}: min={mn:.2f}  max={mx:.2f}  span={sp:.2f}")
    print("\n=== STM32 OBSERVED RANGES (unitless 0..1) ===")
    fm = summary["stm32_ranges"]["flex_min"]
    fM = summary["stm32_ranges"]["flex_max"]
    print("Flex T..P min:", fm)
    print("Flex T..P max:", fM)
    print("Opp min/max:  ", summary["stm32_ranges"]["opp_min"], summary["stm32_ranges"]["opp_max"])

    client.close()

if __name__ == "__main__":
    main()
