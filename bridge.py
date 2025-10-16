# bridge.py — STM32 <-> (serial) <-> Python <-> (Modbus RTU via USB-RS485) <-> Hand
# Requires: pip install pyserial pymodbus

import json, sys, time, threading, queue
import serial
from pymodbus.client import ModbusSerialClient
from pymodbus.framer import FramerType

# ---------- CONFIG ----------
STM32_PORT = "COM4"        # <-- change to your STM32 VCP COM port (Device Manager)
STM32_BAUD = 115200

HAND_PORT  = "COM5"        # your working RS-485 adapter COM
HAND_BAUD  = 115200        # whatever worked for you
HAND_PARITY= "N"           # or "E" if that’s what you used
HAND_STOP  = 1
DEV_ID     = 1

HOME_REG     = 0x0100
HOME_STATE   = 0x0200

POS_REG_BASE   = 0x0101
FORCE_REG_BASE = 0x0107
SPEED_REG_BASE = 0x010D
ACCEL_REG_BASE = 0x0113

POS_FB_BASE    = 0x0207
SPEED_FB_BASE  = 0x020D
CURR_FB_BASE   = 0x0213

# ---------- Modbus helpers ----------
client = ModbusSerialClient(
    port=HAND_PORT,
    framer=FramerType.RTU,
    baudrate=HAND_BAUD,
    bytesize=8,
    parity=HAND_PARITY,
    stopbits=HAND_STOP,
    timeout=1.2,
)


# ----- Fast batched writes (no blocking wait) -----
def wr_regs(addr, values):
    """Write consecutive holding registers in one 0x10 call."""
    return client.write_registers(address=addr, values=values, device_id=DEV_ID)

def set_targets_batched_mm(targets_mm, speed=80, accel=60, force=80):
    """One batched write per group (pos/speed/accel/force), no sleeps."""
    # Build 6-length arrays, None -> skip
    pos_regs   = []
    spd_regs   = []
    acc_regs   = []
    frc_regs   = []
    have_pos = have_spd = have_acc = have_frc = False

    for i in range(6):
        t = targets_mm[i] if i < len(targets_mm) else None
        if t is not None:
            have_pos = True
            pos_regs.append(int(round(t * 100)))
        else:
            pos_regs.append(0)  # placeholder

        spd_regs.append(int(speed));   have_spd = True
        acc_regs.append(int(accel));   have_acc = True
        frc_regs.append(int(force));   have_frc = True

    # Batch writes (only if we have anything)
    if have_pos: wr_regs(POS_REG_BASE,   pos_regs)
    if have_spd: wr_regs(SPEED_REG_BASE, spd_regs)
    if have_acc: wr_regs(ACCEL_REG_BASE, acc_regs)
    if have_frc: wr_regs(FORCE_REG_BASE, frc_regs)



def rd(addr, n=1): return client.read_holding_registers(address=addr, count=n, device_id=DEV_ID)
def wr(addr, v):   return client.write_register(address=addr, value=v, device_id=DEV_ID)

def wait_homing():
    while True:
        r = rd(HOME_STATE, 1)
        if not r.isError():
            s = r.registers[0]
            if all(((s >> (2*i)) & 0b11) == 0b01 for i in range(6)):
                return True
        time.sleep(0.1)

def u16_to_s16(v): return v - 0x10000 if v >= 0x8000 else v
def parse_pos(raw):  return None if raw == 0xFFFF else raw * 0.01
def parse_spd(raw):  return None if raw == 0xFFFF else max(0.0, min(100.0, raw / 10.0))
def parse_cur(raw):  return None if raw == 0xFFFF else u16_to_s16(raw)

def read_feedback_block():
    pos = rd(POS_FB_BASE,   6)
    spd = rd(SPEED_FB_BASE, 6)
    cur = rd(CURR_FB_BASE,  6)
    if pos.isError() or spd.isError() or cur.isError():
        raise RuntimeError("feedback read error")
    pos_mm = [parse_pos(v) for v in pos.registers]
    spd_pc = [parse_spd(v) for v in spd.registers]
    cur_ma = [parse_cur(v) for v in cur.registers]
    return {"pos_mm": pos_mm, "speed_pct": spd_pc, "current_mA": cur_ma}

def set_axis(axis, pos_mm=None, speed=None, accel=None, force=None):
    base = axis - 1
    if pos_mm is not None:  wr(POS_REG_BASE   + base, int(round(pos_mm * 100)))
    if speed  is not None:  wr(SPEED_REG_BASE + base, int(speed))
    if accel  is not None:  wr(ACCEL_REG_BASE + base, int(accel))
    if force  is not None:  wr(FORCE_REG_BASE + base, int(force))
    # time.sleep(0.01)

# def move_to_mm(targets_mm, speed=60, accel=40, force=80, tol_mm=0.2, timeout=6.0):
#     for a, t in enumerate(targets_mm, start=1):
#         if t is not None:
#             set_axis(a, pos_mm=t, speed=speed, accel=accel, force=force)
#     t0 = time.time()
#     while True:
#         fb = read_feedback_block()
#         done = True
#         for i, tgt in enumerate(targets_mm):
#             if tgt is None: 
#                 continue
#             p = fb["pos_mm"][i]
#             if p is None or abs(p - tgt) > tol_mm:
#                 done = False
#                 break
#         if done:
#             return True
#         if time.time() - t0 > timeout:
#             return False
#         time.sleep(0.05)

# ---------- Serial bridge ----------
def make_ok(data=None):
    return json.dumps({"ok": True, "data": data}, separators=(",", ":")) + "\n"

def make_err(msg):
    return json.dumps({"ok": False, "error": msg}, separators=(",", ":")) + "\n"

# add near the other helpers
def wr_many(base_addr, values):
    # write consecutive holding registers (Function 16)
    return client.write_registers(address=base_addr, values=values, device_id=DEV_ID)



def handle_cmd(obj):
    cmd = obj.get("cmd")
    if cmd == "home":
        mode = obj.get("mode", "closed")
        val = 0x0555 if mode == "closed" else 0x0AAA
        wr(HOME_REG, val)
        if not wait_homing():
            return make_err("homing failed")
        return make_ok({"homed": True, "mode": mode})
    
    # in handle_cmd(obj):
    elif cmd == "set_targets":
        # compact keys support: "t" (targets), "sp","ac","fo","tol","to"
        targets = obj.get("targets_mm") or obj.get("t")
        if not isinstance(targets, list):
            return make_err("targets_mm array required")
        # map mm -> raw integer (x100)
        regs = []
        for i, t in enumerate(targets):
            if t is None:
                # keep last value: read fb or skip write for that register
                # here we emit previous by reading back (cheap & optional)
                # simpler: append current register value if you cache it
                regs.append(0xFFFF)  # <-- sentinel; we'll skip it below
            else:
                regs.append(int(round(t * 100)))

        # write contiguous block starting at POS_REG_BASE
        # but skip 0xFFFF holes by splitting into runs (keeps bandwidth sane)
        base = POS_REG_BASE
        i = 0
        while i < len(regs):
            if regs[i] == 0xFFFF:
                i += 1
                continue
            j = i
            chunk = []
            while j < len(regs) and regs[j] != 0xFFFF:
                chunk.append(regs[j]); j += 1
            r = wr_many(base + i, chunk)
            if r.isError():
                return make_err(f"write regs @{hex(base+i)} count {len(chunk)} failed")
            i = j

        # Optionally set speed/accel/force once here if provided (wr_many)
        return make_ok({"done": True})
        

    elif cmd == "set":
        axis = int(obj["axis"])
        set_axis(axis,
                 pos_mm=obj.get("pos_mm"),
                 speed=obj.get("speed"),
                 accel=obj.get("accel"),
                 force=obj.get("force"))
        return make_ok({"axis": axis})
    

    elif cmd == "fb":
        fb = read_feedback_block()
        return make_ok(fb)

    elif cmd == "move_to":
        ok = move_to_mm(obj["targets_mm"],
                        speed=obj.get("speed", 60),
                        accel=obj.get("accel", 40),
                        force=obj.get("force", 80),
                        tol_mm=obj.get("tol_mm", 0.2),
                        timeout=obj.get("timeout", 6.0))
        return make_ok({"done": ok})

    elif cmd == "ping":
        return make_ok({"pong": True})

    return make_err("unknown cmd")

def main():
    # open Modbus
    if not client.connect():
        print("Failed to connect to hand on", HAND_PORT, file=sys.stderr)
        sys.exit(1)
    # open STM32 VCP
    try:
        ser = serial.Serial(STM32_PORT, STM32_BAUD, timeout=0.1)
    except Exception as e:
        print("Failed to open STM32 port:", e, file=sys.stderr)
        sys.exit(1)

    print("Bridge up. Listening for STM32 commands...")
    buf = b""
    try:
        while True:
            b = ser.read(1024)
            if b:
                buf += b
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        obj = json.loads(line.decode("utf-8"))
                        resp = handle_cmd(obj)
                    except Exception as e:
                        resp = make_err(str(e))
                    ser.write(resp.encode("utf-8"))
            else:
                time.sleep(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        client.close()

if __name__ == "__main__":
    main()
