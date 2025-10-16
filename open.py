 # hand_control_open.py  (PyModbus 3.11.3, Modbus RTU)
import time
from pymodbus.client import ModbusSerialClient
from pymodbus.framer import FramerType

# -------- Config --------
PORT   = "COM5"
BAUD   = 115200
PARITY = "N"
STOP   = 1
DEV_ID = 1

# -------- Register Map --------
HOME_REG     = 0x0100
HOME_STATE   = 0x0200

POS_REG_BASE   = 0x0101
FORCE_REG_BASE = 0x0107
SPEED_REG_BASE = 0x010D
ACCEL_REG_BASE = 0x0113

POS_FB_BASE    = 0x0207
SPEED_FB_BASE  = 0x020D
CURR_FB_BASE   = 0x0213

# -------- Client --------
client = ModbusSerialClient(
    port=PORT,
    framer=FramerType.RTU,
    baudrate=BAUD,
    bytesize=8,
    parity=PARITY,
    stopbits=STOP,
    timeout=1.2,
)

def rd(addr, n=1):
    return client.read_holding_registers(address=addr, count=n, device_id=DEV_ID)

def wr(addr, val):
    return client.write_register(address=addr, value=val, device_id=DEV_ID)

# -------- Helpers --------
def wait_homing(timeout=20.0):
    """Block until all 6 axes show 'initialized successfully'."""
    t0 = time.time()
    while time.time() - t0 < timeout:
        r = rd(HOME_STATE, 1)
        if not r.isError():
            s = r.registers[0]
            if all(((s >> (2*i)) & 0b11) == 0b01 for i in range(6)):
                return True
        time.sleep(0.1)
    return False

def home_all(mode="open"):
    """mode: 'open' or 'closed'."""
    if mode == "open":
        val = 0x0AAA
    elif mode == "closed":
        val = 0x0555
    else:
        raise ValueError("mode must be 'open' or 'closed'")
    wr(HOME_REG, val)
    print(f"Homing ({mode})…")
    ok = wait_homing()
    print("Homed." if ok else "Homing timed out.")
    return ok

def set_axis_params(axis, pos=None, force=None, speed=None, accel=None):
    """pos in 0.01 mm units (e.g., 700 = 7.00 mm)."""
    if not (1 <= axis <= 6):
        raise ValueError("Axis must be 1..6")
    base = axis - 1
    if pos   is not None: wr(POS_REG_BASE   + base, int(pos))
    if force is not None: wr(FORCE_REG_BASE + base, int(force))
    if speed is not None: wr(SPEED_REG_BASE + base, int(speed))
    if accel is not None: wr(ACCEL_REG_BASE + base, int(accel))
    time.sleep(0.002)

def u16_to_s16(v): return v - 0x10000 if v >= 0x8000 else v

def parse_speed_u16(raw): return None if raw == 0xFFFF else max(0.0, min(100.0, raw / 10.0))
def parse_pos_u16(raw):   return None if raw == 0xFFFF else raw * 0.01
def parse_curr_u16(raw):  return None if raw == 0xFFFF else u16_to_s16(raw)

_last_good = {f"Axis{i+1}": {"pos": None, "speed": None, "current": None} for i in range(6)}

def read_feedback():
    pos_resp = rd(POS_FB_BASE,   6)
    spd_resp = rd(SPEED_FB_BASE, 6)
    cur_resp = rd(CURR_FB_BASE,  6)
    if pos_resp.isError() or spd_resp.isError() or cur_resp.isError():
        return None

    pos_raw = pos_resp.registers
    spd_raw = spd_resp.registers
    cur_raw = cur_resp.registers

    out = {}
    for i in range(6):
        p = parse_pos_u16(pos_raw[i])
        s = parse_speed_u16(spd_raw[i])
        c = parse_curr_u16(cur_raw[i])
        lg = _last_good[f"Axis{i+1}"]
        if p is None: p = lg["pos"]
        if s is None: s = lg["speed"]
        if c is None: c = lg["current"]
        out[f"Axis{i+1}"] = {"pos": p, "speed": s, "current": c}
        _last_good[f"Axis{i+1}"] = out[f"Axis{i+1}"]
    return out

def move_axis_mm(axis, mm, force=90, speed=80, accel=60):
    set_axis_params(axis, pos=int(round(mm*100)), force=force, speed=speed, accel=accel)

def wait_until_reached(targets_mm, tol_mm=0.3, timeout=6.0):
    """targets_mm: list/tuple of 6 floats (mm). None → ignore that axis."""
    t0 = time.time()
    while time.time() - t0 < timeout:
        fb = read_feedback()
        if not fb:
            time.sleep(0.05)
            continue
        done = True
        for i, tgt in enumerate(targets_mm):
            if tgt is None:
                continue
            pos = fb[f"Axis{i+1}"]["pos"]
            if pos is None or abs(pos - tgt) > tol_mm:
                done = False
                break
        if done:
            return True
        time.sleep(0.08)
    return False

# ======= FULL-OPEN POSE =======
# Axis map (per your setup):
# A1: Thumb flex    — large mm = more extended (open)
# A2: Index flex
# A3: Middle flex
# A4: Ring flex
# A5: Pinky flex
# A6: Thumb opposition/base — large mm = away from palm/index (open)
#
# Tune these to your measured ROM later. These are generous but safe defaults.
OPEN_MM = [
    20.0,  # A1 thumb flex (more straight)
    16.0,  # A2 index
    16.0,  # A3 middle
    16.0,  # A4 ring
    16.0,  # A5 pinky
    32.0,  # A6 thumb opposition (away/across → open)
]

def open_hand_full(speed=80, accel=60, force=90, tol_mm=0.3, timeout=6.0, thumb_boost=True):
    """Drive all axes to an 'open' pose. thumb_boost nudges A1 & A6 first for snappier thumb."""
    # set motion params (each axis)
    for ax in range(1, 7):
        set_axis_params(ax, speed=speed, accel=accel, force=force)

    # optionally move thumb first (feels more responsive visually)
    if thumb_boost:
        move_axis_mm(6, OPEN_MM[5], speed=speed, accel=accel, force=force)  # opposition
        time.sleep(0.12)
        move_axis_mm(1, OPEN_MM[0], speed=speed, accel=accel, force=force)  # thumb flex
        time.sleep(0.10)

    # then broadcast all axes to OPEN_MM
    for ax in range(1, 7):
        move_axis_mm(ax, OPEN_MM[ax-1], speed=speed, accel=accel, force=force)

    ok = wait_until_reached(OPEN_MM, tol_mm=tol_mm, timeout=timeout)
    return ok

# -------- Main --------
if __name__ == "__main__":
    assert client.connect(), "Failed to open serial port"

    try:
        # Try homing OPEN; if the device requires CLOSED first, fall back.
        if not home_all("open"):
            print("Retrying with closed homing, then commanding open pose…")
            home_all("closed")

        # Command full-open pose (thumb emphasized)
        ok = open_hand_full(speed=85, accel=65, force=95, tol_mm=0.3, timeout=7.0, thumb_boost=True)
        print("Open pose reached." if ok else "Timed out reaching open pose.")

        # Stream feedback @ 10 Hz so you can verify thumb especially
        while True:
            fb = read_feedback()
            if not fb:
                print("Feedback read error.")
                break

            def fmt(ax):
                v = fb[ax]
                p = f"{v['pos']:.2f}mm"   if v['pos']   is not None else "—"
                s = f"{v['speed']:.1f}%"  if v['speed'] is not None else "—"
                c = f"{v['current']}mA"   if v['current'] is not None else "—"
                return f"{ax}: P={p} S={s} I={c}"

            print(" | ".join(fmt(f"Axis{i+1}") for i in range(6)))
            time.sleep(0.1)  # 10 Hz

    except KeyboardInterrupt:
        print("Stopping…")
    finally:
        client.close()
