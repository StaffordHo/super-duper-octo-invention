# hand_control.py (PyModbus 3.11.3, Modbus RTU)
import time
from pymodbus.client import ModbusSerialClient
from pymodbus.framer import FramerType

# -------- Config --------
PORT   = "COM5"
BAUD   = 115200
PARITY = "N"     # try "E" if your device uses Even parity
STOP   = 1
DEV_ID = 1       # device address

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
def wait_homing():
    """Block until all 6 axes show 'initialized successfully'."""
    while True:
        r = rd(HOME_STATE, 1)
        if not r.isError():
            s = r.registers[0]
            if all(((s >> (2*i)) & 0b11) == 0b01 for i in range(6)):
                return
        time.sleep(0.1)

def home_all(mode="closed"):
    """mode: 'open' or 'closed'."""
    if mode == "open":
        val = 0x0AAA
    elif mode == "closed":
        val = 0x0555
    else:
        raise ValueError("mode must be 'open' or 'closed'")
    wr(HOME_REG, val)
    print(f"Homing ({mode})…")
    wait_homing()
    print("Homed.")

def set_axis_params(axis, pos=None, force=None, speed=None, accel=None):
    """pos in 0.01 mm units (e.g., 700 = 7.00 mm)."""
    if not (1 <= axis <= 6):
        raise ValueError("Axis must be 1..6")
    base = axis - 1
    if pos   is not None: wr(POS_REG_BASE   + base, int(pos))
    if force is not None: wr(FORCE_REG_BASE + base, int(force))
    if speed is not None: wr(SPEED_REG_BASE + base, int(speed))
    if accel is not None: wr(ACCEL_REG_BASE + base, int(accel))
    # small settle
    time.sleep(0.01)

def parse_speed(raw):
    """Device reports speed in 0.1% units; 0xFFFF = invalid."""
    if raw == 0xFFFF:
        return 0.0
    return max(0.0, min(100.0, raw / 10.0))

# --- helpers (add near your other helpers) ---
def u16_to_s16(v):
    """Unsigned 16-bit → signed 16-bit."""
    return v - 0x10000 if v >= 0x8000 else v

def parse_speed_u16(raw):
    """Speed in 0.1% units, 0xFFFF = invalid."""
    if raw == 0xFFFF:
        return None
    return max(0.0, min(100.0, raw / 10.0))

def parse_pos_u16(raw):
    """Position in 0.01 mm, 0xFFFF = invalid."""
    if raw == 0xFFFF:
        return None
    return raw * 0.01

def parse_curr_u16(raw):
    """Current as signed mA, 0xFFFF = invalid."""
    if raw == 0xFFFF:
        return None
    return u16_to_s16(raw)  # mA

# keep a module-level cache of last good values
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

        # hold-last-good to hide transient invalids
        lg = _last_good[f"Axis{i+1}"]
        if p is None: p = lg["pos"]
        if s is None: s = lg["speed"]
        if c is None: c = lg["current"]

        out[f"Axis{i+1}"] = {"pos": p, "speed": s, "current": c}
        _last_good[f"Axis{i+1}"] = out[f"Axis{i+1}"]

    return out


def move_axis_mm(axis, mm, force=100, speed=80, accel=50):
    """Convenience: send a single-axis move in mm."""
    set_axis_params(axis, pos=int(round(mm*100)), force=force, speed=speed, accel=accel)

# -------- Main quick-check --------
if __name__ == "__main__":
    assert client.connect(), "Failed to open serial port"

    try:
        # 1) Home (closed often required for motion)
        home_all("closed")

        # 2) Command Axis 1 to 7.00 mm @ 80/50/100
        pos_cmd = 700  # 7.00 mm in 0.01 mm units
        set_axis_params(axis=1, pos=pos_cmd, speed=80, accel=50, force=100)

        # 3) Echo control values we just wrote (Axis 1 only)
        pos_w  = rd(POS_REG_BASE,   6).registers[0]
        spd_w  = rd(SPEED_REG_BASE, 6).registers[0]
        frc_w  = rd(FORCE_REG_BASE, 6).registers[0]
        acc_w  = rd(ACCEL_REG_BASE, 6).registers[0]
        print(f"Ctrl echo Axis1: pos={pos_w} (→{pos_w*0.01:.2f}mm) speed={spd_w}% force={frc_w}% accel={acc_w}%")

        # 4) Stream feedback @ 10 Hz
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
