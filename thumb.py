# test_thumb_flex_only.py
# Direct Modbus RTU test to move ONLY thumb flexion (Axis 1).
# Requires: pip install pymodbus==3.5.4 (or 3.x), pyserial

import time, sys
from pymodbus.client import ModbusSerialClient
from pymodbus.framer import FramerType

# --------- CONFIG ---------
PORT   = "COM5"      # <-- RS-485 adapter port to the hand
BAUD   = 115200
PARITY = "N"
STOP   = 1
DEV_ID = 1           # Modbus slave id

# You can tweak these if your hand uses different limits
A1_CLOSED_MM = 0.5    # thumb flex "closed" (small mm = more closed on your hand)
A1_OPEN_MM   = 9.0    # thumb flex "open"
A6_NEUTRAL   = 8.7    # opposition neutral so it won't rotate while testing flex

SPEED = 80
ACCEL = 60
FORCE = 80

# -------- Register map (per your hand) --------
HOME_REG       = 0x0100
HOME_STATE     = 0x0200
POS_REG_BASE   = 0x0101
FORCE_REG_BASE = 0x0107
SPEED_REG_BASE = 0x010D
ACCEL_REG_BASE = 0x0113

POS_FB_BASE    = 0x0207
SPEED_FB_BASE  = 0x020D
CURR_FB_BASE   = 0x0213

AXES = 6

# -------- Helpers for pymodbus 2.x vs 3.x 'unit'/'device_id' --------
def _rd(client, addr, count):
    try:
        return client.read_holding_registers(address=addr, count=count, device_id=DEV_ID)
    except TypeError:
        return client.read_holding_registers(address=addr, count=count, unit=DEV_ID)

def _wr(client, addr, value):
    try:
        return client.write_register(address=addr, value=value, device_id=DEV_ID)
    except TypeError:
        return client.write_register(address=addr, value=value, unit=DEV_ID)

def _wr_regs(client, addr, values):
    try:
        return client.write_registers(address=addr, values=values, device_id=DEV_ID)
    except TypeError:
        return client.write_registers(address=addr, values=values, unit=DEV_ID)

def u16_to_s16(v): return v - 0x10000 if v >= 0x8000 else v
def parse_pos(raw):  return None if raw == 0xFFFF else raw * 0.01
def parse_spd(raw):  return None if raw == 0xFFFF else max(0.0, min(100.0, raw / 10.0))
def parse_cur(raw):  return None if raw == 0xFFFF else u16_to_s16(raw)

def read_feedback_block(client):
    pos = _rd(client, POS_FB_BASE,   AXES)
    spd = _rd(client, SPEED_FB_BASE, AXES)
    cur = _rd(client, CURR_FB_BASE,  AXES)
    if pos.isError() or spd.isError() or cur.isError():
        raise RuntimeError("feedback read error")
    return {
        "pos_mm":     [parse_pos(v) for v in pos.registers],
        "speed_pct":  [parse_spd(v) for v in spd.registers],
        "current_mA": [parse_cur(v) for v in cur.registers],
    }

def wait_homing(client, timeout=20.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        r = _rd(client, HOME_STATE, 1)
        if not r.isError():
            s = r.registers[0]
            if all(((s >> (2*i)) & 0b11) == 0b01 for i in range(AXES)):
                return True
        time.sleep(0.1)
    return False

def set_motion_params(client, speed=SPEED, accel=ACCEL, force=FORCE):
    spd = [int(speed)] * AXES
    acc = [int(accel)] * AXES
    frc = [int(force)] * AXES
    if _wr_regs(client, SPEED_REG_BASE, spd).isError():  raise RuntimeError("speed write failed")
    if _wr_regs(client, ACCEL_REG_BASE, acc).isError():  raise RuntimeError("accel write failed")
    if _wr_regs(client, FORCE_REG_BASE, frc).isError():  raise RuntimeError("force write failed")

def set_axis_mm(client, axis, mm):
    idx = axis - 1
    raw = int(round(mm * 100))
    if _wr(client, POS_REG_BASE + idx, raw).isError():
        raise RuntimeError(f"pos write failed axis {axis}")

def go_and_print(client, axis, mm, settle_s=0.6):
    set_axis_mm(client, axis, mm)
    t0 = time.time()
    while time.time() - t0 < settle_s:
        time.sleep(0.05)
    fb = read_feedback_block(client)
    p = fb["pos_mm"][axis-1]
    c = fb["current_mA"][axis-1]
    print(f"Axis{axis} → cmd {mm:.2f} mm | fb pos={p:.2f} mm current={c} mA")

def main():
    client = ModbusSerialClient(
        port=PORT, framer=FramerType.RTU, baudrate=BAUD,
        bytesize=8, parity=PARITY, stopbits=STOP, timeout=1.2,
    )
    assert client.connect(), f"Failed to open {PORT}"

    try:
        # 1) Home CLOSED so small mm = closed
        print("Homing (closed)…")
        _wr(client, HOME_REG, 0x0555)
        if not wait_homing(client, timeout=20.0):
            print("WARNING: homing not confirmed; continuing.")

        # 2) Motion params
        set_motion_params(client, speed=SPEED, accel=ACCEL, force=FORCE)

        # 3) Park opposition (Axis 6) at neutral so thumb won't rotate during flex tests
        print(f"Parking Axis6 (opposition) at {A6_NEUTRAL:.2f} mm …")
        go_and_print(client, axis=6, mm=A6_NEUTRAL)

        # 4) Move only Axis 1 (thumb flex)
        print("\n--- Thumb FLEX test (Axis1) ---")
        print("Opening thumb (larger mm)…")
        go_and_print(client, axis=1, mm=A1_OPEN_MM)

        print("Closing thumb (smaller mm)…")
        go_and_print(client, axis=1, mm=A1_CLOSED_MM)

        # Optional: small sweep to see response
        print("\nSweep Axis1 open→close→open")
        for mm in [A1_OPEN_MM, 6.0, 3.0, A1_CLOSED_MM, 3.0, 6.0, A1_OPEN_MM]:
            go_and_print(client, axis=1, mm=mm)
            time.sleep(0.25)

        print("\nDone.")
    finally:
        client.close()

if __name__ == "__main__":
    main()
