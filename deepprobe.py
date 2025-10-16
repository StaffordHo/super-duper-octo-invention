# deep_probe_hand.py
# pip install pymodbus pyserial
import time
from pymodbus.client import ModbusSerialClient
from pymodbus.framer import FramerType

PORT, BAUD = "COM5", 115200
PARITY, STOP = "N", 1

# Map from your code
HOME_REG       = 0x0100
HOME_STATE     = 0x0200
POS_REG_BASE   = 0x0101
FORCE_REG_BASE = 0x0107
SPEED_REG_BASE = 0x010D
ACCEL_REG_BASE = 0x0113
POS_FB_BASE    = 0x0207
CURR_FB_BASE   = 0x0213

def u16_to_s16(v): return v - 0x10000 if v >= 0x8000 else v
def parse_pos(v):  return None if v == 0xFFFF else v * 0.01
def parse_cur(v):  return None if v == 0xFFFF else u16_to_s16(v)

def rd(c, addr, n=1, dev_id=1):
    try:
        return c.read_holding_registers(address=addr, count=n, device_id=dev_id)
    except TypeError:
        return c.read_holding_registers(address=addr, count=n, unit=dev_id)

def wr(c, addr, val, dev_id=1):
    try:
        return c.write_register(address=addr, value=val, device_id=dev_id)
    except TypeError:
        return c.write_register(address=addr, value=val, unit=dev_id)

def wrs(c, addr, vals, dev_id=1):
    try:
        return c.write_registers(address=addr, values=vals, device_id=dev_id)
    except TypeError:
        return c.write_registers(address=addr, values=vals, unit=dev_id)

def try_id(c, dev_id):
    print(f"\n=== Probing slave ID {dev_id} ===")
    r = rd(c, HOME_STATE, 1, dev_id)
    if r.isError():
        print("  HOME_STATE read error")
        return False
    s = r.registers[0]
    flags = [((s >> (2*i)) & 0b11) for i in range(6)]
    #           ↓ no trailing space in the format spec
    print(f"  HOME_STATE raw=0x{s:04X} -> per-axis flags: {flags}")
    return True

def home_closed(c, dev_id):
    print("  Homing CLOSED…")
    r = wr(c, HOME_REG, 0x0555, dev_id)
    if r.isError():
        print("  write HOME_REG failed")
        return False
    time.sleep(1.0)
    # Poll a bit
    for _ in range(20):
        r = rd(c, HOME_STATE, 1, dev_id)
        if not r.isError():
            s = r.registers[0]
            if all(((s >> (2*i)) & 0b11) == 0b01 for i in range(6)):
                print("  Homed OK")
                return True
        time.sleep(0.1)
    print("  Homing not confirmed (continuing anyway)")
    return True

def set_motion(c, dev_id, sp=80, ac=60, fo=95):
    print(f"  Setting speed={sp} accel={ac} force={fo} for all axes")
    for base, val in [(SPEED_REG_BASE, sp),(ACCEL_REG_BASE, ac),(FORCE_REG_BASE, fo)]:
        r = wrs(c, base, [int(val)]*6, dev_id)
        if r.isError():
            print(f"  write @0x{base:04X} failed")

def read_fb(c, dev_id):
    p = rd(c, POS_FB_BASE, 6, dev_id)
    i = rd(c, CURR_FB_BASE, 6, dev_id)
    if p.isError() or i.isError(): return None
    pos = [parse_pos(x) for x in p.registers]
    cur = [parse_cur(x) for x in i.registers]
    return pos, cur

def echo_ctrl_positions(c, dev_id):
    r = rd(c, POS_REG_BASE, 6, dev_id)
    if r.isError(): return None
    return r.registers

def step_axis(c, dev_id, axis, mm):
    # write command position (0.01 mm units)
    raw = int(round(mm*100))
    r = wr(c, POS_REG_BASE + (axis-1), raw, dev_id)
    if r.isError():
        print(f"    write Axis{axis} cmd failed")
        return False
    time.sleep(0.6)
    ctrl = echo_ctrl_positions(c, dev_id)
    fb   = read_fb(c, dev_id)
    print(f"    Axis{axis} cmd→{mm:.2f} mm | ctrl_echo={ctrl} | fb={fb}")
    return True

def main():
    c = ModbusSerialClient(port=PORT, framer=FramerType.RTU,
                           baudrate=BAUD, bytesize=8, parity=PARITY,
                           stopbits=STOP, timeout=1.2)
    assert c.connect(), f"Failed to open {PORT}"

    # 1) Find a responding slave id
    good_ids = []
    for dev_id in range(1, 8):
        if try_id(c, dev_id):
            good_ids.append(dev_id)
    if not good_ids:
        print("\nNo responding slave IDs on this port. Check wiring/adapter/baud/parity.")
        return
    print("\nResponding IDs:", good_ids)

    # Use the first responding ID for motion tests
    dev_id = good_ids[0]
    home_closed(c, dev_id)
    set_motion(c, dev_id)

    pos0, cur0 = read_fb(c, dev_id) or (None, None)
    print("  Initial FB:", pos0, cur0)

    print("\n=== Command a BIG move on each axis (one at a time) ===")
    # Aggressive but safe-ish test values; adjust if needed
    targets = {
        1: [ 2.0, 10.0, 14.0,  2.0],  # likely thumb flex
        2: [ 2.0, 12.0, 18.0,  2.0],
        3: [ 2.0, 12.0, 18.0,  2.0],
        4: [ 2.0, 12.0, 18.0,  2.0],
        5: [ 2.0, 12.0, 18.0,  2.0],
        6: [ 2.0, 20.0, 32.0,  2.0],  # often opposition (may be inactive on your unit)
    }
    for ax in range(1, 7):
        print(f"\n-- Axis {ax} sweep --")
        for mm in targets[ax]:
            step_axis(c, dev_id, ax, mm)

    c.close()

if __name__ == "__main__":
    main()
