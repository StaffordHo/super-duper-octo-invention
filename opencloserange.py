# dump_home_extents.py  — produce STM32-ready HOME_*_MM arrays
# Works with PyModbus 3.x
import time, json, sys
from pymodbus.client import ModbusSerialClient
from pymodbus.framer import FramerType

# ---- Serial/Device config (edit as needed) ----
PORT   = "COM5"
BAUD   = 115200
PARITY = "N"
STOP   = 1
DEV_ID = 1

# ---- Register map (matches your bridge/hand_control) ----
HOME_REG     = 0x0100
HOME_STATE   = 0x0200

POS_FB_BASE  = 0x0207  # 6 regs (A1..A6)

# Helpers
def u16_to_s16(v): return v - 0x10000 if v >= 0x8000 else v
def parse_pos_u16(raw):   return None if raw == 0xFFFF else raw * 0.01

def rd(client, addr, n=1):
    return client.read_holding_registers(address=addr, count=n, device_id=DEV_ID)

def wr(client, addr, val):
    return client.write_register(address=addr, value=val, device_id=DEV_ID)

def wait_homing(client, timeout=20.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        r = rd(client, HOME_STATE, 1)
        if not r.isError():
            s = r.registers[0]
            # 0b01 per axis = "initialized successfully"
            if all(((s >> (2*i)) & 0b11) == 0b01 for i in range(6)):
                return True
        time.sleep(0.1)
    return False

def read_positions_mm(client):
    r = rd(client, POS_FB_BASE, 6)
    if r.isError():
        raise RuntimeError("Failed reading position feedback.")
    return [parse_pos_u16(v) for v in r.registers]

def do_home(client, mode):
    if mode not in ("closed","open"):
        raise ValueError("mode must be 'closed' or 'open'")
    wr(client, HOME_REG, 0x0555 if mode=="closed" else 0x0AAA)
    if not wait_homing(client, timeout=20.0):
        print(f"[WARN] homing({mode}) not confirmed, continuing…", file=sys.stderr)
    # small settle
    time.sleep(0.3)
    # grab multiple samples to be safe
    vals = []
    for _ in range(4):
        pos = read_positions_mm(client)
        vals.append(pos)
        time.sleep(0.08)
    # average ignoring None
    out = []
    for i in range(6):
        nums = [x[i] for x in vals if x[i] is not None]
        out.append(sum(nums)/len(nums) if nums else None)
    return out

def main():
    client = ModbusSerialClient(
        port=PORT, framer=FramerType.RTU, baudrate=BAUD,
        bytesize=8, parity=PARITY, stopbits=STOP, timeout=1.2
    )
    assert client.connect(), "Failed to open serial port"

    try:
        closed_mm = do_home(client, "closed")
        open_mm   = do_home(client, "open")

        # Pretty print arrays in STM32 C format
        def fmt(vals):
            return ", ".join(f"{(v if v is not None else 0.0):.2f}f" for v in vals)

        print("\n// === Paste into your STM32 app.c ===")
        print("// Axis order: [ThumbFlex, Index, Middle, Ring, Pinky, ThumbOpposition]")
        print(f"static const float HOME_CLOSED_MM[6] = {{ {fmt(closed_mm)} }};")
        print(f"static const float HOME_OPEN_MM[6]   = {{ {fmt(open_mm)} }};")
        print("// ====================================\n")

        # Also emit JSON for record
        data = {
            "axis_labels": ["A1_ThumbFlex","A2_Index","A3_Middle","A4_Ring","A5_Pinky","A6_ThumbOpp"],
            "home_closed_mm": closed_mm,
            "home_open_mm": open_mm
        }
        with open("home_extents.json","w") as f:
            json.dump(data, f, indent=2)
        print("Wrote home_extents.json")
    finally:
        client.close()

if __name__ == "__main__":
    main()
