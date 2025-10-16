# rehome_and_test_thumb.py
import time, sys
from pymodbus.client import ModbusSerialClient
from pymodbus.framer import FramerType

PORT="COM5"; BAUD=115200; DEV_ID=1
HOME_REG=0x0100; HOME_STATE=0x0200
POS_REG_BASE=0x0101; SPEED_REG_BASE=0x010D; ACCEL_REG_BASE=0x0113; FORCE_REG_BASE=0x0107
POS_FB_BASE=0x0207; CURR_FB_BASE=0x0213

def rd(c, addr, n=1):
    try: return c.read_holding_registers(address=addr, count=n, device_id=DEV_ID)
    except TypeError: return c.read_holding_registers(address=addr, count=n, unit=DEV_ID)

def wr(c, addr, val):
    try: return c.write_register(address=addr, value=val, device_id=DEV_ID)
    except TypeError: return c.write_register(address=addr, value=val, unit=DEV_ID)

def wr_regs(c, addr, vals):
    try: return c.write_registers(address=addr, values=vals, device_id=DEV_ID)
    except TypeError: return c.write_registers(address=addr, values=vals, unit=DEV_ID)

def decode_home_state(s):
    return [((s >> (2*i)) & 0b11) for i in range(6)]  # A1..A6

def parse_pos(v):  return None if v==0xFFFF else v*0.01
def u16_to_s16(v): return v-0x10000 if v>=0x8000 else v
def parse_cur(v):  return None if v==0xFFFF else u16_to_s16(v)

def wait_homed(c, timeout=20.0):
    t0=time.time()
    while time.time()-t0<timeout:
        r=rd(c, HOME_STATE, 1)
        if not r.isError():
            flags=decode_home_state(r.registers[0])
            print("HOME_STATE:", flags, end="\r")
            if all(f==1 for f in flags): 
                print("\nHomed OK.")
                return True
        time.sleep(0.1)
    print("\nHoming timed out.")
    return False

def main(mode="closed"):
    c = ModbusSerialClient(port=PORT, framer=FramerType.RTU, baudrate=BAUD, bytesize=8, parity="N", stopbits=1, timeout=1.2)
    assert c.connect(), "Could not open port."

    # 1) Home
    val = 0x0555 if mode=="closed" else 0x0AAA
    print(f"Homing ({mode})…")
    wr(c, HOME_REG, val)
    if not wait_homed(c):
        # show which axes are not ready
        r=rd(c, HOME_STATE,1)
        if not r.isError(): print("Final HOME_STATE:", decode_home_state(r.registers[0]))
        sys.exit(2)

    # 2) Set generous but safe motion params for all axes
    wr_regs(c, SPEED_REG_BASE, [80]*6)
    wr_regs(c, ACCEL_REG_BASE, [60]*6)
    wr_regs(c, FORCE_REG_BASE, [90]*6)

    # 3) Tiny jog test for A1 and A6
    def jog(axis, mm_list):
        base = axis-1
        for mm in mm_list:
            print(f"Axis{axis} → {mm:.2f} mm")
            wr(c, POS_REG_BASE+base, int(round(mm*100)))
            time.sleep(0.6)
            pf = rd(c, POS_FB_BASE, 6); cf = rd(c, CURR_FB_BASE, 6)
            if pf.isError() or cf.isError(): 
                print("  fb error"); continue
            p = parse_pos(pf.registers[base]); cur = parse_cur(cf.registers[base])
            print(f"  fb: pos={p:.2f} mm, curr={cur} mA")

    print("\nTesting thumb bend (Axis1) small moves:")
    jog(1, [2.0, 5.0, 8.0, 5.0, 2.0])   # adjust span as needed

    print("\nTesting thumb opposition (Axis6) small moves:")
    jog(6, [2.0, 8.0, 16.0, 8.0, 2.0])

    c.close()

if __name__=="__main__":
    # try both if one fails: python rehome_and_test_thumb.py
    try:
        main("closed")
    except Exception as e:
        print("Closed homing try failed:", e)
    print("\n--- Now try homing open ---\n")
    main("open")
