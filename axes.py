# sweep_all_axes.py
# pip install pymodbus pyserial
import time
from pymodbus.client import ModbusSerialClient
from pymodbus.framer import FramerType

PORT, BAUD, DEV_ID = "COM5", 115200, 1

HOME_REG     = 0x0100
HOME_STATE   = 0x0200
POS_REG_BASE   = 0x0101
FORCE_REG_BASE = 0x0107
SPEED_REG_BASE = 0x010D
ACCEL_REG_BASE = 0x0113
POS_FB_BASE    = 0x0207
CURR_FB_BASE   = 0x0213

def rd(c,a,n=1): return c.read_holding_registers(address=a,count=n,device_id=DEV_ID)
def wr(c,a,v):   return c.write_register(address=a,value=v,device_id=DEV_ID)
def wrs(c,a,vals): return c.write_registers(address=a,values=vals,device_id=DEV_ID)

def u16_to_s16(v): return v-0x10000 if v>=0x8000 else v
def ppos(v):  return None if v==0xFFFF else v*0.01
def pcur(v):  return None if v==0xFFFF else u16_to_s16(v)

def home(c, mode):
    wr(c, HOME_REG, 0x0555 if mode=="closed" else 0x0AAA)
    time.sleep(1.2)
    st = rd(c, HOME_STATE, 1)
    s  = st.registers[0] if not st.isError() else 0
    flags = [((s>>(2*i))&0b11) for i in range(6)]
    print(f"HOME({mode}): flags per axis =", flags)
    return flags

def set_dyn(c, speed=60, accel=50, force=95):
    wrs(c, SPEED_REG_BASE, [speed]*6)
    wrs(c, ACCEL_REG_BASE, [accel]*6)
    wrs(c, FORCE_REG_BASE, [force]*6)

def fb(c):
    p = rd(c, POS_FB_BASE, 6); i= rd(c, CURR_FB_BASE, 6)
    if p.isError() or i.isError(): return None
    return [ppos(x) for x in p.registers], [pcur(x) for x in i.registers]

def move(c, axis, mm, dwell=0.7):
    wr(c, POS_REG_BASE+(axis-1), int(round(mm*100)))
    time.sleep(dwell)
    pos, cur = fb(c) or (None, None)
    if pos:
        print(f"  Axis{axis} → {mm:5.2f} mm | fb={pos[axis-1]} mm | I={cur[axis-1]} mA")

def main():
    c = ModbusSerialClient(port=PORT, framer=FramerType.RTU, baudrate=BAUD, timeout=1.2)
    assert c.connect(), "open COM failed"

    home(c, "closed")
    set_dyn(c, speed=60, accel=50, force=95)

    # Safe-ish spans; you can increase once you see motion
    spans = {
        1: (0.5, 14.0),  # likely thumb flex
        2: (0.5, 18.0),
        3: (0.5, 18.0),
        4: (0.5, 18.0),
        5: (0.5, 18.0),
        6: (0.5, 32.0),  # often opposition; may be dead on your unit
    }

    for ax in range(1,7):
        lo, hi = spans[ax]
        print(f"\n=== Axis {ax} sweep {lo} → {hi} → {lo} ===")
        for mm in [lo, (lo+hi)*0.33, (lo+hi)*0.66, hi, (lo+hi)*0.66, (lo+hi)*0.33, lo]:
            move(c, ax, mm)

    c.close()

if __name__ == "__main__":
    main()
