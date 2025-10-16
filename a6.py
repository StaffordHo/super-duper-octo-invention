# probe_A6.py — deep check on Axis6 (thumb opposition)
import time
from pymodbus.client import ModbusSerialClient
from pymodbus.framer import FramerType

PORT="COM5"; BAUD=115200; DEV_ID=1
HOME_STATE=0x0200
POS_REG_BASE=0x0101; SPEED_REG_BASE=0x010D; ACCEL_REG_BASE=0x0113; FORCE_REG_BASE=0x0107
POS_FB_BASE=0x0207;  SPEED_FB_BASE=0x020D; CURR_FB_BASE=0x0213

def rd(c,a,n=1):
    try: return c.read_holding_registers(address=a,count=n,device_id=DEV_ID)
    except TypeError: return c.read_holding_registers(address=a,count=n,unit=DEV_ID)
def wr(c,a,v):
    try: return c.write_register(address=a,value=v,device_id=DEV_ID)
    except TypeError: return c.write_register(address=a,value=v,unit=DEV_ID)
def wrs(c,a,vals):
    try: return c.write_registers(address=a,values=vals,device_id=DEV_ID)
    except TypeError: return c.write_registers(address=a,values=vals,unit=DEV_ID)

def s16(v): return v-0x10000 if v>=0x8000 else v
def ppos(v): return None if v==0xFFFF else v*0.01
def pspd(v): return None if v==0xFFFF else max(0.0, min(100.0, v/10.0))
def pcur(v): return None if v==0xFFFF else s16(v)

def dump_ctrl(c):
    pos=rd(c,POS_REG_BASE,6).registers
    spd=rd(c,SPEED_REG_BASE,6).registers
    acc=rd(c,ACCEL_REG_BASE,6).registers
    frc=rd(c,FORCE_REG_BASE,6).registers
    print("CTRL  pos[x100]:", pos)
    print("      speed[%] :", spd)
    print("      accel[%] :", acc)
    print("      force[%] :", frc)

def dump_fb(c):
    pf=rd(c,POS_FB_BASE,6).registers
    sf=rd(c,SPEED_FB_BASE,6).registers
    cf=rd(c,CURR_FB_BASE,6).registers
    print("FB    pos[mm] :", [ppos(x) for x in pf])
    print("      spd[%]  :", [pspd(x) for x in sf])
    print("      curr[mA]:", [pcur(x) for x in cf])

def jog_a6(c, mm):
    # set strong params for A6 only
    a6=5
    wr(c, SPEED_REG_BASE+a6, 80)
    wr(c, ACCEL_REG_BASE+a6, 60)
    wr(c, FORCE_REG_BASE+a6, 95)
    wr(c, POS_REG_BASE+a6, int(round(mm*100)))
    time.sleep(0.6)
    pf=rd(c,POS_FB_BASE,6).registers
    cf=rd(c,CURR_FB_BASE,6).registers
    print(f"Cmd A6 -> {mm:.2f} mm  |  fb_pos={ppos(pf[a6])} mm, I={pcur(cf[a6])} mA")

def main():
    c=ModbusSerialClient(port=PORT, framer=FramerType.RTU, baudrate=BAUD, bytesize=8, parity="N", stopbits=1, timeout=1.2)
    assert c.connect(), "open failed"

    # Show current control/feedback
    print("=== BEFORE ===")
    dump_ctrl(c); dump_fb(c)

    # Try a few widely separated targets
    for mm in [0.8, 4.0, 10.0, 18.0, 28.0, 10.0, 2.0]:
        jog_a6(c, mm)

    print("\n=== AFTER ===")
    dump_ctrl(c); dump_fb(c)
    c.close()

if __name__=="__main__":
    main()
