# jog_thumb_axis1.py
import time, sys
from pymodbus.client import ModbusSerialClient
from pymodbus.framer import FramerType

PORT, BAUD, DEV_ID = "COM5", 115200, 1

HOME_REG       = 0x0100
POS_REG_BASE   = 0x0101
FORCE_REG_BASE = 0x0107
SPEED_REG_BASE = 0x010D
ACCEL_REG_BASE = 0x0113
POS_FB_BASE    = 0x0207

def rd(c,a,n=1): return c.read_holding_registers(address=a,count=n,device_id=DEV_ID)
def wr(c,a,v):   return c.write_register(address=a,value=v,device_id=DEV_ID)

def main():
    c = ModbusSerialClient(port=PORT, framer=FramerType.RTU, baudrate=BAUD, timeout=1.0)
    assert c.connect(), "serial open failed"

    # home closed
    wr(c, HOME_REG, 0x0555)
    time.sleep(1.5)

    # high force/safe speed on A1 only
    axis = 1
    base = axis-1
    wr(c, SPEED_REG_BASE + base, 60)   # 60%
    wr(c, ACCEL_REG_BASE + base, 50)   # 50%
    wr(c, FORCE_REG_BASE + base, 95)   # 95% torque

    def move(mm):
        wr(c, POS_REG_BASE + base, int(round(mm*100)))
        time.sleep(0.6)
        f = rd(c, POS_FB_BASE, 6)
        p = f.registers[base]*0.01 if not f.isError() else None
        print(f"Target {mm:.2f} mm -> fb {p} mm")

    # Try a couple of positions across the span you use in firmware
    print("A1 bend test...")
    for mm in [1.0, 3.0, 6.0, 9.0, 6.0, 3.0, 1.0]:
        move(mm)

    c.close()

if __name__ == "__main__":
    main()
