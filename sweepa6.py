# sweep_a6_rom.py
import time
from pymodbus.client import ModbusSerialClient
from pymodbus.framer import FramerType

PORT="COM5"; BAUD=115200; DEV_ID=1
POS=0x0101; SPD=0x010D; ACC=0x0113; FRC=0x0107
PFB=0x0207; SFB=0x020D; CFB=0x0213

def rd(c,a,n=1):
    try: return c.read_holding_registers(address=a,count=n,device_id=DEV_ID)
    except TypeError: return c.read_holding_registers(address=a,count=n,unit=DEV_ID)
def wr(c,a,v):
    try: return c.write_register(address=a,value=v,device_id=DEV_ID)
    except TypeError: return c.write_register(address=a,value=v,unit=DEV_ID)

def s16(v): return v-0x10000 if v>=0x8000 else v
def ppos(v): return None if v==0xFFFF else v*0.01

def fb(c):
    p=rd(c,PFB,6).registers
    i=rd(c,CFB,6).registers
    return [ppos(x) for x in p], [s16(x) if x!=0xFFFF else None for x in i]

def settle(c, mm, a6=5, curr_th=180, tol=0.15, tmax=1.2):
    wr(c, SPD+a6, 40); wr(c, ACC+a6, 50); wr(c, FRC+a6, 90)
    wr(c, POS+a6, int(round(mm*100)))
    t0=time.time(); last=None
    while time.time()-t0 < tmax:
        pos, cur = fb(c)
        p, I = pos[a6], cur[a6]
        if p is None: time.sleep(0.05); continue
        if I is not None and I >= curr_th: return p, I, "current_limit"
        if last is None: last=(p,time.time())
        else:
            if time.time()-last[1] > 0.25 and abs(p-last[0]) < tol:
                return p, I, "settled"
            last=(p,time.time())
        time.sleep(0.05)
    pos, cur = fb(c)
    return pos[a6], cur[a6], "timeout"

def main():
    c=ModbusSerialClient(port=PORT, framer=FramerType.RTU, baudrate=BAUD, bytesize=8, parity="N", stopbits=1, timeout=1.2)
    assert c.connect(), "open failed"

    # Coarse outward sweep
    lo_guess, hi_guess = 0.5, 30.0
    step = 0.5
    print("Sweeping A6…")
    mins, maxs = [], []
    for mm in [lo_guess + i*step for i in range(int((hi_guess-lo_guess)/step)+1)]:
        p,I,why = settle(c, mm)
        print(f"  tgt={mm:5.2f} → pos={p:5.2f} mm, I={I} mA, {why}")
        if why=="current_limit": break
        maxs.append(p)

    # Return inward a bit to find lower stop (optional)
    for mm in reversed([lo_guess + i*step for i in range(8)]):
        p,I,why = settle(c, mm)
        print(f"  tgt={mm:5.2f} ← pos={p:5.2f} mm, I={I} mA, {why}")
        mins.append(p)

    a6_min = min(mins) if mins else None
    a6_max = max(maxs) if maxs else None
    print(f"\nA6 ROM estimate: min≈{a6_min:.2f} mm, max≈{a6_max:.2f} mm")
    c.close()

if __name__=="__main__":
    main()
