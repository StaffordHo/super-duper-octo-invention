# probe_all_ports.py — PyModbus 3.11.3 “find the device” scanner
import time
from pymodbus.client import ModbusSerialClient
from pymodbus.framer import FramerType
from serial.tools import list_ports

TEST_ADDRS = [0x0200, 0x0100, 0x0000]   # likely-safe holding registers
BAUDS      = [115200, 57600, 38400, 19200, 9600]
PARITIES   = ["N", "E", "O"]            # None, Even, Odd
STOPBITS   = [1, 2]
DEVICE_IDS = list(range(1, 33))         # scan 1..32 first to stay fast

ports = [p.device for p in list_ports.comports()]
if not ports:
    print("No serial ports found. Plug in the USB-RS485 adapter.")
    raise SystemExit(1)
print("Scanning ports:", ports)

def try_once(port, baud, parity, stop, dev, addr):
    client = ModbusSerialClient(
        port=port, framer=FramerType.RTU,
        baudrate=baud, bytesize=8, parity=parity, stopbits=stop,
        timeout=1.5,
    )
    if not client.connect():
        return False
    try:
        rr = client.read_holding_registers(address=addr, count=1, device_id=dev)
        ok = (not rr.isError())
        if ok:
            print(f"✅ PORT={port} BAUD={baud} PARITY={parity} STOP={stop} ID={dev} "
                  f"ADDR=0x{addr:04X} → {rr.registers[0]}")
        return ok
    except Exception:
        return False
    finally:
        time.sleep(0.05)
        client.close()

for port in ports:
    for b in BAUDS:
        for p in PARITIES:
            for s in STOPBITS:
                for d in DEVICE_IDS:
                    for a in TEST_ADDRS:
                        if try_once(port, b, p, s, d, a):
                            print(f"\nUse these in your main script → port='{port}', baudrate={b}, "
                                  f"parity='{p}', stopbits={s}, device_id={d}\n")
                            raise SystemExit(0)

print("\nNo responses found.")
print("Next steps:")
print("- Swap RS-485 A/B and re-run.")
print("- Add a GND wire adapter GND ↔ device 0V and re-run.")
print("- Verify the device pins are RS-485 (not CAN/RS-232/TTL).")
print("- Try a short cable and add 120 Ω between A and B at the hand.")
