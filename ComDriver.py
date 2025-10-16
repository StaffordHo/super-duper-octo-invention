from pymodbus.client import ModbusSerialClient
import time

# RS485 / Modbus RTU client
client = ModbusSerialClient(
    #method='rtu',
    port='COM3',       # Change this to your port, e.g. '/dev/ttyUSB0'
    baudrate=115200,
    bytesize=8,
    parity='N',
    stopbits=1,
    timeout=0.2
)

# Connect
# if not client.connect():
#     print("Failed to connect to DH 5-6 hand")
#     exit(1)

SLAVE_ID = 1  # Default ID for right hand

# -------------------------------
# Register Map
# -------------------------------

# Homing
HOME_REG = 0x0100
HOME_STATE = 0x0200

# Control Registers
POS_REG_BASE   = 0x0101
FORCE_REG_BASE = 0x0107
SPEED_REG_BASE = 0x010D
ACCEL_REG_BASE = 0x0113

# Feedback Registers
POS_FB_BASE    = 0x0207
SPEED_FB_BASE  = 0x020D
CURR_FB_BASE   = 0x0213

# -------------------------------
# Functions
# -------------------------------

def home_all(mode="open"):
    """Send homing command and block until all axes are initialized."""
    if mode == "open":
        value = 0x0AAA  # Open homing
    elif mode == "closed":
        value = 0x0555  # Closed homing
    else:
        raise ValueError("mode must be 'open' or 'closed'")

    client.write_register(HOME_REG, value, device_id=SLAVE_ID)
    print(f"Homing ({mode}) command sent. Waiting for completion...")

    # Poll until homing finished
    while True:
        resp = client.read_holding_registers(HOME_STATE, count=1, device_id=SLAVE_ID)
        if not resp.isError():
            status = resp.registers[0]
            # Each axis = 2 bits; 0x01 means "initialized successfully"
            if all(((status >> (2*i)) & 0b11) == 0b01 for i in range(6)):
                print("Homing complete.")
                break
        time.sleep(0.1)


def read_feedback():
    """Read position, speed, and current for all 6 axes."""
    positions = client.read_holding_registers(POS_FB_BASE, count=6, device_id=SLAVE_ID).registers
    speeds    = client.read_holding_registers(SPEED_FB_BASE, count=6, device_id=SLAVE_ID).registers
    currents  = client.read_holding_registers(CURR_FB_BASE, count=6, device_id=SLAVE_ID).registers

    data = {}
    for i in range(6):
        data[f"Axis{i+1}"] = {
            "pos": positions[i]*0.01,     # 0.01 mm
            "speed": speeds[i],      # %
            "current": currents[i]   # mA
        }
    return data


def set_axis_params(axis, pos=None, force=None, speed=None, accel=None):
    """Set position, force, speed, and acceleration for a given axis (1–6)."""
    if not (1 <= axis <= 6):
        raise ValueError("Axis must be 1–6")

    writes = []
    if pos is not None:
        writes.append((POS_REG_BASE + (axis-1), pos))
    if force is not None:
        writes.append((FORCE_REG_BASE + (axis-1), force))
    if speed is not None:
        writes.append((SPEED_REG_BASE + (axis-1), speed))
    if accel is not None:
        writes.append((ACCEL_REG_BASE + (axis-1), accel))

    for reg, val in writes:
        client.write_register(reg, val, device_id=SLAVE_ID)
        time.sleep(0.01)

# -------------------------------
# Example Usage
# -------------------------------

try:
    # Initialize (home all axes)
    home_all(mode="open")

    # Example: Move Axis 1 to 5.00 mm, 100% force, 80% speed, 50% accel
    set_axis_params(axis=6, pos=700, force=100, speed=80, accel=50)

    # Fast feedback loop (20 Hz)
    while True:
        fb = read_feedback()
        print(" | ".join([f"{ax}: P={vals['pos']} "
                          for ax, vals in fb.items()])) # S={vals['speed']}% I={vals['current']}mA
        time.sleep(0.05)  # 20 Hz update rate

except KeyboardInterrupt:
    print("Stopping...")
finally:
    client.close()
