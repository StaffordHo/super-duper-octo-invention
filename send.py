import socket

HOST = "169.254.164.187"   # set your robot IP
PORT = 5890                # default Listen Node port

# Motion params for PTP("CPP", ...)
SPEED_PCT   = 40   # 1..100 (%)
ACCEL_MS    = 300  # time to top speed (ms)
BLEND_PCT   = 100   # 0..100 (%). Use 0 for precise stop, higher for more blending
FINE_BOOL   = "true"  # true = disable precise positioning (allows blending)

# Targets (X, Y, Z in mm; RX, RY, RZ in deg), Base frame TCP
p1 = [400.697, -114.647, 271.770, -173.656,   1.608,  67.490]
p2 = [512.388, -117.370, 411.667, -180.000,   0.000,  90.000]
p3 = [601.801,  210.358, 734.833,  158.486, -12.186,  92.303]

# -------------------- protocol helpers --------------------
def xor_checksum_string(s: str) -> int:
    x = 0
    for ch in s:
        x ^= ord(ch)
    return x

def tmsct(script_id: str, body: str) -> bytes:
    """Frame a TMSCT packet: $TMSCT,<len>,<id>,<body>,*CS\\r\\n"""
    data = f"{script_id},{body}"
    base = f"TMSCT,{len(data.encode('utf-8'))},{data},"
    return f"${base}*{xor_checksum_string(base):02X}\r\n".encode("utf-8")

def recv_line(sock: socket.socket, timeout=1.5) -> str:
    sock.settimeout(timeout)
    buf = bytearray()
    while True:
        b = sock.recv(1)
        if not b:
            return buf.decode(errors="replace").strip()
        buf += b
        if buf.endswith(b"\r\n"):
            return buf.decode(errors="replace").strip()

# -------------------- build script --------------------
def ptp_cpp_line(p, tag):
    x,y,z,rx,ry,rz = (float(v) for v in p)
    return (
        f'PTP("CPP",{x:.3f},{y:.3f},{z:.3f},{rx:.3f},{ry:.3f},{rz:.3f},'
        f'{SPEED_PCT},{ACCEL_MS},{BLEND_PCT},{FINE_BOOL})\r\n'
        f"QueueTag({tag},0)"
    )

def main():
    print("--- Send 3 PTP CPP targets ---")
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.connect((HOST, PORT))
        print(f"Connected to {HOST}:{PORT}")

        # Wake Listen node (optional but nice)
        s.sendall(b"$TMSTA,2,00,*5E\r\n")    # SubCmd 00
        print("TMSTA:", recv_line(s))

        # Clear and set Base/TCP once
        init = 'StopAndClearBuffer()\r\nChangeBase("RobotBase")\r\nChangeTCP("NOTOOL")'
        s.sendall(tmsct("INIT", init)); print("INIT:", recv_line(s))

        # Build one multi-line script with three PTPs + tags + final wait
        body = []
        body.append(ptp_cpp_line(p1, 10))
        body.append(ptp_cpp_line(p2, 11))
        body.append(ptp_cpp_line(p3, 12))
        body.append("WaitQueueTag(12,20000)")
        script = "\r\n".join(body)

        pkt = tmsct("RUN1", script)
        print("\nSending:\n", pkt.decode(), sep="")
        s.sendall(pkt)
        print("Reply:", recv_line(s))

    print("\nDone.")

if __name__ == "__main__":
    main()
