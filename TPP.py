import socket, time, math, logging, os

# ===== retained vars =====
HOST = '169.254.164.187'
PORT = 5890
history = "none"
current = ""
speed = '50'
acceleration = '300'
distance = '0'

logging.basicConfig(filename='display_test.log', level=logging.INFO,
                    format='%(asctime)s - %(levelname)s - %(message)s')

# --- stream controls (single-point queue) ---
STREAM_HZ    = 10
QUEUE_DEPTH  = 35
TAG_SPACE    = 100

# PTP (CPP): speed/acc are %, blend radius is mm
VEL             = max(1, min(100, int(speed)))         # %
ACC_PCT         = max(1, min(100, int(acceleration)))  # %
BLEND_RADIUS_MM = 100
DISABLE_PRECISE = True                                  # fine=False to blend

# ---- absolute anchor (Base frame) ----
POSE_REF = [512.39, -117.37, 411.67, -180.0, 0.0, 90.0]

# ---- relative offsets we generate around POSE_REF ----
MAX_DXYZ_MM   = [10.0, 10.0, 10.0]
MAX_DANG_DEG  = [0.0,  0.0,  0.0]   # rotations off at first
XYZ_ONLY      = True

# --- CSV logging ---
LOG_CSV          = "queue_depth_log.csv"
LOG_PERIOD_S     = 0.05
LOG_FLUSH_EVERY  = 20

# ==== protocol ====
def xor_checksum_string(s: str) -> int:
    x = 0
    for ch in s: x ^= ord(ch)
    return x

def tmsct(script_id: str, cmd: str) -> str:
    data = f"{script_id},{cmd}"
    base = f"TMSCT,{len(data.encode('utf-8'))},{data},"
    return f"${base}*{xor_checksum_string(base):02X}\r\n"

def tmsta_listen() -> str:
    base = "TMSTA,2,00,"
    return f"${base}*{xor_checksum_string(base):02X}\r\n"

def tmsta_tag_query(tag_mod_100: int) -> str:
    tag = int(tag_mod_100) % TAG_SPACE
    data = f"01,{tag:02d}"
    base = f"TMSTA,{len(data)},{data},"
    return f"${base}*{xor_checksum_string(base):02X}\r\n"

def recv_line(sock: socket.socket, timeout=1.0) -> str:
    sock.settimeout(timeout); buf = bytearray()
    while True:
        try:
            b = sock.recv(1)
            if not b: return buf.decode(errors="replace").strip() if buf else ""
            buf += b
            if buf.endswith(b"\r\n"): return buf.decode(errors="replace").strip()
        except socket.timeout:
            return buf.decode(errors="replace").strip() if buf else ""

# ==== helpers ====
def stop_and_clear(sock):
    sock.sendall(tmsct("CLR", "StopAndClearBuffer()").encode("utf-8"))
    recv_line(sock, 0.5)

def sendcommand(sock, cmd_text: str, script_id="1"):
    pkt = tmsct(script_id, cmd_text)
    sock.sendall(pkt.encode("utf-8"))
    return recv_line(sock, 1.5)

def send_init_once(sock) -> bool:
    init = 'ChangeBase("RobotBase")\r\nChangeTCP("NOTOOL")'
    resp = sendcommand(sock, init, script_id="INIT")
    print("INIT:", resp)
    return ",OK" in resp

# ==== generator: relative offsets around POSE_REF ====
def target_at(t: float):
    Ax, Ay, Az = (0.9*MAX_DXYZ_MM[0], 0.9*MAX_DXYZ_MM[1], 0.9*MAX_DXYZ_MM[2])
    fx, fy, fz = 0.30, 0.37, 0.25
    px, py, pz = 0.0, 1.2, 2.1
    x  = Ax * math.sin(2*math.pi*fx * t + px)
    y  = Ay * math.sin(2*math.pi*fy * t + py)
    z  = Az * math.sin(2*math.pi*fz * t + pz)
    if XYZ_ONLY:
        rx = ry = rz = 0.0
    else:
        Arx, Ary, Arz = (0.9*MAX_DANG_DEG[0], 0.9*MAX_DANG_DEG[1], 0.9*MAX_DANG_DEG[2])
        frx, fry, frz = 0.20, 0.33, 0.27
        prx, pry, prz = 0.4, 1.0, 1.7
        rx = Arx * math.sin(2*math.pi*frx * t + prx)
        ry = Ary * math.sin(2*math.pi*fry * t + pry)
        rz = Arz * math.sin(2*math.pi*frz * t + prz)
    return [x, y, z, rx, ry, rz]

def add_pose(a, b):   # component-wise a+b
    return [a[i] + b[i] for i in range(6)]

# ==== builders (CPP absolute PTP) ====
def build_ptp_abs_cpp(pose_abs, tag_mod_100, first_time=False):
    x,y,z,rx,ry,rz = (float(v) for v in pose_abs)
    fine = "false" if DISABLE_PRECISE else "true"
    if first_time:
        # declare once
        body = (
            f"float[] p = {{{x:.4f},{y:.4f},{z:.4f},{rx:.4f},{ry:.4f},{rz:.4f}}}\r\n"
            f'PTP("CPP", p, {VEL}, {ACC_PCT}, {BLEND_RADIUS_MM}, {fine})\r\n'
            f"QueueTag({tag_mod_100 % TAG_SPACE}, 0)"
        )
    else:
        # reassign whole array (NOT p[0]=.. form)
        body = (
            f"p = {{{x:.4f},{y:.4f},{z:.4f},{rx:.4f},{ry:.4f},{rz:.4f}}}\r\n"
            f'PTP("CPP", p, {VEL}, {ACC_PCT}, {BLEND_RADIUS_MM}, {fine})\r\n'
            f"QueueTag({tag_mod_100 % TAG_SPACE}, 0)"
        )
    return body

def build_wait_for(tag_mod_100):
    return f"WaitQueueTag({tag_mod_100 % TAG_SPACE}, 20000)"

# ==== CSV logger ====
def csv_open(path):
    new_file = not os.path.exists(path)
    f = open(path, "a", buffering=1)
    if new_file:
        f.write("ts_iso,t_rel_s,inflight_depth,last_tag_mod100,stream_hz,vel_pct,acc_pct,queue_depth_setting\n")
    return f

def csv_log(f, t0, inflight_depth, last_tag_mod100):
    ts = time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime()) + f".{int((time.time()%1)*1000):03d}Z"
    t_rel = time.perf_counter() - t0
    f.write(f"{ts},{t_rel:.3f},{inflight_depth},{last_tag_mod100:02d},{STREAM_HZ},{VEL},{ACC_PCT},{QUEUE_DEPTH}\n")

# ==== main ====
def main():
    print("--- TMflow Single-Point Queue Stream (CPP absolute PTP only) ---")
    csvf = None
    try:
        csvf = csv_open(LOG_CSV)

        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            try: s.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
            except Exception: pass

            s.connect((HOST, PORT))
            print(f"Connected to {HOST}:{PORT}")

            s.sendall(tmsta_listen().encode("utf-8"))
            resp = recv_line(s, 2.0); print("TMSTA:", resp)
            if not (resp.startswith("$TMSTA") and "true,Listen" in resp):
                print("Listen node not ready."); return

            stop_and_clear(s)
            init_ok = send_init_once(s)

            # --- when sending, print the exact packet for the first few sends ---
            debug_left = 5  # near your main loop top

            # sanity move to POSE_REF (slow & precise)
            ref = ",".join(str(float(v)) for v in POSE_REF)
            test = (
                f"float[] p = {{{ref}}}\r\n"
                f'PTP("CPP", p, {max(10, VEL//2)}, {max(10, ACC_PCT//2)}, 0, true)\r\n'
                "QueueTag(95, 0)\r\n"
                "WaitQueueTag(95, 20000)"
            )
            resp_test = sendcommand(s, test, script_id="REFCHK")
            print("REFCHK:", resp_test)
            if "ERROR" in resp_test or "CPERR" in resp_test:
                print("\nPOSE_REF not reachable/allowed. Edit POSE_REF to a safe pendant pose before streaming.")
                return

            print("\n--- Streaming CPP single points (one-by-one, PTP only) ---")
            dt_emit = 1.0 / STREAM_HZ
            t0 = time.perf_counter()
            next_emit = t0

            head = 0     # next tag index to send (raw)
            tail = 0     # oldest unfinished tag (raw)
            def depth(): return head - tail
            def tag_m100(i): return i % TAG_SPACE

            next_log = t0
            writes_since_flush = 0
            next_poll = t0
            debug_left = 10
            need_declare = True   # <— declare p only once

            while True:  # Ctrl+C to stop
                now = time.perf_counter()

                # emit at fixed rate while keeping QUEUE_DEPTH
                if now >= next_emit and depth() < QUEUE_DEPTH:
                    rel = target_at(now - t0)             # relative offset
                    pose_abs = add_pose(POSE_REF, rel)    # absolute Base pose
                    script = build_ptp_abs_cpp(pose_abs, tag_m100(head), first_time=need_declare)

                    # ...in the emit block, just after you build `script` and before sendcommand:
                    if debug_left > 0:
                        # show the exact $TMSCT...*CS string
                        data = f"S{head},{script}"
                        base = f"TMSCT,{len(data.encode('utf-8'))},{data},"
                        cs   = xor_checksum_string(base)
                        pkt  = f"${base}*{cs:02X}\r\n"
                        print("\nRAW PACKET:\n" + pkt)
                        debug_left -= 1

                    try:
                        resp = sendcommand(s, script, script_id=f"S{head}")
                        if debug_left > 0:
                            print(f"\nRESP[{head}]: {resp}"); debug_left -= 1
                        if "ERROR" in resp or "CPERR" in resp:
                            time.sleep(0.05)              # brief backoff if controller complains
                        else:
                            head += 1
                            need_declare = False
                    except (ConnectionResetError, BrokenPipeError, OSError) as e:
                        print(f"\nSocket closed during send: {e}")
                        return

                    next_emit += dt_emit

                # retire oldest finished tag (poll ~every 20 ms)
                if depth() > 0 and now >= next_poll:
                    try:
                        s.sendall(tmsta_tag_query(tag_m100(tail)).encode("utf-8"))
                        done = ",true" in recv_line(s, 0.2)
                        if done: tail += 1
                    except Exception:
                        pass
                    next_poll = now + 0.02

                # CSV sample
                if now >= next_log:
                    last_tag = tag_m100(head - 1) if head > 0 else 0
                    csv_log(csvf, t0, depth(), last_tag)
                    writes_since_flush += 1
                    if writes_since_flush >= LOG_FLUSH_EVERY:
                        csvf.flush(); writes_since_flush = 0
                    next_log += LOG_PERIOD_S

                # status
                if int((now - t0) * 2) % 10 == 0:
                    print(f"\rIn-flight: {depth():02d}  last tag: {tag_m100(head-1):02d}  Hz:{STREAM_HZ}", end="")

                time.sleep(0.001)

    except KeyboardInterrupt:
        print("\n\nStopping stream… sending final wait.")
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s2:
                s2.connect((HOST, PORT))
                s2.sendall(tmsct("EXIT", "ScriptExit()").encode("utf-8"))
                recv_line(s2, 1.0)
        except Exception:
            pass
    except Exception as e:
        print(f"\nError: {e}")
    finally:
        try:
            with socket.socket(socket.SOCK_STREAM) as s3:
                s3.connect((HOST, PORT))
                s3.sendall(tmsct("EXIT", "ScriptExit()").encode("utf-8"))
        except Exception:
            pass
        try:
            print(f"\nQueue depth log saved to: {os.path.abspath(LOG_CSV)}")
        except Exception:
            pass

if __name__ == "__main__":
    main()
