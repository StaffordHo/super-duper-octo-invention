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
STREAM_HZ    = 10          # feed rate (raise if you see stepping)
QUEUE_DEPTH  = 35          # planner look-ahead target
TAG_SPACE    = 100         # TMSTA 01,<tag> uses 00..99 => wrap tags mod 100
AMP_DEG      = 10.0        # J3 amplitude (deg)
FREQ_HZ      = 0.4         # J3 frequency (Hz)

# PTP signature mapping
VEL        = max(1, min(100, int(speed)))   # %
ACC_MS     = max(50, int(acceleration))     # ms to top speed
BLEND_PCT  = 100
DISABLE_PRECISE = True   # True => allow blending

# Safety clamp
J3_MIN, J3_MAX = -5.0, 6.0

# --- logging to CSV (queue depth over time) ---
LOG_CSV       = "queue_depth_log.csv"
LOG_PERIOD_S  = 0.05    # sample queue depth every 50 ms
LOG_FLUSH_EVERY = 20    # flush file every N writes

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

# ==== generator & builders ====
def clamp_j3(p):
    q = list(p); q[2] = max(J3_MIN, min(J3_MAX, q[2])); return q

def next_target(t):
    j3 = AMP_DEG * math.sin(2.0 * math.pi * FREQ_HZ * t)
    return clamp_j3([0, 0, j3, 0, 0, 0])

def build_jpp_single(point, tag_mod_100, name):
    arr = ",".join(str(float(v)) for v in point)
    return (
        f"float[] {name} = {{{arr}}}\r\n"
        f'PTP("TPP", {name}, {VEL}, {ACC_MS}, {BLEND_PCT}, {"true" if DISABLE_PRECISE else "false"})\r\n'
        f"QueueTag({tag_mod_100 % TAG_SPACE}, 0)"
    )

def build_wait_for(tag_mod_100):
    return f"WaitQueueTag({tag_mod_100 % TAG_SPACE}, 20000)"

# ==== CSV logger ====
def csv_open(path):
    new_file = not os.path.exists(path)
    f = open(path, "a", buffering=1)  # line-buffered
    if new_file:
        f.write("ts_iso,t_rel_s,inflight_depth,last_tag_mod100,stream_hz,vel_pct,acc_ms,queue_depth_setting\n")
    return f

def csv_log(f, t0, inflight_depth, last_tag_mod100):
    ts = time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime()) + f".{int((time.time()%1)*1000):03d}Z"
    t_rel = time.perf_counter() - t0
    f.write(f"{ts},{t_rel:.3f},{inflight_depth},{last_tag_mod100:02d},{STREAM_HZ},{VEL},{ACC_MS},{QUEUE_DEPTH}\n")

# ==== main ====
def main():
    print("--- TMflow Single-Point Queue Stream (with CSV logging) ---")
    csvf = None
    try:
        csvf = csv_open(LOG_CSV)

        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.connect((HOST, PORT))
            print(f"Connected to {HOST}:{PORT}")

            s.sendall(tmsta_listen().encode("utf-8"))
            resp = recv_line(s, 2.0); print("TMSTA:", resp)
            if not (resp.startswith("$TMSTA") and "true,Listen" in resp):
                print("Listen node not ready."); return

            stop_and_clear(s)

            print("\n--- Streaming single points (queue=one-by-one) ---")
            dt_emit = 1.0 / STREAM_HZ
            t0 = time.perf_counter()
            next_emit = t0

            inflight = []           # list of tag numbers (mod 100)
            next_tag_raw = 0        # monotonically increasing (wrap for TMSTA/QueueTag)
            point_idx = 0

            # CSV periodic sampling
            next_log = t0
            writes_since_flush = 0

            while True:  # Ctrl+C to stop
                now = time.perf_counter()

                # emit at fixed rate while keeping QUEUE_DEPTH
                if now >= next_emit and len(inflight) < QUEUE_DEPTH:
                    t = now - t0
                    pt = next_target(t)
                    tag_m100 = next_tag_raw % TAG_SPACE
                    script = build_jpp_single(pt, tag_m100, name=f"p{point_idx}")
                    resp = sendcommand(s, script, script_id=f"P{point_idx}")
                    if "ERROR" in resp or "CPERR" in resp:
                        time.sleep(0.02)  # tiny backoff if controller complains
                    inflight.append(tag_m100)
                    next_tag_raw += 1
                    point_idx += 1
                    next_emit += dt_emit

                # retire oldest finished tag to free queue capacity
                if inflight:
                    oldest = inflight[0]
                    s.sendall(tmsta_tag_query(oldest).encode("utf-8"))
                    done = ",true" in recv_line(s, 0.2)
                    if done:
                        inflight.pop(0)

                # CSV sample at LOG_PERIOD_S
                if now >= next_log:
                    last_tag = (next_tag_raw - 1) % TAG_SPACE if next_tag_raw > 0 else 0
                    csv_log(csvf, t0, len(inflight), last_tag)
                    writes_since_flush += 1
                    if writes_since_flush >= LOG_FLUSH_EVERY:
                        csvf.flush()
                        writes_since_flush = 0
                    next_log += LOG_PERIOD_S

                # small status in console (non-spammy)
                if int((now - t0) * 2) % 10 == 0:
                    print(f"\rIn-flight: {len(inflight):02d}  last tag: {(next_tag_raw-1)%TAG_SPACE:02d}  Hz:{STREAM_HZ}", end="")

                time.sleep(0.001)

    except KeyboardInterrupt:
        print("\n\nStopping stream… sending final wait.")
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s2:
                s2.connect((HOST, PORT))
                last_tag = (max(0, (next_tag_raw - 1))) % TAG_SPACE
                s2.sendall(tmsct("WAITF", build_wait_for(last_tag)).encode("utf-8"))
                recv_line(s2, 1.0)
        except Exception:
            pass
    except Exception as e:
        print(f"\nError: {e}")
    finally:
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s3:
                s3.connect((HOST, PORT))
                s3.sendall(tmsct("EXIT", "ScriptExit()").encode("utf-8"))
        except Exception:
            pass
        try:
            if csvf: csvf.close()
            print(f"\nQueue depth log saved to: {os.path.abspath(LOG_CSV)}")
        except Exception:
            pass

if __name__ == "__main__":
    main()
