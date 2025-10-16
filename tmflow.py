import socket
import time
import logging
import math

# --- Configuration ---
logging.basicConfig(
    filename='ptp_stream_test.log',
    level=logging.INFO,
    format='%(asctime)s - %(levelname)s - %(message)s'
)

# Robot connection settings - 127.0.0.1 is the local TM Simulation
HOST = '169.254.164.187'
PORT = 5890  # Default Listen Node port

# Default motion parameters
SPEED_PERCENT = 80
ACCEL_MS = 200
COMMAND_INTERVAL_S = 0.2  # Seconds between each PTP command

# --- TMSCT Communication Functions ---

def xor_checksum_string(s):
    """Calculates the XOR checksum for a given TMSCT command string."""
    checksum = 0
    for char in s:
        checksum ^= ord(char)
    return checksum

# def format_tmsct_command(script_id, command_string):
#     """Formats a command string into the full $TMSCT protocol format."""
#     structured_data = f'{script_id},{command_string}'
#     datasize = len(structured_data)
#     checksum_base = f'TMSCT,{datasize},{structured_data},'
#     checksum = hex(xor_checksum_string(checksum_base))[2:].upper()
#     if len(checksum) < 2:
#         checksum = '0' + checksum
#     final_command = f'${checksum_base}*{checksum}\\r\\n'
#     return final_command


def format_tmsct_command(script_id, command_string):
    data = f"{script_id},{command_string}"
    # Length must be the number of BYTES, not chars
    datasize = len(data.encode("utf-8"))
    base = f"TMSCT,{datasize},{data},"
    cs = xor_checksum_string(base)
    checksum = f"{cs:02X}"
    return f"${base}*{checksum}\r\n"


def format_tmsta_request():
    """Formats a TMSTA request to check if the robot is in Listen Node mode."""
    # SubCmd 00 asks "Are you in Listen Node mode?"
    data = "00"
    datasize = len(data)
    checksum_base = f'TMSTA,{datasize},{data},'
    checksum = hex(xor_checksum_string(checksum_base))[2:].upper()
    if len(checksum) < 2:
        checksum = '0' + checksum
    final_command = f'${checksum_base}*{checksum}\r\n'
    return final_command

def recv_line(sock, timeout=1.0, maxlen=4096):
    sock.settimeout(timeout)
    buf = bytearray()
    while True:
        try:
            b = sock.recv(1)
            if not b:
                # connection closed
                return buf.decode(errors="replace").strip() if buf else ""
            buf += b
            if len(buf) > maxlen:
                return buf.decode(errors="replace").strip()
            if buf.endswith(b"\r\n"):
                return buf.decode(errors="replace").strip()
        except socket.timeout:
            # no full line yet
            if buf:
                # return whatever we have so far (partial)
                return buf.decode(errors="replace").strip()
            return ""  # nothing yet


# --- Main Application Logic ---

def main():
    """Main function to send a continuous stream of PTP commands."""
    print("--- TM Robot PTP Streaming Test ---")
    print("This script will send endless PTP commands to simulate real-time data.")
    print("Press Ctrl+C to stop.")

    # Establish a persistent connection to the robot
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.connect((HOST, PORT))
            print(f"\\nSuccessfully connected to TM Robot at {HOST}:{PORT}")
            logging.info(f"Connected to TM Robot at {HOST}:{PORT}")

            # Optional: Clear buffer on startup
            startup_clear_cmd = format_tmsct_command('G_clear', 'StopAndClearBuffer()')
            s.sendall(startup_clear_cmd.encode())
            s.recv(1024).decode() # Receive and discard the response

            command_id_counter = 1

            # Define the center point and range of motion
            center_x, center_y, center_z = 400, -150, 350
            amplitude = 50  # The robot will move 50mm up and 50mm down

            print(f"Starting motion stream... Target Z range: {center_z - amplitude}mm to {center_z + amplitude}mm")

            while True:
                # 1. Calculate a new target position using a sine wave for smooth oscillation
                current_time = time.time()
                # The sine wave creates a value between -1 and 1.
                # Multiplying by 'amplitude' scales it to the desired range.
                z_offset = amplitude * math.sin(current_time)
                target_z = center_z + z_offset

                # 2. Construct the absolute PTP command string
                # Note: We use "CPP" for Cartesian Point Position
                # Blending is set to 0, which highlights the start-stop nature of PTP streaming.
                data = (f'PTP("CPP", {center_x}, {center_y}, {target_z:.2f}, 180, 0, 90, '
                        f'{SPEED_PERCENT}, {ACCEL_MS}, 0, false)')

                # 3. Format and send the command
                script_id = f'PTP_{command_id_counter}'
                full_command = format_tmsct_command(script_id, data)
                
                print(f"Sending Z={target_z:.2f}mm", end='\\r')
                s.sendall(full_command.encode())

                # 4. Wait for the robot's response to confirm it received the command
                #    In a high-speed stream, you might skip or thread this.
                response = s.recv(1024).decode()
                logging.info(f"Sent: Z={target_z:.2f} | Received: {response.strip()}")
                
                command_id_counter += 1

                # 5. Wait for the specified interval before sending the next point
                time.sleep(COMMAND_INTERVAL_S)

    except ConnectionRefusedError:
        print(f"\\nConnection failed. Is TMflow running and in a Listen node at {HOST}:{PORT}?")
        logging.error("Connection refused by the server.")
    except KeyboardInterrupt:
        print("\\nSimulation stopped by user.")
        logging.info("Program terminated by user.")
    except Exception as e:
        print(f"\\nAn error occurred: {e}")
        logging.exception("A fatal error occurred in the main loop.")

if __name__ == "__main__":
    main()
