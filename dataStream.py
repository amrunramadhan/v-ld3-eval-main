import serial
import time

PORT = "COM12"            # channel D COM port
CONFIG_FILE = "V-LD3 - Motion and Presence with Classifier - 3D.cfg"   # config file in the root folder
START_BAUD = 115200       # radar's default baud rate after a reset

ser = serial.Serial(PORT, START_BAUD, timeout=0.5)


def send_line(line, wait=2.0):
    """Send one command and wait for the radar's reply.
    Returns True if the radar answered 'Done', False otherwise."""
    ser.write((line + "\n").encode())
    resp, t0 = b"", time.time()
    while time.time() - t0 < wait:
        resp += ser.read(ser.in_waiting or 1)
        if b"Done" in resp or b"Error" in resp:
            break
    ok = b"Done" in resp
    print(f'{line:60s} -> {"Done" if ok else "FAILED"}')
    if not ok:
        print(resp.decode(errors="ignore").strip())
    return ok


def send_cfg(path):
    """Send every command in the config file, one line at a time."""
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("%"):   # skip blank lines and comments
                continue

            if line.startswith("baudRate"):
                # The radar switches speed after this command,
                # so the PC has to switch too.
                new_baud = int(line.split()[1])
                ser.write((line + "\n").encode())
                ser.flush()
                time.sleep(0.3)                    # let the board switch
                ser.baudrate = new_baud
                ser.reset_input_buffer()
                print(f"{line:60s} -> PC switched to {new_baud} baud")
                continue

            if not send_line(line):
                print("Stopping: the radar did not accept this command.")
                return False
    return True


def stream_data():
    """Print the raw data coming from the radar. Press Ctrl+C to stop."""
    print("\nStreaming raw data (press Ctrl+C to stop)...\n")
    ser.reset_input_buffer()          # throw away anything left over from the config step
    try:
        while True:
            data = ser.read(ser.in_waiting or 1)
            if data:
                # Show how many bytes arrived and the first 24 of them in hex
                print(f"{len(data):5d} bytes: {data[:24].hex(' ')}")
    except KeyboardInterrupt:
        print("\nStopped.")


if send_cfg(CONFIG_FILE):
    print("\nConfig sent. The radar is now running.")
    stream_data()
else:
    print("\nConfig not fully sent. Press RESET on the radar board and try again.")

ser.close()