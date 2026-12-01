import math
import serial
import struct
import time
from collections import deque

PORT = "COM12"            # channel D COM port
CONFIG_FILE = "V-LD3 - Motion and Presence with Classifier - 3D.cfg"   # config file in the root folder
START_BAUD = 115200       # radar's default baud rate after a reset

# ---------------- Data format (from TI's UART output documentation) ----------------
MAGIC = b"\x02\x01\x04\x03\x06\x05\x08\x07"   # marks the start of every frame
HEADER_LEN = 40            # frame header size in bytes
MAX_FRAME = 20000          # anything larger is treated as garbage
TARGET_SIZE = 112          # one tracked target: 1 ID + 27 floats = 112 bytes

# ---------------- Voting settings (from TI's classification code) ----------------
TAG_LEN = 5                # each target remembers its last 5 votes
CONF = 0.6                 # the radar must be more than 60% sure to cast a vote
MIN_VEL = 0.3              # m/s: a known human slower than this gets no new votes
MAX_UNKNOWN = 1            # at most 1 empty slot allowed before a label is given

# ---------------- Detection zone settings ----------------
ZONE_RADIUS = 3.0          # meters: only humans closer than this to the radar count
HOLD_S = 2.0               # seconds: keep the status on this long after the last human was seen
VERBOSE = False            # True = also print every target on every frame

TLV_TARGET_LIST = 308      # list of tracked targets (ID, position, velocity, ...)
TLV_CLASSIFIER = 317       # human / non-human probabilities, 2 per target

ser = serial.Serial(PORT, START_BAUD, timeout=0.5)


# ---------------- Step 2: send the config file ----------------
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


# ---------------- Step 4: parse the data ----------------
def read_frames():
    """Collect incoming bytes and hand out one complete frame at a time."""
    buf = b""
    while True:
        buf += ser.read(ser.in_waiting or 1)
        idx = buf.find(MAGIC)                      # find the start of a frame
        if idx < 0:
            buf = buf[-7:]                         # keep the tail in case the marker is split
            continue
        buf = buf[idx:]                            # throw away anything before the marker
        if len(buf) < 16:
            continue
        total_len, = struct.unpack("<I", buf[12:16])   # frame size is stored in the header
        if total_len < HEADER_LEN or total_len > MAX_FRAME:
            buf = buf[8:]                          # bad length: skip this marker and resync
            continue
        if len(buf) < total_len:
            continue                               # wait for the rest of the frame
        frame, buf = buf[:total_len], buf[total_len:]
        yield frame


def parse_frame(frame):
    """Read the header, then split the frame into its TLV blocks.
    Returns: frame number, number of detected points, {tlv type: payload}."""
    frame_num, = struct.unpack("<I", frame[20:24])
    num_pts, num_tlvs = struct.unpack("<II", frame[28:36])

    tlvs, off = {}, HEADER_LEN
    for _ in range(num_tlvs):
        if off + 8 > len(frame):
            break
        tlv_type, tlv_len = struct.unpack("<II", frame[off:off + 8])
        tlvs[tlv_type] = frame[off + 8:off + 8 + tlv_len]
        off += 8 + tlv_len
    return frame_num, num_pts, tlvs


def parse_targets(tlvs):
    """Turn the target list and classifier blocks into a list of dictionaries."""
    p_targets = tlvs.get(TLV_TARGET_LIST, b"")
    p_class = tlvs.get(TLV_CLASSIFIER, b"")

    targets = []
    for i in range(len(p_targets) // TARGET_SIZE):
        v = struct.unpack_from("<I27f", p_targets, i * TARGET_SIZE)

        if len(p_class) >= 2 * (i + 1):
            # Probabilities are stored as bytes (value / 128).
            # First value = non-human, second value = human.
            p_non, p_human = p_class[2 * i] / 128.0, p_class[2 * i + 1] / 128.0
        else:
            p_non, p_human = None, None            # no classifier data for this target

        targets.append(dict(tid=v[0], x=v[1], y=v[2], z=v[3],
                            vx=v[4], vy=v[5], vz=v[6],
                            p_non=p_non, p_human=p_human))
    return targets


# ---------------- Step 5: classify each target by voting ----------------
class HumanClassifier:
    """Keeps the last 5 votes of every target and turns them into a label."""

    def __init__(self):
        self.votes = {}          # target ID -> last 5 votes (+1 / -1 / 0 = empty)
        self.was_human = {}      # target ID -> was it labelled Human last frame?
        self.prev_ids = set()    # target IDs seen in the previous frame

    def update(self, targets):
        """Add this frame's votes and return {target ID: label}."""
        labels, current_ids = {}, set()

        for t in targets:
            tid = t["tid"]
            current_ids.add(tid)
            votes = self.votes.setdefault(tid, deque([0] * TAG_LEN, maxlen=TAG_LEN))

            # Radar probabilities (0.5 / 0.5 means "no decision")
            p_non, p_hum = t["p_non"], t["p_human"]
            if p_non is None:
                p_non = p_hum = 0.5

            # Speed towards or away from the radar
            r = math.sqrt(t["x"]**2 + t["y"]**2 + t["z"]**2)
            v_radial = (t["x"]*t["vx"] + t["y"]*t["vy"] + t["z"]*t["vz"]) / r if r > 0 else 0.0

            # Step 2 + 3: cast a vote only if the radar made a decision, and not
            # for a known human who is almost still
            still_human = self.was_human.get(tid) and abs(v_radial) < MIN_VEL
            if p_non != 0.5 and not still_human:
                if p_non > CONF:
                    votes.appendleft(-1)       # newest vote goes in on the left,
                if p_hum > CONF:               # the oldest one drops out
                    votes.appendleft(+1)

            # Step 5: decide the label from the votes
            total = sum(votes)
            empty = sum(1 for v in votes if v == 0)
            if empty > MAX_UNKNOWN or total == 0:
                self.was_human[tid] = False
                labels[tid] = "Unknown"
            elif total < 0:
                self.was_human[tid] = False
                labels[tid] = "Non-Human"
            else:
                self.was_human[tid] = True
                labels[tid] = "Human"

        # A target that disappeared loses its votes
        for tid in self.prev_ids - current_ids:
            self.votes[tid] = deque([0] * TAG_LEN, maxlen=TAG_LEN)
            self.was_human[tid] = False
        self.prev_ids = current_ids
        return labels

    def vote_summary(self, tid):
        """Total of the votes and how many of the 5 slots are filled."""
        votes = self.votes[tid]
        return sum(votes), sum(1 for v in votes if v != 0)


# ---------------- Step 6: is a human inside the zone? ----------------
def distance(t):
    """Distance from the radar on the floor plan (x = left/right, y = forward), in meters."""
    return math.hypot(t["x"], t["y"])


def in_zone(t):
    return distance(t) <= ZONE_RADIUS


def main():
    if not send_cfg(CONFIG_FILE):
        print("\nConfig not fully sent. Press RESET on the radar board and try again.")
        ser.close()
        return

    print("\nConfig sent. Detecting humans within "
          f"{ZONE_RADIUS:g} m (press Ctrl+C to stop)...\n")
    ser.reset_input_buffer()          # throw away anything left over from the config step
    classifier = HumanClassifier()
    last_seen = None                  # when a human was last seen inside the zone

    try:
        for frame in read_frames():
            frame_num, num_pts, tlvs = parse_frame(frame)
            targets = parse_targets(tlvs)
            labels = classifier.update(targets)

            # A target counts only if it is labelled Human AND is inside the zone
            humans_in_zone = [t for t in targets
                              if labels[t["tid"]] == "Human" and in_zone(t)]

            now = time.monotonic()
            if humans_in_zone:
                last_seen = now
            detected = last_seen is not None and (now - last_seen) < HOLD_S

            # During the hold time the status stays on, even if no human is in the zone
            status = "HUMAN DETECTED" if detected else "NO HUMAN"
            print(f"frame {frame_num:5d} | targets {len(targets)} | "
                  f"humans in zone {len(humans_in_zone)} | {status}")

            if VERBOSE:
                for t in targets:
                    print(f'    target {t["tid"]:2d} | distance {distance(t):4.2f} m | '
                          f'{labels[t["tid"]]} | in zone: {in_zone(t)}')
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        ser.close()


if __name__ == "__main__":
    main()
