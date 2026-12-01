import math
import serial
import struct
import time
from collections import deque

import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager
from matplotlib.patches import Arc, Circle, Rectangle, Wedge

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

# ---------------- Control panel settings ----------------
MAX_RANGE = 10.0           # meters: furthest range on the panel (rangeSelCfg in the config)
FOV_DEG = 70               # degrees to each side: field of view (aoaFovCfg in the config)
RING_STEP = 2              # meters between the range rings
FLIP_LEFT_RIGHT = False    # set to True if targets move the wrong way (left <-> right)
TARGET_COLORS = {"Human": "#0067A5",        # blue
                 "Non-Human": "#FF8C00",    # orange
                 "Unknown": "#FF69B4"}      # pink
TARGET_ALPHA = 0.9         # target opacity: 1 = solid, lower = more see-through
MARKER_ALPHA = 0.5         # opacity of the range labels (2 m, 4 m ...) and their boxes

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



# ---------------- Step 7: the control panel ----------------
def make_font(size, bold=False):
    """Pick Tahoma, Segoe UI or Arial if installed, otherwise DejaVu Sans.
    The exact font file is chosen here so bold text never falls back to a serif font."""
    weight = "bold" if bold else "normal"
    for family in ("Tahoma", "Segoe UI", "Arial"):
        try:
            path = font_manager.findfont(font_manager.FontProperties(family=family, weight=weight),
                                         fallback_to_default=False)
            return font_manager.FontProperties(fname=path, size=size)
        except ValueError:
            continue
    return font_manager.FontProperties(family="DejaVu Sans", weight=weight, size=size)


class RadarPanel:
    """Detection panel in the style of RFbeam's K-LD7 control panel.
    The radar is at the bottom centre of the half circle. x is left/right and
    y is the distance in front of the radar, both in meters."""

    BG = "#F0F0F0"                      # window background
    LINE = "#7F7F7F"                    # thin grey borders and lines
    W, H = 620, 480                     # panel size in pixels
    CX, BASE_Y, R = 310, 132, 280       # radar position and radius of the half circle
    BOX, PITCH = 54, 71                 # status box size and spacing

    def __init__(self):
        plt.rcParams["toolbar"] = "None"           # no toolbar, like the original panel
        plt.ion()                                  # live window that we can update

        self.fig = plt.figure(figsize=(self.W / 100, self.H / 100), dpi=100, facecolor=self.BG)
        self.fig.canvas.manager.set_window_title("Radar control panel")
        self.ax = self.fig.add_axes([0, 0, 1, 1])
        self.ax.set_xlim(0, self.W)
        self.ax.set_ylim(0, self.H)
        self.ax.set_aspect("equal")
        self.ax.axis("off")
        self.scale = self.R / MAX_RANGE            # pixels per meter
        self.targets_on_panel = []                 # circles drawn for the current frame

        self._draw_frame()
        self._draw_radar_view()
        self._draw_legend()
        self._draw_status_boxes()

    # ----- static parts (drawn once) -----
    def _draw_frame(self):
        ax = self.ax
        ax.add_patch(Rectangle((10, 10), 600, 448, fc="none", ec="#DCDCDC", lw=1, zorder=0))
        ax.text(18, 458, "Detection", ha="left", va="center", fontproperties=make_font(8.5), zorder=1,
                bbox=dict(boxstyle="square,pad=0.15", fc=self.BG, ec="none"))
        ax.add_patch(Rectangle((18, 120), 584, 322, fc="white", ec=self.LINE, lw=1, zorder=0))

    def _draw_radar_view(self):
        ax, cx, by, R, s = self.ax, self.CX, self.BASE_Y, self.R, self.scale

        # Grey and white bands between the range rings
        edges = np.arange(0, MAX_RANGE + 0.01, RING_STEP)
        for i in range(len(edges) - 1):
            colour = "#EEEEEE" if i % 2 == 0 else "white"
            ax.add_patch(Wedge((cx, by), edges[i + 1] * s, 0, 180, width=RING_STEP * s,
                               fc=colour, ec="none", zorder=1))

        # Detection zone: only inside the radar's field of view
        ax.add_patch(Wedge((cx, by), ZONE_RADIUS * s, 90 - FOV_DEG, 90 + FOV_DEG,
                           fc="#FFFF40", ec="black", lw=1, zorder=2))

        # Range rings, angle lines and base line
        for r in edges[1:-1]:
            ax.add_patch(Arc((cx, by), 2 * r * s, 2 * r * s, theta1=0, theta2=180,
                             color=self.LINE, lw=0.8, zorder=3))
        ax.add_patch(Arc((cx, by), 2 * R, 2 * R, theta1=0, theta2=180, color="#404040", lw=1, zorder=3))
        for angle in (-60, -30, 30, 60):
            a = math.radians(angle)
            ax.plot([cx, cx + R * math.sin(a)], [by, by + R * math.cos(a)],
                    color=self.LINE, lw=0.8, zorder=3)
        ax.plot([cx - R, cx + R], [by, by], color=self.LINE, lw=0.8, zorder=3)

        # Straight-ahead line and the radar symbol
        ax.plot([cx, cx], [by, by + R], color="#BB0E0E", lw=2.5, zorder=4)
        ax.add_patch(Arc((cx, by), 2 * s, 2 * s, theta1=0, theta2=180, color="#FF0000", lw=2, zorder=4))

        # Angle labels (bold) just inside the outer ring
        for angle in (-90, -60, -30, 0, 30, 60, 90):
            a = math.radians(angle)
            r = R - 19 if angle == 0 else R - 13 if abs(angle) == 90 else R - 12
            ax.text(cx + r * math.sin(a), by + r * math.cos(a), f"{angle}\u00b0",
                    ha="center", va="center", fontproperties=make_font(10, bold=True), zorder=5)

        # Range labels in boxes on the centre line
        for r in edges:
            ax.text(cx, by + r * s, f"{r:g} m", ha="center", va="center",
                    fontproperties=make_font(9.5), alpha=MARKER_ALPHA, zorder=6,
                    bbox=dict(boxstyle="square,pad=0.25", fc="white", ec="black", lw=0.8,
                              alpha=MARKER_ALPHA))

    def _draw_legend(self):
        """Small legend in the top right corner of the radar view (no box, no outline)."""
        x, y = 508, 418          # position of the first marker (see below)
        size = 10                # size of the square marker
        gap = 16                 # vertical space between rows
        for name, colour in TARGET_COLORS.items():
            self.ax.add_patch(Rectangle((x - size / 2, y - size / 2), size, size,
                                        fc=colour, ec="none", alpha=TARGET_ALPHA, zorder=7))
            self.ax.text(x + 12, y, name, ha="left", va="center",
                         fontproperties=make_font(8.5), zorder=7)
            y -= gap

    def _draw_status_boxes(self):
        ax, size, pitch = self.ax, self.BOX, self.PITCH
        names = ["Detection:", "Micro det.:", "Direction:", "Angle:", "Range:", "Speed:"]
        dividers = {"Direction:": "h", "Angle:": "v", "Range:": "h", "Speed:": "h"}
        x0 = self.CX - (5 * pitch + size) / 2
        y0 = 28
        for i, name in enumerate(names):
            x = x0 + i * pitch
            ax.text(x + size / 2, y0 + size + 12, name, ha="center", va="center",
                    fontproperties=make_font(8.5))
            box = Rectangle((x, y0), size, size, fc="white", ec=self.LINE, lw=0.8, zorder=2)
            ax.add_patch(box)
            if name == "Detection:":
                self.detection_box = box           # the only box that is live for now
            if dividers.get(name) == "h":
                ax.plot([x, x + size], [y0 + size / 2] * 2, color=self.LINE, lw=0.8, zorder=3)
            elif dividers.get(name) == "v":
                ax.plot([x + size / 2] * 2, [y0, y0 + size], color=self.LINE, lw=0.8, zorder=3)
        self.detection_box.set_facecolor("#808080")   # grey = no human detected

    # ----- live parts (redrawn every frame) -----
    def is_open(self):
        return plt.fignum_exists(self.fig.number)

    def update(self, targets, labels, detected):
        # Remove last frame's circles, then draw the current ones
        for circle in self.targets_on_panel:
            circle.remove()
        self.targets_on_panel.clear()

        for t in targets:
            x = -t["x"] if FLIP_LEFT_RIGHT else t["x"]
            if t["y"] < 0 or math.hypot(x, t["y"]) > MAX_RANGE:
                continue                           # outside the panel
            circle = Circle((self.CX + x * self.scale, self.BASE_Y + t["y"] * self.scale),
                            radius=7, fc=TARGET_COLORS[labels[t["tid"]]], ec="none", alpha=TARGET_ALPHA, zorder=7)
            self.ax.add_patch(circle)
            self.targets_on_panel.append(circle)

        # Detection box: green when a human is detected, grey otherwise
        self.detection_box.set_facecolor("#008000" if detected else "#808080")
        self.fig.canvas.draw_idle()
        plt.pause(0.001)                            # lets the window redraw


def main():
    if not send_cfg(CONFIG_FILE):
        print("\nConfig not fully sent. Press RESET on the radar board and try again.")
        ser.close()
        return

    print("\nConfig sent. Opening the control panel (close the window or press Ctrl+C to stop)...\n")
    ser.reset_input_buffer()          # throw away anything left over from the config step
    classifier = HumanClassifier()
    panel = RadarPanel()
    last_seen = None                  # when a human was last seen inside the zone
    was_detected = False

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

            if detected != was_detected:   # print only when the status changes
                print(f"frame {frame_num:5d} | {'HUMAN DETECTED' if detected else 'NO HUMAN'}")
                was_detected = detected

            panel.update(targets, labels, detected)
            if not panel.is_open():        # the window was closed
                break
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        ser.close()
        plt.close("all")


if __name__ == "__main__":
    main()
    