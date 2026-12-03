import math
import serial
import struct
import sys
import time
from collections import deque

import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager
from matplotlib.patches import Arc, Circle, FancyBboxPatch, Rectangle, Wedge
from matplotlib.widgets import RangeSlider

PORT = "COM6"            # channel D COM port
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
ZONE_MIN_DISTANCE = 0.0    # meters: inner edge of the detection zone
ZONE_MAX_DISTANCE = 20.0   # meters: outer edge of the detection zone
HOLD_S = 2.0               # seconds: keep the status on this long after the last human was seen

# ---------------- Control panel settings ----------------
MAX_RANGE = 50.0           # meters: furthest range displayed on the panel
FOV_DEG = 70               # degrees to each side: field of view (aoaFovCfg in the config)
RING_STEP = 5              # meters between the range rings
FLIP_LEFT_RIGHT = False    # set to True if targets move the wrong way (left <-> right)
TARGET_COLORS = {"Human": "#0067A5",        # blue
                 "Non-Human": "#FF8C00",    # orange
                 "Unknown": "#FF69B4"}      # pink
TARGET_ALPHA = 0.9         # target opacity: 1 = solid, lower = more see-through
MARKER_ALPHA = 0.5         # opacity of the range labels and their boxes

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
    """Poll available serial bytes and yield complete frames, or None when idle."""
    buf = bytearray()
    ser.timeout = 0
    while True:
        available = ser.in_waiting
        if available:
            buf.extend(ser.read(available))

        found_frame = False
        while True:
            idx = buf.find(MAGIC)                  # find the start of a frame
            if idx < 0:
                del buf[:-7]                       # keep the tail in case the marker is split
                break
            if idx:
                del buf[:idx]                      # throw away anything before the marker
            if len(buf) < 16:
                break
            total_len, = struct.unpack_from("<I", buf, 12)
            if total_len < HEADER_LEN or total_len > MAX_FRAME:
                del buf[:8]                        # bad length: skip this marker and resync
                continue
            if len(buf) < total_len:
                break                              # wait for the rest of the frame
            frame = bytes(buf[:total_len])
            del buf[:total_len]
            found_frame = True
            yield frame

        if not found_frame:
            yield None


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


def azimuth_angle(t, flip_left_right=False):
    """Floor-plan azimuth in degrees, with positive angles to the right."""
    x = -t["x"] if flip_left_right else t["x"]
    return math.degrees(math.atan2(x, t["y"]))


def in_zone(t, min_dist, max_dist, min_angle, max_angle, flip_left_right=False):
    angle = azimuth_angle(t, flip_left_right)
    target_distance = distance(t)
    return min_dist <= target_distance <= max_dist and min_angle <= angle <= max_angle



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
    W, H = 620, 620                     # logical canvas size; scales with the window
    PANEL_H = 480
    SETTINGS_H = H - PANEL_H
    CX, BASE_Y, R = 310, 132, 280       # radar position and radius of the half circle
    BOX = 54                             # status box size

    def __init__(self):
        plt.rcParams["toolbar"] = "None"           # no toolbar, like the original panel
        plt.ion()                                  # live window that we can update

        self.fig = plt.figure(figsize=(self.W / 100, self.H / 100), dpi=100, facecolor=self.BG)
        self.fig.canvas.manager.set_window_title("Radar control panel")
        self._maximize_window()
        self.ax = self.fig.add_axes([0, (self.H - self.PANEL_H) / self.H,
                                     1, self.PANEL_H / self.H])
        self.ax.set_xlim(0, self.W)
        self.ax.set_ylim(0, self.PANEL_H)
        self.ax.set_aspect("equal")
        self.ax.axis("off")
        self.scale = self.R / MAX_RANGE            # pixels per meter
        self.min_dist = ZONE_MIN_DISTANCE
        self.max_dist = ZONE_MAX_DISTANCE
        self.min_angle = -FOV_DEG
        self.max_angle = FOV_DEG
        self.flip_left_right = FLIP_LEFT_RIGHT
        self.targets_on_panel = []                 # circles drawn for the current frame
        self.last_targets = []
        self.last_labels = {}

        self._draw_frame()
        self._draw_radar_view()
        self._draw_legend()
        self._draw_status_boxes()
        self.settings_ax = self.fig.add_axes([0, 0, 1, self.SETTINGS_H / self.H])
        self.settings_ax.set_xlim(0, self.W)
        self.settings_ax.set_ylim(0, self.SETTINGS_H)
        self.settings_ax.set_aspect("equal")
        self.settings_ax.axis("off")
        self._draw_settings()
        self._slider_handles = [handle for slider in (self.angle_slider, self.range_slider)
                                for handle in slider._handles]
        self._dragged_slider_handle = None
        self.fig.canvas.mpl_connect("button_press_event", self._on_button_press)
        self.fig.canvas.mpl_connect("button_release_event", self._on_button_release)
        self.fig.canvas.mpl_connect("motion_notify_event", self._on_slider_motion)
        self.fig.canvas.mpl_connect("figure_leave_event", self._on_figure_leave)
        self.fig.canvas.mpl_connect("resize_event", self._on_settings_resize)
        self.fig.canvas.draw()
        self._layout_settings_widgets()
        self.fig.canvas.draw_idle()

    def _maximize_window(self):
        manager = self.fig.canvas.manager
        window = getattr(manager, "window", None)
        if sys.platform == "win32" and window is not None and hasattr(window, "state"):
            window.state("zoomed")
        elif window is not None and hasattr(window, "showMaximized"):
            window.showMaximized()
        else:
            full_screen_toggle = getattr(manager, "full_screen_toggle", None)
            if callable(full_screen_toggle):
                full_screen_toggle()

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

        # Detection zone: the displayed wedge mirrors floor-plan azimuth.
        zone_min_angle = -self.max_angle if self.flip_left_right else self.min_angle
        zone_max_angle = -self.min_angle if self.flip_left_right else self.max_angle
        self.zone_wedge = Wedge((cx, by), self.max_dist * s,
                                90 - zone_max_angle, 90 - zone_min_angle,
                                width=(self.max_dist - self.min_dist) * s,
                                fc="#FFFF40", ec="black", lw=1, zorder=2)
        ax.add_patch(self.zone_wedge)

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
        self.degree_labels = {}
        for angle in (-90, -60, -30, 0, 30, 60, 90):
            a = math.radians(angle)
            r = R - 19 if angle == 0 else R - 13 if abs(angle) == 90 else R - 12
            label = ax.text(cx + r * math.sin(a), by + r * math.cos(a),
                            f"{-angle if self.flip_left_right else angle}\u00b0",
                            ha="center", va="center",
                            fontproperties=make_font(10, bold=True), zorder=5)
            self.degree_labels[angle] = label

        # Range labels in boxes on the centre line
        for r in edges:
            ax.text(cx, by + r * s, f"{r:g} m", ha="center", va="center",
                    fontproperties=make_font(8.5), alpha=MARKER_ALPHA, zorder=6,
                    bbox=dict(boxstyle="square,pad=0.15", fc="white", ec="black", lw=0.8,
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
        ax, size = self.ax, self.BOX
        names = ["Detection:", "Direction:", "Angle:"]
        dividers = {"Direction:": "h", "Angle:": "v"}
        group_x, group_width = 10, 600
        slot_width = group_width / len(names)
        y0 = 28
        for i, name in enumerate(names):
            x = group_x + (i + 0.5) * slot_width - size / 2
            ax.text(x + size / 2, y0 + size + 12, name, ha="center", va="center",
                    fontproperties=make_font(8.5))
            box = Rectangle((x, y0), size, size, fc="white", ec="none", lw=0.8, zorder=2)
            ax.add_patch(box)
            if name == "Detection:":
                self.detection_box = box
            if name == "Direction:":
                self.direction_boxes = {
                    "positive": Rectangle((x, y0 + size / 2), size, size / 2,
                                          fc="white", ec="none", zorder=2),
                    "negative": Rectangle((x, y0), size, size / 2,
                                          fc="white", ec="none", zorder=2),
                }
                for half in self.direction_boxes.values():
                    ax.add_patch(half)
            elif name == "Angle:":
                self.angle_boxes = {
                    "left": Rectangle((x, y0), size / 2, size,
                                      fc="white", ec="none", zorder=2),
                    "right": Rectangle((x + size / 2, y0), size / 2, size,
                                       fc="white", ec="none", zorder=2),
                }
                for half in self.angle_boxes.values():
                    ax.add_patch(half)
            if dividers.get(name) == "h":
                ax.plot([x, x + size], [y0 + size / 2] * 2, color=self.LINE, lw=0.8, zorder=3)
            elif dividers.get(name) == "v":
                ax.plot([x + size / 2] * 2, [y0, y0 + size], color=self.LINE, lw=0.8, zorder=3)
            ax.add_patch(Rectangle((x, y0), size, size, fc="none", ec=self.LINE, lw=0.8, zorder=4))
        self.detection_box.set_facecolor("#808080")   # grey = no human detected

    def _draw_settings(self):
        ax = self.settings_ax
        self.settings_box_bounds = (10, 8, 600, 122)
        x0, y0, width, height = self.settings_box_bounds
        ax.add_patch(Rectangle((x0, y0), width, height,
                               fc="none", ec="#DCDCDC", lw=1, zorder=0))
        ax.text(18, 130, "Settings", ha="left", va="center",
                fontproperties=make_font(8.5),
                bbox=dict(boxstyle="square,pad=0.15", fc=self.BG, ec="none"), zorder=1)

        self.angle_label_text = ax.text(26, 70, "Angle", ha="left", va="center",
                                        fontproperties=make_font(9))
        self.min_angle_text = ax.text(82, 70, f"Min ({self.min_angle:+.0f}\u00b0)",
                                      ha="left", va="center", fontproperties=make_font(9))
        self.max_angle_text = ax.text(594, 70, f"Max ({self.max_angle:+.0f}\u00b0)",
                                      ha="right", va="center", fontproperties=make_font(9))
        angle_ax = self.fig.add_axes([0, 0, 0.1, 0.03], facecolor=self.BG)
        self.angle_slider = RangeSlider(
            angle_ax, "", -FOV_DEG, FOV_DEG, valinit=(-FOV_DEG, FOV_DEG), valstep=1,
            track_color="#DCDCDC", facecolor="#FFFF40", edgecolor="black",
            handle_style={"facecolor": "white", "edgecolor": "black", "size": 9})
        self.angle_slider.valtext.set_visible(False)
        self.angle_slider.on_changed(self._on_angle_changed)
        angle_ax.set_visible(False)

        self.range_label_text = ax.text(26, 35, "Range", ha="left", va="center",
                                        fontproperties=make_font(9))
        self.min_dist_text = ax.text(82, 35, f"Min ({self.min_dist:.1f} m)",
                                     ha="left", va="center", fontproperties=make_font(9))
        self.max_dist_text = ax.text(594, 35, f"Max ({self.max_dist:.1f} m)",
                                     ha="right", va="center", fontproperties=make_font(9))
        range_ax = self.fig.add_axes([0, 0, 0.1, 0.03], facecolor=self.BG)
        self.range_slider = RangeSlider(
            range_ax, "", 0.0, MAX_RANGE, valinit=(ZONE_MIN_DISTANCE, ZONE_MAX_DISTANCE),
            valstep=0.5, track_color="#DCDCDC", facecolor="#FFFF40", edgecolor="black",
            handle_style={"facecolor": "white", "edgecolor": "black", "size": 9})
        self.range_slider.valtext.set_visible(False)
        self.range_slider.on_changed(self._on_range_changed)
        range_ax.set_visible(False)

        flip_ax = self.fig.add_axes([0, 0, 0.1, 0.03], facecolor=self.BG)
        flip_ax.set_xlim(0, 180)
        flip_ax.set_ylim(0, 28)
        flip_ax.set_axis_off()
        self.flip_switch_ax = flip_ax
        track_color = "#FFFF40" if self.flip_left_right else "#D9D9D9"
        self.flip_switch_track = FancyBboxPatch(
            (3, 4), 40, 20, boxstyle="round,pad=0,rounding_size=10",
            fc=track_color, ec="#404040", lw=1, zorder=1)
        flip_ax.add_patch(self.flip_switch_track)
        self.flip_switch_knob = Circle(
            (33 if self.flip_left_right else 13, 14), 7,
            fc="white", ec="#404040", lw=1, zorder=2)
        flip_ax.add_patch(self.flip_switch_knob)
        flip_ax.text(52, 14, "Flip Left/Right", ha="left", va="center",
                     fontproperties=make_font(9, bold=True), color="#202020")
        flip_ax.set_visible(False)

    def _layout_settings_widgets(self):
        bounds = self.settings_box_bounds
        # Settings is drawn on its own equal-aspect axes, so its transform gives
        # the actual rendered border bounds after maximization or resizing.
        corners = self.settings_ax.transData.transform(
            [(bounds[0], bounds[1]), (bounds[0] + bounds[2], bounds[1] + bounds[3])])
        corners_fig = self.fig.transFigure.inverted().transform(corners)
        figure_width, figure_height = self.fig.bbox.width, self.fig.bbox.height
        left, bottom = corners_fig[0] * (figure_width, figure_height)
        right, top = corners_fig[1] * (figure_width, figure_height)
        renderer = self.fig.canvas.get_renderer()

        def text_width(text, widest_text):
            current_text = text.get_text()
            text.set_text(widest_text)
            measured_width = text.get_window_extent(renderer).width
            text.set_text(current_text)
            return measured_width

        label_width = max(
            self.angle_label_text.get_window_extent(renderer).width,
            self.range_label_text.get_window_extent(renderer).width)
        min_width = max(
            text_width(self.min_angle_text, f"Min ({-FOV_DEG:+.0f}\u00b0)"),
            text_width(self.min_angle_text, f"Min ({FOV_DEG:+.0f}\u00b0)"),
            text_width(self.min_dist_text, f"Min ({MAX_RANGE:.1f} m)"))
        max_width = max(
            text_width(self.max_angle_text, f"Max ({-FOV_DEG:+.0f}\u00b0)"),
            text_width(self.max_angle_text, f"Max ({FOV_DEG:+.0f}\u00b0)"),
            text_width(self.max_dist_text, f"Max ({MAX_RANGE:.1f} m)"))

        padding = 16
        label_min_gap = 8
        readout_slider_gap = 16
        content_left = left + padding
        content_right = right - padding
        min_x = content_left + label_width + label_min_gap
        slider_left = min_x + min_width + readout_slider_gap
        slider_right = content_right - max_width - readout_slider_gap
        slider_width = slider_right - slider_left

        def set_text_position(text, x, y, horizontal_alignment):
            text.set_ha(horizontal_alignment)
            text.set_position(self.settings_ax.transData.inverted().transform((x, y)))

        def set_axes_position(axes, x, y, width, height):
            figure_corners = self.fig.transFigure.inverted().transform(
                [(x, y), (x + width, y + height)])
            axes.set_position([figure_corners[0, 0], figure_corners[0, 1],
                               figure_corners[1, 0] - figure_corners[0, 0],
                               figure_corners[1, 1] - figure_corners[0, 1]])
            axes.set_visible(True)

        angle_y = bottom + (top - bottom) * 0.50
        range_y = bottom + (top - bottom) * 0.22
        slider_height = min(22, (top - bottom) * 0.18)
        set_text_position(self.angle_label_text, content_left, angle_y, "left")
        set_text_position(self.min_angle_text, min_x, angle_y, "left")
        set_text_position(self.max_angle_text, content_right, angle_y, "right")
        set_text_position(self.range_label_text, content_left, range_y, "left")
        set_text_position(self.min_dist_text, min_x, range_y, "left")
        set_text_position(self.max_dist_text, content_right, range_y, "right")
        set_axes_position(self.angle_slider.ax, slider_left, angle_y - slider_height / 2,
                          slider_width, slider_height)
        set_axes_position(self.range_slider.ax, slider_left, range_y - slider_height / 2,
                          slider_width, slider_height)

        switch_width = min(180, content_right - content_left)
        switch_height = min(28, (top - bottom) * 0.22)
        set_axes_position(self.flip_switch_ax, content_left, top - padding - switch_height,
                          switch_width, switch_height)

    def _on_settings_resize(self, event):
        self.ax.apply_aspect()
        self.settings_ax.apply_aspect()
        self._layout_settings_widgets()
        self.fig.canvas.draw_idle()

    def _on_range_changed(self, val):
        self.min_dist, self.max_dist = val
        self.min_dist_text.set_text(f"Min ({self.min_dist:.1f} m)")
        self.max_dist_text.set_text(f"Max ({self.max_dist:.1f} m)")
        self.zone_wedge.set_radius(self.max_dist * self.scale)
        self.zone_wedge.set_width((self.max_dist - self.min_dist) * self.scale)
        self.fig.canvas.draw_idle()

    def _on_angle_changed(self, val):
        self.min_angle, self.max_angle = val
        self.min_angle_text.set_text(f"Min ({self.min_angle:+.0f}\u00b0)")
        self.max_angle_text.set_text(f"Max ({self.max_angle:+.0f}\u00b0)")
        self._update_zone_wedge_angles()
        self.fig.canvas.draw_idle()

    def _update_zone_wedge_angles(self):
        zone_min_angle = -self.max_angle if self.flip_left_right else self.min_angle
        zone_max_angle = -self.min_angle if self.flip_left_right else self.max_angle
        self.zone_wedge.set_theta1(90 - zone_max_angle)
        self.zone_wedge.set_theta2(90 - zone_min_angle)

    def _on_button_press(self, event):
        if event.button != 1:
            return
        if event.inaxes is self.flip_switch_ax:
            self.flip_left_right = not self.flip_left_right
            self._set_flip_switch_state()
            return
        handle = self._slider_handle_at(event)
        if handle is not None:
            self._dragged_slider_handle = handle
            self._set_slider_handle_state(handle)

    def _on_button_release(self, event):
        self._dragged_slider_handle = None
        self._set_slider_handle_state(self._slider_handle_at(event))

    def _on_slider_motion(self, event):
        handle = self._dragged_slider_handle or self._slider_handle_at(event)
        self._set_slider_handle_state(handle)

    def _on_figure_leave(self, event):
        if self._dragged_slider_handle is None:
            self._set_slider_handle_state(None)

    def _slider_handle_at(self, event):
        for slider in (self.angle_slider, self.range_slider):
            if event.inaxes is not slider.ax:
                continue
            for handle in slider._handles:
                contains, _ = handle.contains(event)
                if contains:
                    return handle
        return None

    def _set_slider_handle_state(self, active_handle):
        changed = False
        for handle in self._slider_handles:
            facecolor = "black" if handle is active_handle else "white"
            markersize = 11 if handle is active_handle else 9
            if (handle.get_markerfacecolor() != facecolor
                    or handle.get_markeredgecolor() != "black"
                    or handle.get_markersize() != markersize):
                handle.set_markerfacecolor(facecolor)
                handle.set_markeredgecolor("black")
                handle.set_markersize(markersize)
                changed = True
        if changed:
            self.fig.canvas.draw_idle()

    def _set_flip_switch_state(self):
        global FLIP_LEFT_RIGHT
        FLIP_LEFT_RIGHT = self.flip_left_right
        self.flip_switch_track.set_facecolor(
            "#FFFF40" if self.flip_left_right else "#D9D9D9")
        self.flip_switch_knob.center = (33 if self.flip_left_right else 13, 14)
        for angle, label in self.degree_labels.items():
            label.set_text(f"{-angle if self.flip_left_right else angle}\u00b0")
        self._update_zone_wedge_angles()
        self._draw_targets()
        self.fig.canvas.draw_idle()

    # ----- live parts (redrawn every frame) -----
    def is_open(self):
        return plt.fignum_exists(self.fig.number)

    def _draw_targets(self):
        # Remove last frame's circles, then draw the current ones
        for circle in self.targets_on_panel:
            circle.remove()
        self.targets_on_panel.clear()

        for t in self.last_targets:
            x_plot = -t["x"] if self.flip_left_right else t["x"]
            if t["y"] < 0 or math.hypot(x_plot, t["y"]) > MAX_RANGE:
                continue                           # outside the panel
            circle = Circle((self.CX + x_plot * self.scale,
                             self.BASE_Y + t["y"] * self.scale),
                            radius=3.5, fc=TARGET_COLORS[self.last_labels[t["tid"]]],
                            ec="none", alpha=TARGET_ALPHA, zorder=7)
            self.ax.add_patch(circle)
            self.targets_on_panel.append(circle)

    def update(self, targets, labels, detected, humans_in_zone):
        self.last_targets = targets
        self.last_labels = labels
        self._draw_targets()

        # Detection box: green when a human is detected, grey otherwise
        self.detection_box.set_facecolor("#008000" if detected else "#808080")
        directions = {key: False for key in self.direction_boxes}
        sides = {key: False for key in self.angle_boxes}
        for target in humans_in_zone:
            if target["vy"] > 0.1:
                directions["positive"] = True
            elif target["vy"] < -0.1:
                directions["negative"] = True
            side = "left" if azimuth_angle(target, self.flip_left_right) < 0 else "right"
            sides[side] = True
        for key, box in self.direction_boxes.items():
            box.set_facecolor("#008000" if directions[key] else "white")
        for key, box in self.angle_boxes.items():
            box.set_facecolor("#008000" if sides[key] else "white")
        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()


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
            if frame is None:
                panel.fig.canvas.flush_events()
                if not panel.is_open():
                    break
                time.sleep(0.001)
                continue
            frame_num, num_pts, tlvs = parse_frame(frame)
            targets = parse_targets(tlvs)
            labels = classifier.update(targets)

            # A target counts only if it is labelled Human AND is inside the zone
            humans_in_zone = [t for t in targets
                              if labels[t["tid"]] == "Human"
                              and in_zone(t, panel.min_dist, panel.max_dist,
                                          panel.min_angle, panel.max_angle,
                                          panel.flip_left_right)]
            now = time.monotonic()
            if humans_in_zone:
                last_seen = now
            detected = last_seen is not None and (now - last_seen) < HOLD_S

            if detected != was_detected:   # print only when the status changes
                print(f"frame {frame_num:5d} | {'HUMAN DETECTED' if detected else 'NO HUMAN'}")
                was_detected = detected

            panel.update(targets, labels, detected, humans_in_zone)
            if not panel.is_open():        # the window was closed
                break
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        ser.close()
        plt.close("all")


if __name__ == "__main__":
    main()
    