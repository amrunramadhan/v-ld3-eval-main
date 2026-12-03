# Presence and Motion Detection Using mmWave Radar

> **Note:** This is an early baseline of an ongoing project. The components
> and setup described here may change as the project develops.

![Header](image/header.jpg)

## Objective

The objective of this project is to build a presence and motion detection system using a
mmWave radar sensor. The system should tell whether an object (**human**) is inside a
defined area in front of the radar, and show the result in real time.

The system has three parts:

1. **Input:** the radar board senses the area in front of it.
2. **Processing:** the radar data is sent to a computer, where a Python
   program works out whether a person is inside the detection zone.
3. **Output:** the result is shown in two ways:
   - **Control panel:** displays the detection status on screen.
   - **Physical LED:** turns on when a person is detected and off when no one
     is. *(To be added later.)*

![System flowchart](image/flowchart.png)

## Requirements

### Hardware
- V-LD3-EVAL radar board (xWRL6432-based)
- USB cable to connect the board to your computer
- LED *(to be added later)*

### Software
- TI Radar Toolbox, version 4.00.00.05
- Python
- Visual Studio Code (VS Code)

## Getting Started

### Hardware Setup

This project uses the V-LD3-EVAL radar board from RFbeam as the sensor. The
datasheet and other documentation are available on the manufacturer's website:
[V-LD3 Evaluation Kit](https://rfbeam.ch/product/v-ld3-evaluation-kit/)

**1. Connect the board to your PC**

Plug the radar board into your PC with a USB cable. The first time you do this,
Windows should automatically install the serial (COM port) driver.

**2. Find the COM port**

Open **Device Manager**. The FTDI chip on the radar board shows up as 4 virtual
COM ports:

![Device Manager showing the 4 COM ports](image/device_manager.png)

This project only uses one of them: the port connected to **channel D**. To
find it, right-click each port, open its properties, and look for the one
listed as **"USB Serial Converter D"**. Note down its COM number, because you
will need it later in the code.

![COM port properties showing USB Serial Converter D](image/channel_d.png)

**3. Check the boot switch**

Make sure the **SOP0** boot switch is set to the **Run** position.

### Software Setup

**1. Install the TI Radar Toolbox**

Download the TI Radar Toolbox from
[TI's website](https://dev.ti.com/tirex/global?id=RADAR_TOOLBOX).
This project uses version **4.00.00.05**.

**2. Open the Industrial Visualizer**

The Industrial Visualizer is a TI tool that connects to the radar and shows its
output. You'll find it in the Radar Toolbox installation folder:

`tools\visualizers\Applications_Visualizer\Industrial_Visualizer`

Run `Industrial_Visualizer.exe`.

![Industrial Visualizer folder](image/industrial_visualizer.png)

**3. Connect to the radar and load a configuration**

In the Industrial Visualizer:

1. Set **Device** to `xWRL6432`.
2. Set **CLI COM** to the COM port of channel D (the one you found in Device
   Manager).
3. Click **Connect** and check that the status changes to *Connected*.
4. Click **Select Configuration** and choose your configuration (`.cfg`) file.
5. Click **Start and Send Configuration**.

The visualizer sends the configuration to the V-LD3, and the radar output
should appear shortly after.

![Industrial Visualizer showing radar output](image/visualizer_output.png)

**4. Install Python**

Python is used to run our own code that reads the radar data.

1. Download Python from [python.org](https://www.python.org/downloads/).
2. Run the installer. On the first screen, tick **"Add python.exe to PATH"**
   before clicking *Install Now*.
3. To check that it installed, open Command Prompt and run:

   ```
   python --version
   ```

   It should print the Python version number.

**5. Install Visual Studio Code (VS Code)**

VS Code is the code editor used to write and run the Python code.

1. Download VS Code from [code.visualstudio.com](https://code.visualstudio.com/)
   and run the installer.
2. Open VS Code and click the **Extensions** icon in the left sidebar
   (or press `Ctrl+Shift+X`).
3. Search for **Python** (published by Microsoft) and click **Install**.

## Data Processing

The Industrial Visualizer is great for viewing radar data, but it can't drive
other hardware like an LED or feed a custom control panel. Writing our own
Python code gives us that control.

The visualizer is written in Python, and its source code is included when you
install the Radar Toolbox. That means we can reuse its logic for talking to the
radar and decoding its data in our own program.

![Visualizer source code in the Radar Toolbox folder](image/visualizer_source_code.png)

The visualizer does six jobs, and our Python code needs to do them too:

1. **Send the configuration** to the radar, like the visualizer's
   "Start and Send Configuration" button.
2. **Read the raw data** the radar sends over the COM port.
3. **Split the data into frames** and decode what each frame contains.
4. **Pick out what we need**, such as detected points, tracked targets or the
   human / non-human classification.
5. **Decide whether a person is in the detection zone** (detected or not
   detected).
6. **Send the result to the outputs:** the control panel now, and the LED later.

![Data flow: radar → COM port → parser → decision → output](image/data_flow.png)

### Step 1: Test the Connection

The first thing to do is check that the PC can talk to the radar board. The
repository includes a short script for this, `testConnection.py`.

**1. Install the required library**

Open Command Prompt (or the terminal in VS Code) and run:

```
pip install pyserial
```

`pyserial` lets Python read and write to the COM port. The `time` module is
already included with Python, so it doesn't need to be installed.

**2. Close the Industrial Visualizer**

Only one program can use a COM port at a time, so close the visualizer before
running the script.

**3. Set the COM port**

Open `testConnection.py` in VS Code and change `PORT` to the channel D COM port
you found earlier:

```python
PORT = "COM12"
```

**4. Run the script**

Click the **Run** button (the triangle in the top-right corner of VS Code).

The script opens the port, sends the command `sensorStop 0` to the radar, and
waits for a reply. If the radar answers with "Done", the connection works.

**Expected output**

```
Attempting to connect to radar on COM12...
Sending test command: sensorStop 0

SUCCESS: Radar board responded correctly!
Received from board:
sensorStop 0

Done

mmwDemo:/>
```

The `mmwDemo:/>` at the end is the radar's command prompt, which shows it is
ready to receive commands.

**If it doesn't work**

- **"Unexpected or no response":** check that you picked the channel D port, not
  one of the other three.
- **Error opening the port:** make sure the Industrial Visualizer (or any other
  program using the port) is closed, and that the board is plugged in.

### Step 2: Send the Config File

The radar doesn't send any data until it has been configured and started. The
configuration file (`.cfg`) is a list of commands that set up the radar, for
example how it measures, where the detection zone is, and how it tracks people.
This is the same job the Industrial Visualizer did when we clicked "Start and
Send Configuration". Now our own code does it, using `sendConfig.py`.

**Steps**

1. Press **RESET** on the radar board. The board boots at 115200 baud, and the
   script needs that.
2. Open `sendConfig.py` in VS Code and set `PORT` and `CONFIG_FILE`.
3. Click **Run**.

> **Why press RESET every time?** After the config is sent, the radar switches
> to 1250000 baud and keeps streaming data. Running the script again at 115200
> baud won't work until the board is reset.

**Result**

If everything works, every command is answered with `Done`. The line for
`baudRate` shows a different message because that is where the PC switches to
the radar's faster speed. The script finishes with "Config sent. The radar is
now running."

```
sensorStop 0                                                 -> Done
channelCfg 7 3 0                                             -> Done
chirpComnCfg 8 0 0 256 4 28 0                                -> Done
...
classifierCfg 1 3 4                                          -> Done
baudRate 1250000                                             -> PC switched to 1250000 baud
sensorStart 0 0 0 0                                          -> Done

Config sent. The radar is now running.
```

(The full output has one line per command in `app.cfg`. It is shortened here.)

If a command is not accepted, the script stops and prints the radar's reply for
that line. Press **RESET** on the radar board and run the script again.

#### Active 20 m Human-Tracking Configuration

The checked-in configuration has been extended for longer-range person tracking while
retaining the existing chirp timing. The timing remains within the project's 12.8 ms
FCC frame budget:

| Parameter | Active value | Purpose |
|---|---|---|
| `chirpComnCfg` | `8 0 0 256 4 28 0` | Stable chirp configuration |
| `chirpTimingCfg` | `6 38 0 75 59` | Stable chirp timing |
| `rangeSelCfg` | `0.1 20.0` | Tracks targets from 0.1 m to 20 m |
| `cfarCfg` | `2 8 4 3 0 9.5 0 0.5 0 1 1 1` | Lower 9.5 threshold improves long-range sensitivity |
| `boundaryBox` | `-10 10 0 20 -0.5 3` | Broad tracking volume |
| `staticBoundaryBox` | `-9 9 0.5 20 0 3` | Expanded static-target boundary |
| `presenceBoundaryBox` | `-9 9 0.5 20 0 3` | Expanded presence-detection boundary |

### Step 3: Read the Data Stream

Once the config is sent, the radar starts streaming data over the same COM
port. This step reads that data and prints it as it arrives, **without
decoding it yet**. The goal is to confirm the data is coming in and to see what
it looks like before we parse it in the next step.

`dataStream.py` does both things in one run: it sends the config file (same as
Step 2), then starts printing the data.

**Steps**

1. Press **RESET** on the radar board.
2. Open `dataStream.py` in VS Code. Check that `PORT` is your channel D port
   and `CONFIG_FILE` is the name of your config file in the root folder.
3. Click **Run**.
4. Let it run for a few seconds, then press `Ctrl+C` to stop.

**Result**

```
Streaming raw data (press Ctrl+C to stop)...

    1 bytes: 02
 1503 bytes: 01 04 03 06 05 08 07 00 03 05 05 e0 05 00 00 32 64 0a 00 01 00 00 00 00
    1 bytes: 02
  404 bytes: 01 04 03 06 05 08 07 00 03 05 05 c0 05 00 00 32 64 0a 00 02 00 00 00 00
    1 bytes: 37
 1066 bytes: 00 00 45 18 00 00 f9 12 00 00 80 14 00 00 d4 15 00 00 db 13 00 00 a1 13
    1 bytes: 02
 1471 bytes: 01 04 03 06 05 08 07 00 03 05 05 c0 05 00 00 32 64 0a 00 03 00 00 00 00
...
```

The data is raw binary, so it doesn't look like readable text. Here is what you
can already see in it:

- **Every frame starts with the same 8 bytes:** `02 01 04 03 06 05 08 07`.
  This marker tells the receiver "a new frame starts here". It appears split
  over two lines (`02`, then `01 04 03 ...`) because the script prints whatever
  has arrived at that moment, so the first byte is printed on its own.
- **The frame number counts up.** In each line that starts a frame, the byte
  just before the zeros (`01`, `02`, `03`, ...) is the frame number.
- **Each frame is split into several lines.** The lines that don't start with
  the marker (like `00 00 45 18 ...`) are the middle of a frame that arrived in
  pieces.
- **Frames have different sizes.** Each frame's size is stored near its start.
  For the first frame, the bytes `e0 05 00 00` mean 0x05E0, which is 1504
  bytes, and the two lines add up to exactly that (1 + 1503). The radar writes
  numbers with the smallest byte first, so the bytes read "backwards".

### Step 4: Parse the Data

The radar sends its results as raw bytes (Step 3). Parsing means decoding those
bytes into numbers we can use. `dataParsing.py` sends the config file (same as
Step 2), then reads the stream and decodes every frame:

1. **Find the frame.** Each frame starts with the marker `02 01 04 03 06 05 08 07`.
   The header after it contains the frame size, so we know where the frame ends.
2. **Split it into blocks.** After the header, a frame holds several blocks.
   Each block has a type number, a length, and its data.
3. **Decode the blocks we need:**
   - **Target list (type 308):** the people or objects the radar is tracking,
     with an ID, position (x, y, z in meters) and velocity (in m/s).
   - **Classifier (type 317):** how likely each target is a human or a
     non-human, as a number between 0 and 1.

In the position, x is left and right, y is the distance in front of the radar
and z is the height.

**Steps**

1. Press **RESET** on the radar board.
2. Open `dataParsing.py` in VS Code. Check that `PORT` is your channel D port
   and `CONFIG_FILE` is the name of your config file.
3. Click **Run**. Walk in front of the radar, then press `Ctrl+C` to stop.

**Result**

```
frame   322 | points  15 | targets 3
    target  0 | pos ( 0.23,  0.80,  0.03) m | vel ( 0.18, -0.03,  0.03) m/s | non-human 0.00  human 1.00
    target  1 | pos (-0.89,  1.25,  0.22) m | vel ( 0.48,  0.42,  0.12) m/s | non-human 0.50  human 0.50
    target  2 | pos ( 0.30,  2.19,  0.34) m | vel ( 0.02,  0.02, -0.01) m/s | non-human 0.50  human 0.50
frame   323 | points  15 | targets 3
    target  0 | pos ( 0.24,  0.78,  0.02) m | vel ( 0.16, -0.10,  0.01) m/s | non-human 0.01  human 0.99
    target  1 | pos (-0.89,  1.25,  0.22) m | vel ( 0.48,  0.42,  0.12) m/s | non-human 0.50  human 0.50
    target  2 | pos ( 0.30,  2.19,  0.34) m | vel ( 0.02,  0.02, -0.01) m/s | non-human 0.50  human 0.50
...
```

(Shortened. The radar sends a new frame every 150 ms.)

**How to read it**

- **Frame line:** the frame number, the number of points the radar detected
  (reflections from everything in view), and the number of targets it is
  tracking.
- **Target line:** the target's ID, its position in meters (x is left and
  right, y is the distance in front of the radar), its velocity in m/s, and
  the two probabilities. A negative y velocity means the target is moving
  toward the radar.
- **Probabilities:** non-human and human add up to 1. A value of `0.50 / 0.50`
  means the radar has not made a decision about that target yet.

**What this output shows**

- **Target 0 is a person.** Its human probability is 0.98 to 1.00 in every
  frame. Over these 8 frames (about one second), its y position drops from 0.80
  to 0.66, so the person is moving slowly toward the radar.
- **Targets 1 and 2 are undecided.** Both stay at `0.50 / 0.50`, and their
  positions barely change.

### Step 5: Classify the Targets

In Step 4 we read the radar's human / non-human probabilities. But the radar's
guess for a single frame can be wrong, or undecided. Instead of trusting one
frame, the code lets each target **vote** over several frames and decides from
the votes.

![How the voting works](image/voting.png)

Here is how it works for each target, on every frame:

1. **Radar output:** the radar gives a human and a non-human probability.
2. **Confident?** A vote is only cast if one of the probabilities is above
   0.6. If the radar is undecided (0.50 / 0.50), no vote is added.
3. **Add a vote:** human gives +1 and non-human gives -1.
4. **Keep the last 5 votes:** each target has 5 vote slots. The newest vote goes
   in and the oldest drops out.
5. **Decide the label:**
   - **Human** if the total is above 0
   - **Non-Human** if the total is below 0
   - **Unknown** if the total is 0, or if more than 1 slot is still empty

A few extra rules:

- A new target starts with all 5 slots empty, so it needs at least 4 filled
  before it gets a label. At 150 ms per frame, that is about 0.6 seconds.
- A target already labelled Human that is almost still (under 0.3 m/s towards or
  away from the radar) gets no new votes, so a person who sits still stays
  Human.
- When a target disappears, its votes are cleared.

**Steps**

1. Press **RESET** on the radar board.
2. Open `targetClassification.py` in VS Code. Check that `PORT` is your
   channel D port and `CONFIG_FILE` is the name of your config file.
3. Click **Run**. Walk into view of the radar, then press `Ctrl+C` to stop.

**Result**

```
frame   142 | points  16 | targets 1
    target  3 | pos ( 0.31,  0.67,  0.07) m | non-human 0.00  human 1.00 | votes +5 (5/5) -> Human
frame   143 | points  23 | targets 2
    target  3 | pos ( 0.29,  0.70,  0.05) m | non-human 0.00  human 1.00 | votes +5 (5/5) -> Human
    target  0 | pos (-0.23,  2.28,  0.07) m | non-human 0.50  human 0.50 | votes +0 (0/5) -> Unknown
frame   144 | points  16 | targets 2
    target  3 | pos ( 0.31,  0.71,  0.04) m | non-human 0.00  human 1.00 | votes +5 (5/5) -> Human
    target  0 | pos (-0.23,  2.26,  0.07) m | non-human 0.50  human 0.50 | votes +0 (0/5) -> Unknown
...
```

**How to read it**

- **The number after "target" is an ID.** The radar's tracker gives each target
  an ID and keeps it while it follows that target. This lets the code collect
  votes for the same target over many frames.
- **Target 3 is a person.** The radar says human with a probability of 1.00 in
  every frame, so all 5 vote slots are filled with +1 (`+5 (5/5)`) and the
  label is **Human**. The position changes slowly (y goes from 0.59 m to 0.75 m
  over these frames), so the person is close to the radar and moving only a
  little.
- **Target 0 appears in frame 143.** It is about 2.3 m away. The radar is
  undecided about it (0.50 / 0.50), so it gets no votes (`+0 (0/5)`) and stays
  **Unknown**. Its position barely changes.

**Note:** Unknown doesn't mean the target is a non-human. It means the radar
hasn't made a decision, so the code doesn't either.

### Step 6: Detection Zone

This is the final result of the project: a simple **HUMAN DETECTED** or
**NO HUMAN** status. It uses the labels from Step 5 and adds two things:

1. **A detection zone.** A target only counts if it is labelled **Human** and is
   inside the selected inner-to-outer range and angle window. The active Python
   default is **0.0 m to 20.0 m**, with a configurable range of 0.0 m to 50.0 m.
   The radar only sees about 70° to each side (set in the config), so the zone is
   a fan-shaped or annular sector in front of it.
2. **A hold time.** After the last human leaves the zone, the status stays on
   for 2 seconds (`HOLD_S`). This stops it from flickering if the radar briefly
   loses the person.

The Python zone can be adjusted interactively in `controlPanel.py` without
changing the radar configuration. `HOLD_S` remains a separate 2-second status
hold time.

**Steps**

1. Press **RESET** on the radar board.
2. Open `detectionStatus.py` in VS Code. Check that `PORT` is your channel D
   port and `CONFIG_FILE` is the name of your config file.
3. Click **Run**. Walk into the zone, stay a moment, then walk out. Press
   `Ctrl+C` to stop.

Set `VERBOSE = True` if you also want to see every target's distance and label
on each frame.

**Result**

```
frame   107 | targets 0 | humans in zone 0 | HUMAN DETECTED
frame   108 | targets 1 | humans in zone 0 | HUMAN DETECTED
...
frame   112 | targets 1 | humans in zone 0 | HUMAN DETECTED
frame   113 | targets 1 | humans in zone 0 | NO HUMAN
frame   114 | targets 1 | humans in zone 0 | NO HUMAN
...
```

**How to read it**

Each line shows the frame number, how many targets the radar is tracking, how
many humans are inside the zone, and the final status.

At frame 113 the status changes from **HUMAN DETECTED** to **NO HUMAN**. After
that, there is no human in the zone (`humans in zone 0`), so the status stays at
**NO HUMAN**, even though the radar is still tracking other targets.

## Data Visualization

### Control Panel

So far, the results only appear as text in the terminal. This stage shows them
in a live window instead, designed after RFbeam's K-LD7 control panel.

`controlPanel.py` does everything from the previous stage (it sends the config,
reads the data, classifies the targets and decides the detection status) and
then draws the result on a control panel.

**Steps**

1. Install the plotting library:

   ```
   pip install matplotlib
   ```

2. Press **RESET** on the radar board.
3. Open `controlPanel.py` in VS Code. Check that `PORT` is your channel D port
   and `CONFIG_FILE` is the name of your config file.
4. Click **Run**. The control panel opens after the config has been sent.
5. Walk around in front of the radar and watch the panel update.
6. Close the window (or press `Ctrl+C` in the terminal) to stop.

**Result**

![Control panel](image/control_panel.png)

This is the control panel while the radar is running:

- **The radar view (top)** is a top-down map of the area in front of the radar.
  The radar sits at the bottom centre. The plot spans **50.0 m** and shows
  concentric **5 m** rings from `0 m` to `50 m`.
- **The yellow area** is the adjustable detection zone. It opens at
  **0.0 m to 20.0 m** and can be extended to 50 m. Only humans inside both the
  selected range and angle window count towards the detection result.
- **The circles** are the targets the radar is tracking. They move on the panel
  as people or objects move in front of the radar. The legend in the top right
  corner shows how each target has been classified. Tracking circles are
  3.5–4 px so close-range targets remain crisp and separate.
- **The Settings panel** provides dual-handle Angle (`-70°` to `+70°`) and
  Range (`0.0 m` to `50.0 m`) controls. Slider handles use a black hover/drag
  state, and the pill-style **Flip Left/Right** switch mirrors only radar
  angles, target X-coordinates, the zone wedge, and the left/right Angle
  indicator.
- **The three status boxes** below the radar are centered from left to right:
  **Detection:**, **Direction:**, and **Angle:**. Detection is green when a
  human is in the active zone, Direction indicates movement direction, and Angle
  indicates which side of the flipped/unflipped radar view is active.

The panel opens maximized when supported and recalculates the Settings widget
positions on resize. Radar, wedge, target, and slider updates use
`draw_idle()` to keep the UI responsive without recreating patches.

---

> **Note:** The final result shown here is not the finished product. This project
> is a guide to working with the data from the radar sensor and bringing it into
> your own system. The control panel in particular needs more work. You can add
> more panels and features to it, and you can also add other hardware, such as a
> microcontroller or other components that act as physical outputs (for example,
> the LED mentioned earlier).

## System Architecture & Development Roadmap

The current implementation runs on a PC: the V-LD3-EVAL streams UART frames,
Python decodes the TLVs and classifier results, and the control panel presents
the live detection state. The next phase moves the sensor decision path closer
to the hardware and adds ESP32 connectivity.

```text
V-LD3-EVAL <-- UART --> ESP32 <-- Serial / WiFi --> PC Control Panel
                            |
                            +--> LED status output
                            +--> Relay trigger
```

### ESP32 Integration Milestones

| Step | Milestone | Implementation target |
|---|---|---|
| 1 | Hardware wiring & UART bridge | Connect the ESP32 UART lines to the V-LD3-EVAL and verify stable frame transfer. |
| 2 | On-device TLV parsing & zone filtering | Parse target and classifier TLVs on the ESP32, then filter by the active `Range` and `Angle` limits. |
| 3 | Physical GPIO outputs | Drive an LED for detection status and a relay for external equipment triggering. |
| 4 | Two-way Serial and WiFi communication | Send UI `Request Payload` settings to the ESP32 and return `Raw / Respond + Data` sensor packets and status. |
| 5 | Field testing & documentation | Test at 1 m–20 m, tune thresholds and boundaries, record final wiring, and update the project documentation. |

For the ESP32 integration, the control range remains tied to the active
0.0 m–20.0 m human-tracking configuration, while the panel retains a 50.0 m
display scale and 5 m grid for consistent visualization and future tuning.

## References

1. RFbeam Microwave GmbH. *V-LD3 Evaluation Kit.*
   https://rfbeam.ch/product/v-ld3-evaluation-kit/
2. RFbeam Microwave GmbH. *V-LD3 Object Tracking Sensor.*
   https://rfbeam.ch/product/v-ld3-object-tracking-sensor/
3. Texas Instruments. *TI Radar Toolbox.*
   https://dev.ti.com/tirex/global?id=RADAR_TOOLBOX
4. Python Software Foundation. *Python downloads.*
   https://www.python.org/downloads/
5. Microsoft. *Visual Studio Code.*
   https://code.visualstudio.com/
6. *pySerial.* https://pypi.org/project/pyserial/
7. *Matplotlib.* https://matplotlib.org/
8. Texas Instruments. *mmWave Applications Visualizer User Guide.*
   https://dev.ti.com/tirex/explore/content/radar_toolbox_3_20_00_04/tools/visualizers/Applications_Visualizer/docs/mmWave_Applications_Visualizer_User_Guide.html
9. Texas Instruments. *Motion Presence Detection Demo Tuning Guide.*
   https://dev.ti.com/tirex/explore/node?a=BHQ90AU__05.05.03.00&isTheia=false&node=A__AN9vZ-Gd9Hh45ZntiYu7KA__MMWAVE-L-SDK__BHQ90AU__05.05.03.00&r=BHQ90AU__05.05.04.02
10. RFbeam Microwave GmbH. *K-LD7 Evaluation Kit control panel.*
    https://rfbeam.ch/product/k-ld7-eval-evaluation-kit/
