# GVS: Galvanic Vestibular Stimulation for VR Motion Sickness

This project reduces VR motion sickness (cybersickness) with **Galvanic Vestibular Stimulation (GVS)**.
When the player's virtual vehicle accelerates sideways, a small, safety-limited current is passed between
two electrodes behind the ears (on the mastoids). This gives the inner ear a matching sideways / roll
sensation, so what the player sees and what their balance system feels agree.

The system has three parts:

| Part | What it does | Where it is |
|---|---|---|
| **Unity scripts** (C#) | Measure the virtual vehicle's sideways acceleration, turn it into a safe current command, stream it to the stimulator over Bluetooth LE, and show live debug data | [`unity/`](unity) |
| **BLE package** (C# + native DLL) | Lets Unity talk to Bluetooth LE devices on Windows | [`adabru.ble_winrt_dll/`](adabru.ble_winrt_dll) |
| **Stimulator** (ESP32 firmware + PCB) | Receives the command, drives a current pump through a DAC, measures the real current, and enforces its own safety limits | [`firmware/`](firmware), [`kicad/`](kicad), [`ltspice/`](ltspice), [`enclosure/`](enclosure) |

> **Safety first.** This is a student research prototype, not a medical device. Current is hard-limited
> to **3000 µA (3 mA)**, below the 3.5 mA safety threshold. Always test on a **test resistor** before a
> person is connected, and run the stimulator from a **battery**, never from a mains-powered USB connection,
> while electrodes are on a person. See [Safety](#safety).

---

## Contents

1. [How the system works](#how-the-system-works)
2. [Repository layout](#repository-layout)
3. [Requirements](#requirements)
4. [Adding GVS to a Unity project (step by step)](#adding-gvs-to-a-unity-project-step-by-step)
5. [GVS Controller settings](#gvs-controller-settings)
6. [Tuning: sensitivity and direction](#tuning-sensitivity-and-direction)
7. [Debug overlay](#debug-overlay)
8. [Bluetooth protocol](#bluetooth-protocol)
9. [Firmware](#firmware)
10. [Safety](#safety)
11. [Troubleshooting](#troubleshooting)
12. [Known limitations and to-dos](#known-limitations-and-to-dos)

---

## How the system works
<img width="2048" height="1071" alt="System_Layout" src="https://github.com/user-attachments/assets/b79db0b7-8781-43eb-9ae2-ec4847bc0147" />

### What Unity does, step by step

1. **Sample the vehicle's motion.** On every physics step, `GVSController` reads the velocity of the
   vehicle's Rigidbody at the position of the player's head. It deliberately uses the **vehicle**, not the
   headset: real head movement is already felt by the inner ear and must never drive stimulation.
2. **Compute acceleration.** `a = (v_now − v_previous) / Δt`, in world space.
3. **Reject spikes.** Accelerations above 50 m/s² (or, in the position-based modes, jumps faster than
   50 m/s) are treated as teleports, respawns or snap turns and contribute nothing.
4. **Project onto the ear-to-ear axis.** `a_lat = a · head.right`. Projecting *after* differentiating means
   turning the head alone cannot create a false acceleration.
5. **Smooth.** An exponential moving-average low-pass filter removes frame-to-frame noise:
   `y ← y + α(x − y)`, with `α = 1 − e^(−smoothingSpeed · Δt)`. The default (50) is a time constant of about 20 ms.
6. **Map to a current.** Below the deadzone (0.5 m/s²) the output is 0. Above it, the current rises linearly
   to the maximum (3000 µA) at `Max Expected Accel` (15 m/s²):
   `I = Imax × (|a_lat| − deadzone) / (maxExpectedAccel − deadzone)`.
   The sign of `a_lat` sets the polarity (`direction` 0 or 1); `Invert Direction` flips it.
7. **Apply safety limits and send** (sender thread, 100 times a second):
   - The current is clamped to `Max Amplitude` and to the hard-coded 3000 µA ceiling.
   - The rate of change is limited to 10 000 µA/s and 100 µA per packet, and polarity changes ramp through zero.
   - The output ramps to 0 if the motion data is older than 100 ms, the game is paused, loses focus, the
     component is disabled, or the link is dropping.
   - Every tick is sent, even if nothing changed. This heartbeat lets the ESP32 detect a silent link.
8. **Receive telemetry.** The ESP32 notifies every 12 ms with the measured current, the intensity-dial
   setting and the battery level. Unity shows these in the Inspector and on the debug overlay.

### What the ESP32 does

- Accepts current commands only after a `START` (it is "armed"), and disarms and zeroes on `STOP` or disconnect.
- Multiplies the commanded current by the intensity dial (10 % to 100 %) and caps it again at 3000 µA.
- Ramps the DAC output (25 µA per 2 ms) and drives the Howland current pump, which pushes that current
  through the electrodes.
- Sets the output to 0 if no packet arrives for 200 ms (watchdog).
- Reads the real current with the INA219 and notifies Unity every 12 ms.
- E-stop and sleep buttons zero the output, send one `STOP` packet and shut Bluetooth down. The e-stop
  stays latched until the board is power-cycled.

---

## Repository layout

```
unity/                          Unity scripts → copy into your project's Assets/
  GVSController.cs              motion → current pipeline, safety limits, BLE threads, telemetry
  GVSDebugOverlay.cs            on-screen stats and sent-vs-measured current graph (PC monitor only)
adabru.ble_winrt_dll/         Unity package → copy into your project's Packages/
  Package.json                  package description
  Plugins/BleWinrtDll.dll       native Windows BLE library (WinRT)
  Runtime/BleApi.cs             C# wrapper for the DLL (patched for this project)
  Runtime/adabru.ble_winrt_dll.asmdef
enclosure/                    STL files for device enclosure
firmware/                     ESP32 Arduino sketches (see Firmware)
kicad/Balance_GVS/            PCB schematic and layout (ESP32, Howland pump, battery and charging)
ltspice/                      circuit simulations (Howland pump, safety circuit)
```

Two other branches contain complete Unity projects that already use these files:
`Unity_BLE_and_Slider_Demo` (joystick test demo) and `Unity_Racing_Game` (VR racing game).

---

## Requirements

**PC and Unity**
- Windows 10 or 11 with a Bluetooth LE adapter (built-in or USB dongle). **Windows only**: the BLE DLL uses
  the Windows Runtime Bluetooth API.
- Unity **2022.3 LTS** (tested with 2022.3.62f3).
- For VR: XR Plugin Management with **OpenXR** (tested with a Quest 2 over Link and the Oculus Touch controller profile).
- **Active Input Handling = Both** (Edit → Project Settings → Player → Other Settings). The overlay's keyboard
  shortcuts use the old Input Manager; with "Input System Package (New)" only, they do nothing.

**Firmware**
- Arduino IDE with the **ESP32** board package (provides `BLEDevice`).
- Libraries: **Adafruit MCP4725** and **Adafruit INA219** (Library Manager).

---

## Adding GVS to a Unity project (step by step)

The finished layout inside your Unity project:

```
YourUnityProject/
├── Assets/
│   └── Scripts/
│       └── GVS/
│           ├── GVSController.cs
│           └── GVSDebugOverlay.cs
└── Packages/
    ├── manifest.json            (leave as is)
    └── adabru.ble_winrt_dll/
        ├── Package.json  (+ .meta)
        ├── Plugins/
        │   └── BleWinrtDll.dll  (+ .meta)
        └── Runtime/
            ├── BleApi.cs  (+ .meta)
            └── adabru.ble_winrt_dll.asmdef  (+ .meta)
```

### Step 1: Add the BLE package to `Packages/`

1. Close Unity (safest; Unity also picks up the change when it regains focus).
2. Copy the **whole** `adabru.ble_winrt_dll` folder from this repository into your project's **`Packages/`**
   folder (the folder that contains `manifest.json`), **including all `.meta` files**.
   A folder placed directly in `Packages/` is an *embedded package*: Unity loads it automatically.
   Do **not** add anything to `manifest.json`.
3. Open the project. In **Window → Package Manager**, choose **Packages: In Project**. You should see
   **"UWP BLE Packed as C++ WinRT DLL"** (version 0.1.0).
4. Check that `Packages/adabru.ble_winrt_dll/Plugins/BleWinrtDll.dll` is about **186 KB**. If it is only a
   few hundred bytes, it is a Git LFS pointer, not the real DLL (see [Troubleshooting](#troubleshooting)).

Important:
- **Use only this copy.** Do *not* also install adabru's package from GitHub, and do *not* put any other
  `BLE.cs`, `BleApi.cs` or `BleWinrtDll.dll` in `Assets/`. Two copies cause errors such as
  `CS0426 ... PacketWriter does not exist` or `Multiple plugins with the same name`.
- `BleApi.cs` here is **patched**: it adds non-blocking writes, safe scan callbacks and notification draining,
  which `GVSController` needs. The original version from GitHub will not compile with these scripts.

### Step 2: Add the GVS scripts to `Assets/`

1. Create the folder `Assets/Scripts/GVS/` (any folder under `Assets/` works).
2. Copy `GVSController.cs` and `GVSDebugOverlay.cs` from this repository's `GVS/` folder into it.
3. Wait for Unity to compile. The Console should show no errors. Unity creates the `.meta` files itself;
   commit them along with the scripts.

### Step 3: Project settings

- **Edit → Project Settings → Player → Other Settings → Active Input Handling = Both** (Unity restarts).
- For VR: **Edit → Project Settings → XR Plug-in Management**, tick **OpenXR** for Windows, and under
  **OpenXR** add the interaction profile for your controllers (e.g. Oculus Touch Controller Profile).

### Step 4: Connect the scripts to your scene

1. **Select the vehicle the player rides in**, i.e. the GameObject that has its **Rigidbody** (in the racing
   game this is `PlayerCar`).
2. **Add Component → GVS Controller**.
3. **Add Component → GVS Debug Overlay** on the same object (optional, but very useful).
4. Fill in the GVS Controller's references:

   | Field | Set it to | Why |
   |---|---|---|
   | **Motion Source** | The vehicle root (the object with the Rigidbody) | Its motion is what the player *sees* and what drives the current |
   | **Head Transform** | The XR camera, e.g. `XR Origin/Camera Offset/Main Camera` | Used only to know which way is "right" for the player's head |
   | **Target Device Name** | `ESP32-Brocoli` (must match `DEVICE_NAME` in the firmware) | The ESP32 is found by its advertised name |

   If left empty, Motion Source falls back to the object the script is on and Head Transform falls back to
   `Camera.main`. Set them explicitly anyway: if your scene has more than one camera tagged `MainCamera`,
   the fallback can pick the wrong one.
5. **Untick `Log Received Packets`** for normal use (it prints about 80 Console lines per second and lowers
   the frame rate).
6. Leave **Manual Mode** off (it is for bench tests; see [settings](#gvs-controller-settings)).

**Rules**
- Use **one GVSController per scene**. The BLE DLL has one global state, so only one script may use it at a time.
- Never set **Motion Source** to the headset camera. The script warns in the Console if you do.

### Step 5: Hook it into your game's events (recommended)

```csharp
GVSController gvs = player.GetComponent<GVSController>();

// After teleporting / respawning the vehicle, so the jump is not read as an acceleration:
if (gvs != null) gvs.ResetKinematicsState();

// When the player no longer sees the vehicle move (e.g. race finished, end camera shown):
// the current ramps to 0, the Bluetooth link stays connected. Set enabled = true to resume.
if (gvs != null) gvs.enabled = false;
```

Switching scenes needs nothing extra: the old scene's controller sends `STOP` and disconnects, and the new
scene's controller waits until that has finished, then reconnects by itself (a few seconds).

### Step 6: Run it

1. Flash the firmware (see [Firmware](#firmware)) and power the stimulator. Test with a **resistor**, not a person, first.
2. Press **Play**. The overlay tag (top-left of the Game view) shows `NO LINK` while scanning and
   **`LINK`** (green) once connected. The GVS Controller's **Ble Status** field shows each stage:
   Scanning → Found → Discovering → Subscribing → Sending START → **Streaming**.
3. Drive, and watch the overlay: press **F1** for the details and **F2** for the current graph.

---

## GVS Controller settings

All settings are in the Inspector. Defaults are in brackets.

**Tracking references**

| Setting | Meaning |
|---|---|
| Motion Source | Vehicle / rig root whose virtual motion drives the current. Never the HMD camera. |
| Head Transform | XR camera; gives the head's left-right axis. |
| Sampling Mode [Auto] | Auto: non-kinematic Rigidbody → `RigidbodyVelocity`; kinematic Rigidbody → `FixedUpdatePosition`; no Rigidbody → `LateUpdatePosition`. Sample in the same loop that moves the object, or the velocity aliases. |

**BLE configuration**

| Setting | Meaning |
|---|---|
| Target Device Name [`ESP32-Brocoli`] | Advertised name to connect to (case-insensitive). |
| Device Id [empty] | Optional fixed Windows device ID; if set, scanning is skipped. Leave empty. |
| Target Mac Address [empty] | Optional extra filter, if two boards share a name. |
| Service / characteristic UUIDs | Must match the firmware (see [Bluetooth protocol](#bluetooth-protocol)). |
| Scan Timeout Seconds [8] | If the device is not found in this time, BLE is reset and the scan restarts (forever). |
| Notify Timeout Seconds [2] | This long without data from the ESP32 = link lost → reconnect. 0 disables it. |

**Streaming**

| Setting | Meaning |
|---|---|
| Send Rate Hz [100] | Packets per second (20 to 100). Every tick is sent (heartbeat). |
| Stale Timeout Ms [100] | If the motion target is not refreshed for this long, the output ramps to 0. |
| Zero Output When Unfocused [on] | Ramp to 0 when the game loses focus (e.g. headset menu open). |

**Motion mapping**

| Setting | Meaning |
|---|---|
| Accel Deadzone [0.5 m/s²] | Below this, the current is 0. |
| Max Expected Accel [15 m/s²] | Acceleration that gives the full current. **Lower = more sensitive.** |
| Spike Reject Accel [50 m/s²] | Larger accelerations are ignored as teleports or snap turns. |
| Teleport Speed Threshold [50 m/s] | Speed jumps above this are ignored (position-sampling modes). |
| Use Smoothing [on], Smoothing Speed [50] | Low-pass filter; 50 ≈ 20 ms time constant. Higher = less smoothing. |
| Yaw Rate Gain [0] | Optional: adds yaw rate × gain, so turning on the spot also stimulates. 0 = off. |
| Max Yaw Rate Deg Per Sec [360] | Faster yaw is treated as a snap turn and ignored. |
| Invert Direction [off] | Swaps the polarity. Use it if the electrodes are wired the other way round. |

**Hardware limits**

| Setting | Meaning |
|---|---|
| Max Amplitude Micro Amps [3000] | Current at full scale. Can never exceed the hard-coded 3000 µA. |
| Slew Rate Micro Amps Per Sec [10000] | Fastest allowed change in current. |
| Max Step Per Packet Micro Amps [100] | Largest change between two packets. |
| Stimulation Frequency [0] | Written to the packet's frequency field; 0 = DC. Not used by the current firmware. |

**Manual test input** (bench tests without driving)

| Setting | Meaning |
|---|---|
| Manual Mode | Ignore the vehicle; use Manual Input instead. |
| Manual Input [-1 … +1] | Off: treated as an acceleration (× Max Expected Accel) and sent through the normal filter and mapping. |
| Manual Relative To Rig | The manual input is a rig acceleration, so turning the head changes the result. |
| Manual Input Is Current | On: Manual Input × Max Amplitude is the signed current directly (skips the deadzone, filter, mapping and Invert Direction; caps and ramps still apply). |

**Read-only telemetry** (watch these during Play): raw and smoothed lateral acceleration, world acceleration,
target before the ramp, amplitude and direction actually sent, `Is Ble Ready`, `Ble Status`, connected device,
connection attempts, sessions started (more than 1 = it reconnected), measured send rate, rejected spikes,
notifications received, wrong-size packets, and the **last received packet** (direction, intensity dial,
measured µA, battery %).

**Useful from other scripts**: `ResetKinematicsState()`, `GVSController.LatestReceivedPacket`,
`GVSController.HasReceivedPacket`, `isBleReady`, `bleStatus`, `SecondsSinceLastNotification`.

---

## Tuning: sensitivity and direction

### Sensitivity

The current for a given sideways acceleration is set by **Max Expected Accel** (and **Accel Deadzone**).
For example, in a 5 m/s² turn:

| Max Expected Accel | Current sent |
|---|---|
| 15 (default) | ≈ 930 µA |
| 10 | ≈ 1420 µA |
| 8 | ≈ 1800 µA |
| 6 | ≈ 2450 µA |

Anything at or above Max Expected Accel is capped at full current. To choose a value, drive with the
overlay expanded (F1) and read **smoothed a_lat** in a hard turn. Also check the **intensity dial** on the
stimulator: the electrodes receive Unity's current × the dial setting (10 % to 100 %).

### Direction

GVS makes people sway **toward the anode** (positive electrode). For a car, a natural choice is: in a right
turn the anode is on the **left** (outside) mastoid, so the player leans outward as in a real car. Set it on
the bench with a **test resistor**, not a person:

1. In Play, tick **Manual Mode** and **Manual Input Is Current**, set **Manual Input** to +0.2 (direction 1, small current).
2. Measure the voltage across the electrode leads with the multimeter's red probe on the **left**-mastoid lead.
3. Positive reading → the left electrode is the anode for direction 1 → leave **Invert Direction off**.
   Negative → turn it **on**.
4. Untick Manual Mode, set Invert Direction **outside Play mode**, and save the scene. Inspector changes made
   during Play mode are lost when Play stops.

---

## Debug overlay

`GVSDebugOverlay` draws on the **PC monitor / Game view only** (not inside the headset) and never changes anything.

| Control | Action |
|---|---|
| **F1**, **`** or **left thumbstick click** | Cycle: one-line tag → expanded → hidden |
| **F2** | Show / hide the current graph |

- **Tag line**: link status (green `LINK` / amber / red), packets per second, current sent, FPS, battery
  (rounded to the nearest 5 %).
- **Expanded view**:
  - CONNECTION: status, reconnects, time since the last data, wrong-size packet warnings.
  - RECEIVED: direction, measured µA, intensity dial %, expected µA, battery %.
  - SENT: target before the ramp, the packet sent, the limits.
  - MOTION MATH: sampling mode, world acceleration, head axis, lateral acceleration, smoothing and mapping.
- **Graph** (last 10 s, fixed scale −3.5 mA to +3.5 mA, a labelled line every 0.5 mA, **red lines at the
  ±3.0 mA limit**):
  - **orange** = current sent
  - **yellow** = sent × dial (what should flow)
  - **blue** = measured by the INA219

  If the blue trace has the opposite sign to the orange one, tick **Invert Measured**.
- If your game uses the left stick click for something else, untick **Toggle With Left Stick Click**.

---

## Bluetooth protocol

| Item | UUID | Properties |
|---|---|---|
| Service | `19b10000-e8f2-537e-4f6c-d104768a1214` | |
| Notify ("sensor"), ESP32 → Unity | `19b10001-e8f2-537e-4f6c-d104768a1214` | READ, NOTIFY, INDICATE (+ BLE2902 descriptor) |
| Write ("DAC"), Unity → ESP32 | `19b10002-e8f2-537e-4f6c-d104768a1214` | WRITE, WRITE_NR |

**Packet: 11 bytes, packed, little-endian, same layout in both directions.**

| Byte(s) | Field | Type | Unity → ESP32 | ESP32 → Unity |
|---|---|---|---|---|
| 0 | `command` | uint8 | 0 = STOP, 1 = START, 2 = DATA | 2 = DATA, or 0 = STOP (e-stop / sleep) |
| 1 | `direction` | uint8 | polarity 0 / 1 | polarity |
| 2–5 | `frequency` | int32 | unused (0 = DC) | intensity dial, % (10 to 100) |
| 6–9 | `amplitude` | int32 | commanded µA (≥ 0) | measured µA (signed, from the INA219) |
| 10 | `battery` | uint8 | always 0 | battery charge, % |

Firmware struct:

```cpp
struct __attribute__((packed)) GVSPacket {
  uint8_t command;
  uint8_t direction;
  int32_t frequency;
  int32_t amplitude;
  uint8_t battery;
};
static_assert(sizeof(GVSPacket) == 11, "GVSPacket must be 11 bytes");
```

**Sequence**
- **Connect**: scan by name → discover services and characteristics → subscribe to notifications →
  `START` sent 3 times → `DATA` every 10 ms (100 Hz).
- **Shutdown**: `STOP` sent twice, then the device is closed.
- **ESP32 → Unity**: one `DATA` notify every 12 ms while connected.

Writes use *write-without-response*, so a lost `START` or `STOP` fails safe: without `START` the ESP32 never
arms, and without `STOP` its 200 ms watchdog and disconnect handler zero the output.

**Link loss**: Unity reconnects automatically if no data arrives for 2 s, if no data arrives within 5 s of
connecting, or if the ESP32 sends `STOP`. It does a full reset each time (stop scanning, close the device so
Windows drops the link and the ESP32 can advertise again), waits 1 s and scans again.

---

## Firmware

| Sketch | Purpose |
|---|---|
| `gvs_packet_comm_con/` | **Main stimulator firmware**: BLE server, packet handling, DAC ramping, INA219 telemetry, intensity dial, e-stop and sleep. |
| `joint_comm_and_control/` | Earlier, simpler BLE + DAC version (kept for reference). |
| `basic_pcb_io/` | Board test: LEDs, buttons, switches, potentiometer, and setting the DAC from the Serial Monitor. |
| `set_default_dac/` | **Run once** per board: stores mid-scale (0 µA) in the MCP4725's EEPROM so the DAC powers up at 0 µA, then re-flash the main sketch. |

Each sketch folder keeps the INA219 driver in its own tab (`ina219.ino`).

**Main firmware structure** (FreeRTOS tasks on core 1; Bluetooth runs on core 0):

| Task | Priority | Job |
|---|---|---|
| `buttonTask` | 5 | E-stop and sleep buttons, every 2 ms, debounced |
| `writeHardwareTask` | 4 | Only task that writes the DAC; ramps 25 µA per 2 ms |
| `UnityReadTask` | 3 | Applies received packets; 200 ms watchdog |
| `PotTask` | 2 | Reads the intensity dial every 10 ms (floor 10 %) |
| `StatusTask` | 1 | Reads the INA219 and notifies Unity every 12 ms |

**Pins**: MCP4725 DAC on I2C `Wire1` (SDA 18, SCL 19, address 0x60); INA219 on `Wire` (address 0x40);
intensity dial GPIO 33; e-stop GPIO 23; sleep GPIO 32 (both active-HIGH with pull-downs). Advertised name:
`ESP32-Brocoli`.

> **The Unity scripts expect the 11-byte packet** (with the `battery` byte). If the firmware in this folder
> still defines a 10-byte `GVSPacket`, add the `battery` field and change the `static_assert` to 11, as shown
> in [Bluetooth protocol](#bluetooth-protocol). Unity ignores packets of any other size and reports
> "Received 10 bytes".

---

## Safety

Several independent layers limit the current:

| Layer | Limit |
|---|---|
| Unity | Hard ceiling of 3000 µA in code (`HardMaxAmplitudeMicroAmps`, not an Inspector field) |
| Unity | Inspector cap (Max Amplitude), clamped again just before every packet |
| Unity | Slew limit 10 mA/s and 100 µA per packet; polarity changes ramp through zero |
| Unity | Output ramps to 0 on stale motion data (100 ms), pause, focus loss, component disabled, or link loss |
| Unity | Teleport / spike rejection, so jumps in position never become current |
| ESP32 | Independent 3000 µA cap; output only while armed by `START` |
| ESP32 | Output zeroed on `STOP`, on disconnect, and after 200 ms without packets (watchdog) |
| ESP32 | Intensity dial scales everything down (10 % to 100 %) |
| ESP32 | E-stop button (latched until power-cycled) and sleep button |
| Hardware | DAC powers up at 0 µA (after running `set_default_dac`) |

**Before using it on a person**
- Test on a **test resistor** (about 1 to 2 kΩ) first, and check the measured current on the F2 graph.
- Run the stimulator from its **battery**, not a mains-powered USB cable, while electrodes are on a person.
- The e-stop is currently firmware-only (it depends on the ESP32 and I2C working); see the to-dos below.

---

## Troubleshooting

| Symptom | Cause and fix |
|---|---|
| `DllNotFoundException: BleWinrtDll.dll` | The DLL is a Git LFS pointer (a tiny text file) or missing. Run `git lfs install` and `git lfs pull` (for repositories that use LFS), or copy the real 186 KB DLL. |
| `CS0426 ... PacketWriter does not exist`, or `Multiple plugins with the same name` | A second BLE wrapper or DLL is in the project (e.g. under `Assets/` or installed from GitHub). Keep only `Packages/adabru.ble_winrt_dll`. |
| Overlay stays `NO LINK`, status "Scanning…" | ESP32 off, out of range, already connected to another PC, or the name doesn't match `Target Device Name`. Power-cycle the ESP32; it keeps retrying by itself. |
| "connected, but no data within 5 s" | The notification subscription didn't take. Unity resets and retries automatically. |
| "Received 10 bytes, not a 11-byte GVS packet" | The firmware has no `battery` byte yet; see [Firmware](#firmware). (16 bytes = the firmware struct is not packed.) |
| "Waiting for the previous scene's BLE connection to close…" | Normal after a scene switch; it connects again once the old scene has finished closing. |
| Measured current is always 0 | No current path (no resistor or electrodes connected), the dial is at minimum, or the ESP32 was never armed. |
| Low frame rate | Untick `Log Received Packets`. |
| Invert Direction "does nothing" | It was changed in Play mode (lost when Play stops) or in a different scene. Set it in Edit mode in every scene that has a GVS Controller. |

---

## Known limitations and to-dos

- **Windows only** (the BLE DLL uses the Windows Runtime Bluetooth API). The rest of `GVSController` is
  platform-independent; other platforms would need a different BLE backend.
- **Calibration**: measure µA per DAC count and the DAC's zero offset (`DAC_ZERO`, 2047) on a test resistor.
- **Polarity**: confirm the direction setting on the bench (see [Direction](#direction)).
- **START confirmation**: a lost `START` is safe (output stays 0) but not reported in Unity; the firmware could
  report "not armed" so Unity can re-send.
- **Hardware e-stop**: add a relay or switch in the electrode path so the e-stop does not depend on the ESP32 and I2C.

---

*BLE library: `BleWinrtDll` by Adam Brunnmeier (adabru), with a patched C# wrapper for this project. https://github.com/adabru/BleWinrtDll*
