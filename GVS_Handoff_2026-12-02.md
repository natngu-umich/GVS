# GVS Project – Context Handoff (2 Dec 2026)

Paste this at the start of a new chat, then attach the current versions of the files in section 3.
It replaces the earlier handoff. Everything here is committed (latest commit `5624890`, branch
`Unity_BLE_and_Slider_Demo`, repo `natngu-umich/GVS`).

---

## 1. What the project is

A Unity VR system that counteracts VR cybersickness with **Galvanic Vestibular Stimulation (GVS)**.
When the player's virtual vehicle accelerates sideways, a small current across the mastoids gives the
inner ear a matching roll / sideways sensation. School project; my teacher reviews it.

- **PC:** Unity **2022.3.62f3** on Windows. BLE through `BleWinrtDll.dll` (adabru's WinRT wrapper), via a patched C# wrapper (`BleApi.cs`).
- **VR:** XR Plugin Management 4.7.0 + OpenXR 1.14.3 (Oculus Touch profile), Input System 1.14.0, Active Input Handling = **Both** (old `Input.GetKey` still used for keyboard shortcuts).
- **Device:** ESP32 advertising as **`ESP32-Brocoli`** (MAC `20:50:0d:d9:81:92`):
  - MCP4725 12-bit DAC (0x60) on `Wire1` (SDA 18, SCL 19) → Howland current pump → electrodes;
  - INA219 current sensor on `Wire` (driver in its own `ina219.ino` tab: `ina219Init()`, `readCurrent_uA()`);
  - intensity potentiometer ("intensity dial") on GPIO 33;
  - e-stop button GPIO 23, sleep button GPIO 32 (active-HIGH, pull-downs).
- **Safety limit:** must stay under 3.5 mA; hard-capped at **3000 µA** in Unity and firmware.
- **Electrodes are currently mounted swapped** relative to the original convention (see section 9).

## 2. BLE protocol (unchanged)

| Item | UUID | Properties |
|---|---|---|
| Service | `19b10000-e8f2-537e-4f6c-d104768a1214` | |
| Notify ("sensor"), ESP32 → Unity | `19b10001-e8f2-537e-4f6c-d104768a1214` | READ, NOTIFY, INDICATE (+ BLE2902 descriptor) |
| Write ("DAC"), Unity → ESP32 | `19b10002-e8f2-537e-4f6c-d104768a1214` | WRITE, WRITE_NR |

**Packet:** 10 bytes, packed, little-endian, same layout both ways (firmware struct has `__attribute__((packed))` and a `static_assert(sizeof == 10)`).
```
uint8_t command;    // 0 = STOP, 1 = START, 2 = DATA
uint8_t direction;  // 0 / 1 polarity
int32_t frequency;  // Unity -> ESP32: unused (0 = DC). ESP32 -> Unity: intensity dial % (10-100)
int32_t amplitude;  // Unity -> ESP32: commanded uA (>= 0). ESP32 -> Unity: measured uA (signed, INA219)
```
**Sequence:** Unity sends START (now 3x on connect), then DATA every tick at 100 Hz (heartbeat), STOP (2x) on shutdown.
Firmware only applies DATA while armed (after START); `onDisconnect` disarms and zeroes; 200 ms with no packet → target 0 (stays armed).
ESP32 notifies `{DATA, dir, dial %, measured uA}` every 12 ms **while connected**; on e-stop/sleep it notifies `{STOP,0,0,0}` once, then shuts BLE down.
Firmware real current = Unity's µA × dial fraction (`unity_amp = target * last_pot`), so the ESP32's Serial "unity val" is the scaled value, always positive, with `dir` printed separately.

## 3. Files (current state) and where they live

| File | Location in the demo project | Purpose |
|---|---|---|
| `GVSController.cs` (1170 lines) | `Assets/GVS/` | BLE session loop, safety limits, 100 Hz sender, receiver, motion math |
| `GVSDebugOverlay.cs` (334 lines) | `Assets/GVS/` | Monitor-only stats overlay + sent-vs-measured graph |
| `BleApi.cs` (386 lines) + `BleWinrtDll.dll` | `Packages/adabru.ble_winrt_dll/` (embedded package: `Runtime/BleApi.cs`, `Plugins/BleWinrtDll.dll`, `Package.json`, `.asmdef`, all `.meta`s) | Patched managed wrapper + the DLL |
| `GVSJoystickRampDemo.cs` (235 lines) | `Assets/GVS/` | Exhibition joystick demo (demo only) |
| `Editor/GVSDemoSceneBuilder.cs` (151 lines) | `Assets/GVS/Editor/` | Menu **GVS → Build Joystick Demo Scene** (demo only) |
| `GVSJoystickDemo.unity` | `Assets/Scenes/` | The demo scene |

**Moving to the racing project — what to bring:**
- `GVSController.cs`, `GVSDebugOverlay.cs`, and the **whole** `Packages/adabru.ble_winrt_dll/` folder (keep the `.meta` files). Do **not** also add the adabru package from GitHub in `manifest.json`, and do not put any other `BLE.cs` / `BleWinrtDll.dll` copy in `Assets/` — two `BLE` classes / two DLLs caused compile errors before (CS0426 "PacketWriter does not exist", "Multiple plugins with the same name").
- The DLL is stored with **Git LFS** (`.gitattributes`: `*.dll lfs`). Every machine needs `git lfs install`, or the DLL arrives as a tiny pointer file → `DllNotFoundException`.
- `GVSController` needs the patched `BleApi.cs` (uses `BLE.PacketWriter.Write(data, len, block)`, `BLE.ScanDevices(onFound, onFinished)`, `BLE.WaitForScanToFinish`, `BLE.ResetNativeState`, `BLE.DrainNotifications`, `BLE.Impl.SubscribeCharacteristic`, `BLE.Impl.Quit`).
- Only **one** script may use the DLL per scene (shared native state): one `GVSController`.
- The joystick demo and scene builder are demo-only; don't move them unless wanted.

**Nothing has been compiled by Claude** (no Unity/C# compiler available). Logic was checked by hand and against a disassembly of the DLL; the user has run the demo and reports it "working very well" (commit `5624890`).

## 4. How GVSController works now

### 4a. Motion → target (main thread) — unchanged from the original design
1. Velocity of `motionSource` (**vehicle / rig root, never the HMD camera**), sampled per `SamplingMode`: `RigidbodyVelocity` (`GetPointVelocity(head)` in FixedUpdate), `FixedUpdatePosition`, `LateUpdatePosition`, or `Auto`. Sample in the loop that moves the object, or velocity aliases.
2. World acceleration `a = (v − v_last)/dt` (full 3D). Exposed as `worldAccel`.
3. Spike/teleport rejection: |a| > `spikeRejectAccel` (50) or speed > `teleportSpeedThreshold` (50 m/s) → contributes 0 (`rejectedSpikes`). Call `ResetKinematicsState()` from teleport/respawn code.
4. Ear-to-ear part: `a_lat = Vector3.Dot(a, headTransform.right)`. Projecting *after* differentiating excludes the fake term from head rotation (d/dt(v·r̂) = a·r̂ + v·dr̂/dt).
5. EMA smoothing `α = 1 − e^(−smoothingSpeed·dt)` (50 → ~20 ms).
6. Mapping: below `accelDeadzone` (0.5) → 0; else `µA = cap × (|a| − 0.5)/(15 − 0.5)` (`maxExpectedAccel` 15). Sign → direction (+ = direction 1); **`invertDirection` flips it (motion mode and manual-acceleration mode only)**.

### 4b. Manual modes
- `manualMode` + `manualInputIsCurrent = false`: `manualInput × maxExpectedAccel` treated as `a_lat` (same smoothing/mapping). `manualRelativeToRig` multiplies by `dot(motionSource.right, head.right)`.
- `manualMode` + **`manualInputIsCurrent = true`** (new): `manualInput × maxAmplitudeMicroAmps` = exact signed µA. Skips deadzone, smoothing, mapping **and `invertDirection`**. Stale check, cap and ramps still apply. Used by the joystick demo.

### 4c. Threads (all background)
- **Session thread** (`BleSessionLoop`) — never gives up:
  `scan → discover services → discover characteristics → subscribe → START ×3 → stream → (drop) → full reset → 1 s pause → scan again`, forever.
  - **Connect by name** (`targetDeviceName`); `targetMacAddress` is an *optional extra filter* (empty by default); `deviceId` set = skip scanning (leave empty). Found ID is **not** written back to `deviceId`.
  - Scan timeout `scanTimeoutSeconds` (8 s) → reset and rescan. Any failed step → reset and retry.
  - Config errors (no name/MAC/ID, or `deviceId` not ending in the MAC) are the only reasons it stops for good.
- **Sender thread** (deadline-scheduled at `sendRateHz`, 100): zero target if stale (>`staleTimeoutMs` 100), paused, unfocused (`zeroOutputWhenUnfocused`), disabled, or link dropping; clamp to cap and 3000; ramp on the signed value by `slewRateMicroAmpsPerSec` (10000) **and** `maxStepPerPacketMicroAmps` (100 per packet), polarity changes pass through zero; build DATA; **non-blocking write**.
- **Receiver thread** (new): polls `BLE.DrainNotifications(64)` every 5 ms, independent of sending.
- **Main thread** `Update()`: `ProcessReceivedPackets()` parses 10-byte packets into `lastReceivedPacket` / static `LatestReceivedPacket`; non-10-byte packets counted in `badSizePackets` (+ one Console warning).

### 4d. Link-loss detection (writes now give no feedback)
- Data silence: once data has arrived, `notifyTimeoutSeconds` (2 s) with none → reconnect.
- No data at all within **5 s** of connecting → reconnect (subscription didn't take). `notifyTimeoutSeconds = 0` disables both (only for firmware that never notifies).
- ESP32 sends STOP (e-stop/sleep) → reconnect immediately.
- `RequestReconnect(reason)` sets `linkLost` (sender zeroes at once); session thread stops sender+receiver, then `ResetBleSession()`: cancel scan, **native `Quit()`** (closes device so Windows drops the link and the ESP32 can advertise again; clears DLL caches/subscription), clear rx queue.

### 4e. Shutdown (OnApplicationQuit / OnDestroy, worker thread bounded at 3 s)
Stop threads → STOP sent 2x (non-blocking) → 100 ms → **always** `Quit()` (also wakes anything waiting in the DLL so nothing is stuck in native code when the Editor reloads scripts after Play — a stuck native thread can freeze/crash the Editor). A `nativeLock` keeps shutdown's Quit from overlapping a reset's Quit.

### 4f. Telemetry (Inspector, read-only)
`rawLateralAccel`, `smoothedLateralAccel`, `worldAccel`, `targetAmplitudeSigned` (before ramp), `currentOutputAmplitude/Direction` (in packet), `isBleReady`, **`bleStatus`** (text stage: Scanning… (N devices seen) / Found / Discovering / Subscribing / Sending START / Streaming / Resetting / Not connected (reason). Retrying… / STOPPED: …), `connectedDeviceId`, `connectAttempts`, `sessionsStarted` (>1 = reconnected), `measuredSendRateHz`, `rejectedSpikes`, `notificationsReceived`, `badSizePackets`, `lastReceivedLength`, `lastReceivedPacket`, `hasReceivedPacket`.
Properties: `ActiveSamplingMode`, `SecondsSinceLastNotification` (−1 = none this session).
**Removed** (no longer exist): `blockingWrites`, `writeStallTimeoutMs`, `linkLossFailureThreshold`, `consecutiveWriteFailures`, abandoned-thread logic.

## 5. Facts about BleWinrtDll.dll (from Claude's disassembly of the `Packages/` build, 186,368 bytes)

Some of these **correct** the earlier handoff, which was based on a different build.
- **SendData(block=true)** waits on a condition variable with no predicate; the async side signals without taking the lock → a lost wake-up makes it **hang forever**. This was the "Sender thread stuck / abandoning it" error that crashed Unity.
- **SendData(block=false)** honours `block` in this build: copies the packet into the async operation, null-checks the result/signal pointers, returns at once (always `false`). **Cannot hang.** GVSController now uses only this.
- **SubscribeCharacteristic(block=true)** has the same lost-signal flaw; **block=false** is safe (null-checked). GVSController now subscribes non-blocking (CCCD value 1 = Notify) and confirms via data arriving.
- **PollData(block=false)** works; struct is 2050 bytes, matching the C# `BLEData`.
- **Quit flag:** only `Quit()` sets it, only `StartDeviceScan()` clears it. While set, the notification handler **silently drops every notification** and subscribe fails. (`BLE.ResetNativeState()` = start+stop scan, for the fixed-`deviceId` path.)
- Write errors are reported by `GetError()` as "Error writing value to characteristic …".
- Notifications queue inside the DLL until polled (unbounded if never polled).
- The DLL's device enumeration can report a device as "found" from Windows' cache even when it isn't advertising.

## 6. Firmware (as of this chat — not modified here)

Tasks on core 1 (BLE on core 0): `buttonTask` (prio 5, 2 ms), `writeHardwareTask` (4, ramps 25 µA per 2 ms pass, only task touching the DAC, advances only on successful I2C write), `UnityReadTask` (3, 1-slot queue, 200 ms watchdog), `PotTask` (2, 10 ms, floor 0.1), `StatusTask` (1, 12 ms, reads INA219, notifies while connected, prints one Serial line per tick).
`onConnect` requests conn params (6–12 × 1.25 ms); `onDisconnect` disarms, queues STOP, restarts advertising (unless shutting down).
Boot: DAC zeroed first (I2C bus recovery, retries); e-stop latch in `RTC_NOINIT` (cleared only by power-on reset); sleep wakes on GPIO 32 (ext0).
Note: the "FATAL: DAC not responding" loop in `setup()` is currently **commented out** in the user's firmware.

## 7. Debug overlay (`GVSDebugOverlay.cs`)

Add to the same GameObject as `GVSController` (or it finds one). Drawn with IMGUI → **PC monitor / Game view only, not in the headset**. Read-only.
- **F1** or **`** or **left thumbstick click** cycles: one-line tag → expanded → hidden. Tag: LINK status (green/amber/red), packets/s, sent µA, FPS.
- Expanded: CONNECTION (status, sessions/reconnects, attempts, last data age, notifications, red line if wrong-size packets); RECEIVED (direction, measured µA, intensity dial %, expected µA, red if STOP received); SENT (target before ramp → packet, limits); MOTION MATH (sampling mode, `a_world`, head right, `a_lat = a_world · head right`, smoothed, deadzone/full scale, head yaw vs rig, "rig-sideways share felt" = rig right · head right). In direct-current manual mode the math section says it's bypassed.
- **F2** toggles the **graph** (`showGraph`, default off; records even while hidden): last `graphSeconds` (10 s), orange = sent, yellow = sent × dial (expected), blue = measured; grid every 1000 µA; gaps = no data. `invertMeasured` flips the blue trace if the sensor's sign is opposite.
- If the demo's stick is moved to the left hand, turn off `toggleWithLeftStickClick`.

## 8. Joystick demo (exhibition; demo project only)

`GVSJoystickRampDemo` on the same object as `GVSController`; sets `manualMode` + `manualInputIsCurrent`, and `logReceivedPackets = false`.
Rate control: right thumbstick tilt sets how fast current changes (deadzone 0.2, up to 500 µA/s), release holds, **A/X** = back to 0, **B/Y** = re-place panel. Keyboard: arrows, Space = 0, C = panel. Resets to 0 on BLE loss, focus loss, controller loss.
**`reverseDirection` = on in the scene** (electrodes swapped): stick right sends direction 0; panel stays in stick terms (labels "stick left/right", "[reversed]").
World-space panel ("GVS Panel"): BLE status, commanded slider (orange), measured slider (blue, in stick terms), info text. Scene camera is tracked automatically by XR — **do not add a Tracked Pose Driver with no bindings** (it disables auto-tracking).

## 9. Racing integration checklist (next step)

- Put `GVSController` (+ `GVSDebugOverlay`) on one object. Set **`motionSource` = car/rig root** (with Rigidbody → `Auto` picks `RigidbodyVelocity`), **`headTransform` = XR camera**. `manualMode` **off**.
- **Untick `logReceivedPackets`** (default is on; 83 packets/s of Console logging hurts frame rate — the demo turned it off automatically, the racing scene won't).
- **Polarity:** the demo's `reverseDirection` does not exist in motion mode. With the electrodes swapped, use **`invertDirection`** on `GVSController` and confirm by feel (it was never confirmed).
- Call `ResetKinematicsState()` on respawn / teleport / track reset.
- Tune `accelDeadzone` / `maxExpectedAccel` to the game's real lateral accelerations (watch MOTION MATH on the overlay).
- Make sure no other script in that game uses `BleWinrtDll` / a class named `BLE`.
- For games not written by us: move BLE + safety into a standalone "GVS bridge" app fed lateral acceleration over local UDP (sources: sim telemetry/SimHub, BepInEx/MelonLoader mods, OpenXR API layer, optical flow).

## 10. History of this conversation (what was done, in order)

1. **Joystick demo designed** (rate control: hold to ramp, release holds). Added `manualInputIsCurrent` and `bleStatus` to GVSController; created `GVSJoystickRampDemo`.
2. **Project cleanup:** found no XR plugin installed (user then installed OpenXR); deleted old `Demo.cs` (called removed `BLE.ReadBytes()`) and unused `GVSLink.cs`; moved the patched BLE wrapper out of `Library/PackageCache` (git-ignored, overwritable) into `Packages/adabru.ble_winrt_dll/` and removed the GitHub entry from `manifest.json`.
3. **Scene builder** (`GVS → Build Joystick Demo Scene`) created `GVSJoystickDemo.unity` with the world-space panel and sliders. Corrected earlier advice: no Tracked Pose Driver needed.
4. **Never-give-up reconnect loop** (scan → stream → full reset → rescan) replaced the single connect attempt.
5. **Connect by name** instead of MAC (MAC now optional filter; cleared in the scene).
6. **Debug overlay** (F1 tag/expanded) added; demo's own monitor readout removed.
7. A pulled commit (`0ea8ebe`) had re-added an old unpatched `BLE.cs` + different DLL into `Assets/Samples/...` → duplicate-class errors; deleted them.
8. **Measured value never updated / reconnect loop:** notifications were drained only every 10th send on the sender thread, starved by blocking writes; the 2 s silence check then reset sessions repeatedly; a "stuck" write made the reset skip `Quit()` so Windows kept the link and the ESP32 never advertised. Fixed with a separate receiver thread, silence check armed only after first data, `Quit()` on every reset, wrong-size packet reporting.
9. "Unity value wrong" on the firmware turned out fine (firmware prints value × dial).
10. **Write hang:** confirmed the lost-signal flaw in blocking `SendData`; switched to non-blocking writes (`BleApi.cs` gained `Write(data, len, block)`; header notes corrected), START sent 3x, STOP 2x.
11. Discussed lost START/STOP: both fail safe (no START → firmware never arms → 0 µA; no STOP → 200 ms watchdog + disconnect handler zero it). A lost START is invisible to Unity (see to-dos).
12. A code editor/git action **reverted** `GVSController.cs` once; restored. Then the crash recurred on another PC because the fix was uncommitted.
13. **Final hardening:** removed every blocking write and blocking subscribe, always `Quit()` on shutdown; added the **F2 graph**; added **`reverseDirection`** to the demo (on in the scene). All committed in `5624890`.

## 11. Open to-dos

1. **Calibration:** measure µA per DAC count and the zero offset (`DAC_ZERO` 2047, untrimmed) on a **test resistor** (~1–2 kΩ, within the pump's compliance) using the INA219 and the F2 graph, before a person is connected. Measured reads ~0 with nothing connected (no current path) — expected.
2. **Polarity by feel** in the racing scene (`invertDirection`).
3. **Optional START confirmation:** firmware notifies `command = START` while not armed; Unity re-sends START (≤ every 0.5 s) and shows "ESP32 not armed". (~2 lines firmware, ~10 lines Unity.)
4. Confirm the one-time `PROGRAM_DAC_EEPROM_ZERO` step was run (DAC powers up at 0 µA).
5. **Hardware cutoff** for e-stop (relay/switch in the electrode path) — the current e-stop is firmware-only and depends on I2C.
6. Firmware small items: `constrain` before `map()`; `RAMP_VAL` comment says 2.5 ms; unused `Adafruit_INA219` object / constants; INA219 driver doesn't check `requestFrom` returned 2 bytes; consider an INA219-based overcurrent cutoff; StatusTask's Serial line every 12 ms is heavy (one ~90-char line ≈ 8 ms at 115200 baud).
7. Hardware: INA219 common-mode range 0–26 V (shunt must not swing below ground); run on battery, not mains-powered USB, while electrodes are on a person.
8. Old `Demo.unity` in `Assets/Samples/...` has dead panels (missing script) — ignore or delete.

## 12. My preferences

- Lean changes; explain what's added; no unrequested features.
- Explain math and logic when asked (student project, teacher reviews).
- Firmware stays split into tabs (INA219 driver in its own `.ino`).
- Answer plainly what changed and what I need to do; list exact files to commit.
