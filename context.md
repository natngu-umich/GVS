# GVS Project – Context Handoff

Paste this at the start of a new chat, then attach the current versions of the files listed in section 3.

---

## 1. What the project is

I'm building a Unity VR system that counteracts VR cybersickness with **Galvanic Vestibular Stimulation (GVS)**. When the player's virtual vehicle or rig accelerates sideways, a small current is applied across the mastoids, behind the ears. That gives the inner ear a matching roll / sideways sensation. This is a school project, and my teacher reviews it.

- **PC side:** Unity on Windows. BLE goes through `BleWinrtDll.dll`, a WinRT BLE wrapper.
- **Device side:** an ESP32 named `ESP32-Brocoli`, MAC `20:50:0d:d9:81:92`. It has:
  - an MCP4725 12-bit DAC (address 0x60) on `Wire1` (SDA 18, SCL 19), driving a Howland current pump to the electrodes;
  - an INA219 current sensor on `Wire` (default pins), read with a small custom driver (no Adafruit calls);
  - an intensity potentiometer on GPIO 33 (ADC1);
  - an e-stop button on GPIO 23 and a sleep button on GPIO 32 (both active-HIGH, pull-downs).
- **Safety limit:** current must stay under 3.5 mA. The code hard-caps it at **3000 µA**, in Unity and in the firmware.

## 2. BLE protocol

| Item | UUID | Properties |
|---|---|---|
| Service | `19b10000-e8f2-537e-4f6c-d104768a1214` | |
| Notify ("sensor") characteristic, ESP32 → Unity | `19b10001-e8f2-537e-4f6c-d104768a1214` | READ, NOTIFY, INDICATE |
| Write ("DAC") characteristic, Unity → ESP32 | `19b10002-e8f2-537e-4f6c-d104768a1214` | WRITE, WRITE_NR |

**Packet:** 10 bytes, packed, little-endian, the same layout in both directions.

```
uint8_t command;    // 0 = STOP, 1 = START, 2 = DATA
uint8_t direction;  // 0 / 1 polarity
int32_t frequency;  // Unity -> ESP32: unused (0 = DC). ESP32 -> Unity: pot setting in % (10-100)
int32_t amplitude;  // Unity -> ESP32: commanded uA (>= 0). ESP32 -> Unity: measured uA (signed)
```

**Sequence:**
- Unity sends START, then a DATA packet every tick at 100 Hz. This is a heartbeat, sent whether or not the value changed. Unity sends STOP on shutdown.
- The firmware only applies DATA while armed (between START and STOP). It zeroes its output on STOP, on BLE disconnect (which also disarms) and after 200 ms with no packet (watchdog).
- The ESP32 notifies `{DATA, dir, pot %, measured uA}` every 12 ms. On e-stop or sleep it notifies `{STOP, 0, 0, 0}` once, then shuts BLE down.

## 3. Files (current state)

**Attach these to the new chat:**
1. **`GVSController.cs`** (~1060 lines). The main Unity script, standalone. It contains:
   - motion tracking and math;
   - the BLE connect sequence (scan by MAC or exact name, or use a fixed `deviceId`; discover the service and characteristics; subscribe to notify; START handshake);
   - a dedicated 100 Hz sender thread;
   - receiving packets from the notify characteristic;
   - a manual test mode;
   - shutdown.
   I added one setting myself: `maxStepPerPacketMicroAmps` (default 100), a cap on how much the current can change per packet, on top of the per-second ramp.
   This is the **original** controller (single connect attempt). See section 8 for the reconnecting version.
2. **`BLE.cs`**. The managed wrapper around the DLL, patched by Claude. `GVSController` **needs this patched version**: it uses `BLE.PacketWriter`, `BLE.ScanDevices(onFound, onFinished)`, `BLE.WaitForScanToFinish`, `BLE.ResetNativeState` and `BLE.DrainNotifications(max, callback)`. Its bool returns are marshalled as `I1`.
3. **Firmware main sketch** (`.ino`). Described in section 6.
4. **`ina219.ino`**. The INA219 driver, in its own Arduino tab in the same sketch folder (no `#include` needed). It defines `ina219Init()` and `readCurrent_uA()`.
   - Config `0x19F5`: ±320 mV range, 64-sample shunt-only averaging, a new reading about every 34 ms.
   - Shunt 32.2 Ω, so 10 µV/LSB ÷ 32.2 Ω ≈ 0.31 µA per LSB, with a ±9.9 mA range.
5. **`GVSJoystickTest.cs`**, if still used. It goes on the same GameObject as `GVSController`.
   - It sets `manualMode = true` and drives `manualInput` (−1..+1) from the VR thumbstick's X axis.
   - It uses `UnityEngine.XR` `InputDevices` (`primary2DAxis`, `gripButton`).
   - The signal only flows while grip is held, unless `requireGrip` is false.
   - Not yet tested on the headset. If `controllerFound` stays false, the input method needs adapting to my XR setup.

**Parked (not part of this handoff, ignore unless I bring them up):**
- **`Demo.cs`:** the old uGUI BLE test bench. The latest version calls `BLE.ReadBytes()`, which isn't in the patched `BLE.cs`.
- **`GVSSliderDemo.cs`:** a slider demo that drives `GVSController` in manual mode. Its trick: set `maxAmplitudeMicroAmps` to the slider value and `manualInput` to ±1, which gives an exact µA.

**Nothing has been compiled by Claude.** Its environment had no C# compiler, Unity or ESP32 toolchain, so every change was checked by hand only. Test each change.

## 4. How GVSController works

**Motion → target, on the main thread**
1. **Velocity of `motionSource`**, which must be the vehicle or rig root, **not the HMD camera**, so real head motion doesn't drive stimulation. The `SamplingMode` setting picks how it's sampled:
   - `RigidbodyVelocity`: `rb.GetPointVelocity(headPosition)`, in FixedUpdate;
   - `FixedUpdatePosition`: position difference, in FixedUpdate;
   - `LateUpdatePosition`: position difference, in LateUpdate;
   - `Auto` picks one of these.
   Sampling must happen in the loop that moves the object, or velocity aliases between 0 and 2×.
2. **World-space acceleration:** `a = (v − v_last) / dt`, a full 3D `Vector3`.
3. **Spike / teleport rejection:** if |a| > `spikeRejectAccel` (50) or the speed exceeds `teleportSpeedThreshold` (50 m/s), the tick contributes 0. Call `ResetKinematicsState()` from teleport or respawn code.
4. **Ear-to-ear component:** `a_lat = Vector3.Dot(a, headTransform.right)`, in 3D.
   - Acceleration is computed first and only then projected onto the head's current right axis. By the product rule, d/dt(v·r̂) = a·r̂ + v·dr̂/dt; the second term is exactly the fake acceleration head turning would create, and this order excludes it.
   - Head yaw and roll change which part is felt. Roll lets vertical acceleration count partially. Pitch doesn't move the ear axis.
   - Forward and up components relative to the head are discarded, since there is a single L/R channel.
   - Optional: `yawRateGain` adds yaw rate to the signal (off by default).
5. **Smoothing:** an EMA with `α = 1 − e^(−smoothingSpeed·dt)` (smoothingSpeed 50, a ~20 ms time constant, frame-rate independent).
6. **Mapping to current:** below `accelDeadzone` (0.5 m/s²) the target is 0. Above it, `amp = cap × (|a| − 0.5)/(15 − 0.5)`, with `maxExpectedAccel` = 15. The sign sets the direction, and `invertDirection` flips it. The result is a signed target in µA, handed to the sender with a timestamp.

**Manual mode:** if `manualMode` is on, the tracking is skipped and `manualInput × maxExpectedAccel` is used as `a_lat`, through the same smoothing, mapping, ramp and cap. With `manualRelativeToRig`, it's multiplied by `dot(motionSource.right, head.right)`, which demonstrates the head-turn compensation. `manualInput = ±1` always maps to exactly `maxAmplitudeMicroAmps`.

**Sender thread** (deadline-scheduled at `sendRateHz`, 100):
- **Zeroing:** the target becomes 0 if it is stale (> `staleTimeoutMs`, 100 ms, since it was last updated), if the app is paused, unfocused (`zeroOutputWhenUnfocused`) or disabled, or if the link is lost.
- **Hard cap:** clamped to `maxAmplitudeMicroAmps` and the hard limit of 3000.
- **Ramp limit:** the signed value moves at most `slewRateMicroAmpsPerSec` (10000; 0 → 3 mA takes 300 ms) and at most `maxStepPerPacketMicroAmps` per packet. Polarity changes pass through zero.
- **Every tick:** it sends DATA, and START first if it needs re-arming.
- **Link loss:** after 10 consecutive failures the link is marked lost, retried at 2 Hz on the same device handle, and START is re-sent on recovery.
- **Hung writes:** a write blocked for more than 10 s is treated as the DLL hang. That thread is abandoned and replaced, at most 3 times.
- **Notifications:** about 10 times a second it drains up to 16 notifications into a queue (at most ~160/s).
- **Connect:** a single attempt. If the ESP32 isn't found within `scanTimeoutSeconds` (8 s), it logs an error and stops; restart Play. A found ID is written back into the `deviceId` field.

**Receiving:** `Update()` parses each 10-byte notification into `lastReceivedPacket` (Inspector) and `GVSController.LatestReceivedPacket` (static), and logs it if `logReceivedPackets` is on. At the firmware's 83 packets/s, turn that off. A STOP notify from the ESP32 is only logged; Unity doesn't act on it. Payloads that aren't 10 bytes log a warning and are ignored.

**Shutdown** (OnApplicationQuit / OnDestroy), on a worker thread bounded at 3 s: stop the sender, send STOP (with one retry), wait 100 ms, then call native `Quit()` only if no write is still in flight.

**Telemetry fields:** `rawLateralAccel`, `smoothedLateralAccel`, `targetAmplitudeSigned`, `currentOutputAmplitude/Direction`, `measuredSendRateHz`, `consecutiveWriteFailures`, `rejectedSpikes`, `notificationsReceived`, `isBleReady`.

## 5. Facts about BleWinrtDll.dll (from Claude's disassembly)

- **Write type:** `SendData` uses WriteWithoutResponse. A "successful" write means Windows queued it, not that the ESP32 received it.
- **Always blocks:** `SendData` ignores its `block` argument and always waits for the write to finish.
- **Rare permanent hang:** a missed-signal race in the DLL can make `SendData` occasionally never return. That is the reason for the hung-write recovery.
- **Misleading error text:** a failed write reports "Error subscribing to characteristic …". It's really a write error.
- **Editor second-Play bug:** `Quit()` sets an internal flag that only `StartDeviceScan()` clears. That broke a second Play in the editor when using a fixed `deviceId`; `BLE.ResetNativeState()` works around it.
- **Notification queue:** notifications queue inside the DLL until `PollData` reads them. Undrained, the queue grows forever.
- **Shared state:** the DLL is shared, so only one script may use it per scene.

## 6. Current firmware

**Tasks:** all on core 1; BLE runs on core 0. The FreeRTOS tick is 1 ms.

| Task | Priority | Period | Job |
|---|---|---|---|
| `buttonTask` | 5 | 2 ms | Polls e-stop and sleep buttons (debounced: 10 ms pressed). Calls `shutdownAndSleep()`. |
| `writeHardwareTask` | 4 | `vTaskDelay(2)` | The only task that touches the DAC. Ramps and writes it. |
| `UnityReadTask` | 3 | queue wait (200 ms timeout) + 5 ms | Turns packets into a target. Watchdog. |
| `PotTask` | 2 | 10 ms | Reads the pot. |
| `StatusTask` | 1 | 12 ms (`vTaskDelayUntil`) | Reads the INA219, notifies Unity, prints one Serial line. |

**Command path:**
1. **`onWrite`** (BLE callback):
   - Ignores everything while `shuttingDown`.
   - Validates the packet: 10 bytes, command ≤ 2, direction ≤ 1, amplitude ≥ 0.
   - Sets or clears `armed` on START/STOP right here, because the 1-slot queue could overwrite a START with the following DATA.
   - Puts the packet in the 1-slot queue with `xQueueOverwrite`.
2. **`UnityReadTask`:**
   - DATA becomes `target = armed ? min(amp, 3000) : 0`. STOP and START set it to 0.
   - **Watchdog:** with no packet for 200 ms, the target goes to 0. The device stays armed, so output resumes, ramped, when packets return.
   - Then `unity_amp = target × last_pot` and `unity_dir = direction`.
3. **Pot:** `last_pot` is a fraction, floored at 0.1 (`POT_MIN`), so the real current = Unity's µA × pot.
4. **`writeHardwareTask`:**
   - **Ramp:** 25 µA per pass, about 12.5 mA/s. That's deliberately a bit faster than Unity's 10 mA/s, so Unity's ramp dominates and this one is a backstop.
   - **Mapping:** `map(−3000..3000 → 0..4095)`; 0 µA is code 2047, which equals `DAC_ZERO`.
   - **Write check:** the ramp only advances when the I2C write succeeds; failures increment `dacWriteFails`.

**Boot (`setup()`):**
1. **DAC zero first:** before anything else, including Serial, `dacZeroAtBoot()` frees a stuck I2C bus (up to 9 SCL clocks plus a STOP), starts the DAC and writes `DAC_ZERO`, retrying. The MCP4725 doesn't reset with the ESP32. If the DAC never answers, setup loops printing FATAL, and BLE never starts.
2. **Diagnostics:** prints the reset reason and the wake reason.
3. **One-time EEPROM option:** `PROGRAM_DAC_EEPROM_ZERO` writes `DAC_ZERO` to the MCP4725's EEPROM so it powers up at 0 µA.
4. **Buttons:** pin setup, then the e-stop latch check (below).
5. **The rest:** INA219, pot, queue, BLE and tasks. `loop()` deletes itself.

**E-stop and sleep (`shutdownAndSleep`, never returns):**
1. **Zero the output.** It sets `outputInhibit`, and `writeHardwareTask` jumps straight to `DAC_ZERO` (no ramp). It waits until that write is confirmed (`dacAtZero`), warning every 500 ms if it isn't.
2. **Park `StatusTask`.**
3. **Shut BLE down.** It notifies Unity `{STOP,0,0,0}`, stops advertising, disconnects and calls `BLEDevice::deinit`.
4. **Deep sleep.** The MCP4725 keeps holding zero.
   - **E-stop:** sets `estopLatch` (`RTC_NOINIT`) and has no wake source. Only a power-on reset (power cycle or EN) clears it. A crash or software reset stays stopped, and holding the e-stop during boot also latches.
   - **Sleep:** waits for the button to be released for 50 ms, then wakes on the sleep button (ext0, GPIO 32). Waking reboots through `setup()`, and Unity must reconnect.
   - The sleep button must be seen released for 50 ms before it can trigger (it's still held right after a wake).

**Fixed since the previous handoff:**
- Start-up at mid-scale, plus I2C recovery and confirmed-write checks.
- Pot is a 0.1–1.0 fraction (it was 0–100 %, up to 100× overdrive).
- `armed` is enforced and set in `onWrite`.
- The watchdog always zeroes a non-zero target.
- `StatusTask` is paced at 12 ms and only notifies while connected.
- The notify direction byte is 0/1.
- Serial prints were removed from `writeHardwareTask`.
- `map()` uses 4095.
- Shared variables are `volatile`.
- E-stop and sleep were added.

**Still open (most important first):**
1. **Calibration not done.**
   - The real scaling is `map()`'s assumption that full DAC scale equals exactly ±3000 µA (about 1.465 µA/count).
   - `UA_PER_DAC_COUNT` (0.000805 = 3.3/4096 V/count) is unused, and the `CALIBRATED` flag is set to 1 only to bypass the `#error`.
   - `DAC_ZERO` is untrimmed.
   - To do: measure µA per count and the zero offset on a **test resistor** with the INA219 before a person is connected.
2. **EEPROM power-up zero:** confirm whether the one-time `PROGRAM_DAC_EEPROM_ZERO` step has been run.
3. **E-stop is firmware-only.** It depends on I2C working. A hardware cutoff (a relay or switch in the electrode path) is recommended; ask whether one exists.
4. **Unity doesn't react to e-stop or sleep.**
   - The original controller sees write failures, marks the link lost and probes at 2 Hz.
   - After the ESP32 wakes, writes may recover and START is re-sent, but the notify subscription is probably lost, so no more received packets.
5. **No `constrain` before `map()`.** Values stay within ±3000 by construction today; adding it would be insurance against future edits.
6. **Small items:**
   - `writeHardwareTask` uses `vTaskDelay(2)` (fine now; `vTaskDelayUntil` would be exact).
   - The `RAMP_VAL` comment still says 2.5 ms.
   - `last_pot` defaults to 1, which is harmless because nothing outputs until armed.
   - `unity_amp` and `unity_dir` are written separately: a one-pass mismatch is possible, limited to 25 µA.
   - Unused: the `Adafruit_INA219` object, `UA_PER_DAC_COUNT`, `prev_unity_amp`, `DAC_VREF`, `ADC_REF_VOLT`.
7. **INA219 driver** doesn't check that `requestFrom` returned 2 bytes. A missing sensor reads about −0.3 µA silently.
8. **Hardware questions:**
   - The INA219's input common-mode range is 0–26 V; check that the shunt isn't on a node that swings below ground.
   - Run on battery, not mains-powered USB, while electrodes are on a person.

## 7. My preferences and history

- **Code size:** I prefer lean changes. An earlier rewrite nearly doubled the controller, and I asked why. Explain what you add and don't add unrequested features.
- **Explanations:** explain the math and logic when asked. I'm a student, and my teacher reviews this.
- **Files:** I want the firmware split into tabs the way I have it (the INA219 driver in its own `.ino`), not merged.
- **Things already answered:**
  - **Rates:** Unity sends at 100 Hz. The perceived lag came mostly from the ramp limits, and from Serial printing on the ESP32 (one ~70-character line ≈ 6 ms at 115200 baud).
  - **Watchdog:** it only fires after 200 ms of total silence (20 missed heartbeats), not whenever the queue is empty. It zeroes the target and ramps down; it doesn't disconnect. The BLE supervision timeout (4 s) handles real disconnects.
  - **Timing:** `pdMS_TO_TICKS(2.5)` truncates to 2. `vTaskDelayUntil` gives a drift-free period; `vTaskDelay` adds the loop time on top.
  - **Serial Monitor:** timestamps arrive in bunches because the USB-serial chip batches bytes. The ESP32's timing is still even.
  - **`StatusTask`'s delay isn't safety-relevant:** nothing in the output path depends on it. That would change if an INA219-based overcurrent cutoff were added, which is a good idea.
  - **Head-relative math:** see section 4. It is fully 3D.
  - **Using GVS with games I didn't write:** move BLE and the safety limits into a standalone "GVS bridge" app that takes lateral acceleration over local UDP. Possible sources, easiest first:
    - game telemetry (racing/flight sims, or tools like SimHub / FlyPT Mover / SimTools);
    - mods (BepInEx / MelonLoader for Unity games; single-player only);
    - an OpenXR API layer reading locomotion input;
    - optical flow from the rendered frames (research-level).
- **Manual testing:** my teacher wanted a manual way to induce acceleration. Claude suggested the joystick → direct acceleration mapping (`GVSJoystickTest`) instead of a constantly accelerating "ghost" object, which would run away and trip the teleport filter. Other ideas offered: preset waveforms (step, ramp, sine), or a visible cart on a rail with capped speed.

## 8. Open to-dos

- **Calibration:** calibrate µA per DAC count and the zero offset (section 6, item 1), then trust the 3000 µA limit.
- **Testing:** test `GVSController` + `GVSJoystickTest` in Unity with the headset.
- **Polarity:** confirm the sign by feel (`invertDirection`).
- **Reconnecting controller (optional):** Claude wrote a reconnecting version of `GVSController` that isn't adopted yet. It would fix the e-stop/sleep recovery gap, and I can attach it if needed. It has:
  - a connect thread that loops forever (scan → connect → stream → full reset with native `Quit()` → rescan);
  - drop detection by write failures, by notification silence (`notifyTimeoutSeconds`, 2 s) or by a hung write;
  - a `bleStatus` field;
  - no write-back of the found ID into `deviceId`.
- **Unity reaction to e-stop (optional):** have Unity show it when the ESP32 notifies STOP.
- **Demo:** revisit the slider demo / `Demo.cs` later.