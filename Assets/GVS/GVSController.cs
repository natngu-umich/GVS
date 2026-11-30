using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Threading;
using UnityEngine;
using UnityEngine.Serialization;
using Debug = UnityEngine.Debug;

/// <summary>
/// Streams roll-axis GVS commands to the ESP32 stimulator over BLE.
///
/// Safety model (defence in depth; the firmware and analog stage must have their own limits too):
///   * Hard amplitude ceiling in code (HardMaxAmplitudeMicroAmps), clamped again right before sending.
///   * Commanded current is slew-limited, and polarity changes always ramp through zero.
///   * Teleports, snap turns and other kinematic spikes are rejected instead of becoming current.
///   * The sender transmits every tick (heartbeat), so a firmware watchdog can detect silence.
///   * If the motion target goes stale (pause, disabled object, hitch, lost focus) the sender
///     ramps the output to zero on its own.
///   * Lost links are detected; output restarts from zero and START is re-sent on recovery.
///   * On shutdown a STOP is sent; the firmware must ALSO zero outputs on BLE disconnect.
/// </summary>
public class GVSController : MonoBehaviour
{
    // Absolute ceiling on commanded current, in microamps. Deliberately not an Inspector field:
    // raising it should be a conscious code change (TLDR safety threshold is < 3.5 mA).
    public const int HardMaxAmplitudeMicroAmps = 3000;

    // Auto: non-kinematic Rigidbody -> RigidbodyVelocity, kinematic Rigidbody -> FixedUpdatePosition,
    //       no Rigidbody -> LateUpdatePosition.
    public enum SamplingMode
    {
        Auto,
        RigidbodyVelocity,
        FixedUpdatePosition,
        LateUpdatePosition
    }

    [Header("Tracking References")]
    [Tooltip("Vehicle / rig root whose VIRTUAL motion the player sees. Must NOT be the HMD camera: real head motion is already felt by the inner ear and must not drive stimulation.")]
    public Transform motionSource;
    [Tooltip("Used only for orientation (which way is 'right' for the player's head) and as the point where Rigidbody velocity is evaluated.")]
    public Transform headTransform;
    [Tooltip("How motion is sampled. Sample in the same loop that moves the object, or velocity aliases between 0 and 2x and acceleration becomes noise.")]
    public SamplingMode samplingMode = SamplingMode.Auto;

    [Header("BLE Configuration")]
    [Tooltip("Main way to find the ESP32: exact advertised name (case-insensitive). The first connectable device with this name is used.")]
    public string targetDeviceName = "ESP32-Brocoli";
    [Tooltip("Optional WinRT device ID. If set, scanning is skipped (it must still end with Target Mac Address if that is set).")]
    public string deviceId; // e.g. "BluetoothLE#BluetoothLE0c:dd:24:f8:a7:40-20:50:0d:d9:81:92"
    public string serviceUuid = "19b10000-e8f2-537e-4f6c-d104768a1214";
    public string notifyCharacteristicUuid = "19b10001-e8f2-537e-4f6c-d104768a1214";
    public string characteristicUuid = "19b10002-e8f2-537e-4f6c-d104768a1214";
    [Tooltip("Optional extra filter. Empty = connect by name only. If set, the device must ALSO have this MAC (use it if two boards share a name).")]
    public string targetMacAddress = "";
    [Tooltip("If the ESP32 isn't found within this time, BLE is fully reset and the scan starts again (forever).")]
    [Range(2f, 30f)] public float scanTimeoutSeconds = 8f;
    [Tooltip("The ESP32 notifies every 12 ms while connected. Once data has arrived, this long without any = connection lost: reset and reconnect. 0 = off.")]
    [Range(0f, 10f)] public float notifyTimeoutSeconds = 2f;

    [Header("Streaming")]
    [Tooltip("Packets per second. Every tick is sent (heartbeat), so the ESP32 watchdog can tell silence from 'no change'. Check Measured Send Rate Hz for what the link really achieves.")]
    [Range(20f, 100f)] public float sendRateHz = 100f;
    [Tooltip("If the motion target has not been refreshed for this long (pause, disabled object, main-thread hitch), the output ramps to zero.")]
    [Range(30, 500)] public int staleTimeoutMs = 100;
    [Tooltip("Consecutive failed writes before the link is declared lost (then BLE is reset and reconnects).")]
    [Range(1, 100)] public int linkLossFailureThreshold = 10;
    [Tooltip("A single native write blocked longer than this is treated as hung (known DLL issue): that thread is abandoned and BLE reconnects.")]
    [Range(2000, 30000)] public int writeStallTimeoutMs = 10000;
    [Tooltip("Ramp output to zero while the application does not have focus (e.g. headset dashboard open).")]
    public bool zeroOutputWhenUnfocused = true;

    [Header("GVS Motion Mapping (Roll Axis)")]
    public float accelDeadzone = 0.5f;
    public float maxExpectedAccel = 15.0f;
    [Tooltip("World accelerations above this (m/s^2) are treated as teleport / respawn / snap-turn artifacts and ignored.")]
    public float spikeRejectAccel = 50f;
    [Tooltip("Frame-to-frame speeds above this (m/s) are treated as teleports in the position-sampling modes.")]
    public float teleportSpeedThreshold = 50f;
    public bool useSmoothing = true;
    [Range(5f, 100f)] public float smoothingSpeed = 50f;
    [Tooltip("Optional. Adds (yaw rate in rad/s x gain) to the lateral signal so turning on the spot also produces GVS. 0 = off (linear acceleration only).")]
    public float yawRateGain = 0f;
    [Tooltip("Yaw rates above this (deg/s) are treated as snap turns and ignored.")]
    public float maxYawRateDegPerSec = 360f;
    public bool invertDirection = false;

    [Header("Hardware Limits")]
    [Range(0, HardMaxAmplitudeMicroAmps)] public int maxAmplitudeMicroAmps = 3000;
    [Tooltip("Maximum rate of change of the commanded current (uA per second). Polarity reversals ramp through zero.")]
    public float slewRateMicroAmpsPerSec = 10000f;
    [Tooltip("Largest change allowed between two consecutive packets (uA), whatever the send rate. 0 = no per-packet limit (only the per-second ramp applies).")]
    public float maxStepPerPacketMicroAmps = 100f;
    [FormerlySerializedAs("defaultFrequencyMHz")]
    [Tooltip("Written verbatim to the packet's frequency field. The unit is whatever the ESP32 firmware defines (0 = DC).")]
    public int stimulationFrequency = 0;

    [Header("Manual Test Input")]
    [Tooltip("Ignore object motion and drive the signal from Manual Input instead (joystick script or this slider).")]
    public bool manualMode = false;
    [Tooltip("-1 = full left, +1 = full right. Multiplied by Max Expected Accel, then sent through the same deadzone, smoothing, ramp limit and cap as real motion.")]
    [Range(-1f, 1f)] public float manualInput = 0f;
    [Tooltip("Off: the input is the ear-to-ear acceleration directly. On: the input is a sideways acceleration of the rig, so turning the head changes the signal.")]
    public bool manualRelativeToRig = false;
    [Tooltip("Manual mode only. On: Manual Input is the current itself (Manual Input x Max Amplitude = signed uA, + = direction 1). Skips the deadzone, smoothing, acceleration mapping and Invert Direction; the stale check, cap and ramp still apply.")]
    public bool manualInputIsCurrent = false;

    [Header("Debug Telemetry (Read-Only)")]
    public float rawLateralAccel;
    public float smoothedLateralAccel;
    [Tooltip("Signed target before slew limiting (+ = direction 1).")]
    public int targetAmplitudeSigned;
    [Tooltip("Amplitude actually in the last packet sent.")]
    public int currentOutputAmplitude;
    public byte currentOutputDirection;
    public bool isBleReady = false;
    [Tooltip("Human-readable connection stage (for demo displays).")]
    public string bleStatus = "Idle";
    [Tooltip("Device ID of the current connection (found by scan or taken from Device Id).")]
    public string connectedDeviceId = "";
    public int connectAttempts;
    [Tooltip("Successful connections this run. Above 1 means it has reconnected.")]
    public int sessionsStarted;
    public float measuredSendRateHz;
    public int consecutiveWriteFailures;
    public int rejectedSpikes;
    public int notificationsReceived;
    [Tooltip("Notifications that were not 10 bytes (ignored). Non-zero usually means the firmware struct is not packed.")]
    public int badSizePackets;
    public int lastReceivedLength;
    [Tooltip("Last world-space acceleration of Motion Source (m/s^2), before projecting onto the head's right axis.")]
    public Vector3 worldAccel;

    /// <summary>The sampling mode actually in use (Auto resolved).</summary>
    public SamplingMode ActiveSamplingMode { get { return activeMode; } }

    /// <summary>Seconds since the last notification from the ESP32; -1 if none yet.</summary>
    public float SecondsSinceLastNotification
    {
        get
        {
            long t = Interlocked.Read(ref lastNotifyTicks);
            return (t == 0 || !gotNotification) ? -1f : (float)((Stopwatch.GetTimestamp() - t) / (double)Stopwatch.Frequency);
        }
    }

    [Header("Received From ESP32 (Read-Only)")]
    [Tooltip("Latest GVS packet the ESP32 sent on the notify characteristic.")]
    public GVSPacket lastReceivedPacket;
    public bool hasReceivedPacket = false;
    [Tooltip("Print every received packet to the Console.")]
    public bool logReceivedPackets = true;

    /// <summary>Same packet, readable from any script as GVSController.LatestReceivedPacket.</summary>
    public static GVSPacket LatestReceivedPacket { get; private set; }
    public static bool HasReceivedPacket { get; private set; }

    public const byte CMD_STOP = 0;
    public const byte CMD_START = 1;
    public const byte CMD_DATA = 2;

    [Serializable]
    public struct GVSPacket
    {
        public const int Size = 10;

        public byte command;
        public byte direction;
        public int frequency;
        public int amplitude;

        public bool SameAs(GVSPacket o)
        {
            return command == o.command && direction == o.direction &&
                   frequency == o.frequency && amplitude == o.amplitude;
        }

        // Little-endian, matches a #pragma pack(1) struct on the ESP32 (also little-endian).
        public void WriteToBuffer(byte[] buf)
        {
            buf[0] = command;
            buf[1] = direction;
            buf[2] = (byte)(frequency & 0xFF);
            buf[3] = (byte)((frequency >> 8) & 0xFF);
            buf[4] = (byte)((frequency >> 16) & 0xFF);
            buf[5] = (byte)((frequency >> 24) & 0xFF);
            buf[6] = (byte)(amplitude & 0xFF);
            buf[7] = (byte)((amplitude >> 8) & 0xFF);
            buf[8] = (byte)((amplitude >> 16) & 0xFF);
            buf[9] = (byte)((amplitude >> 24) & 0xFF);
        }

        // Reverse of WriteToBuffer: reads the first 10 bytes of buf.
        public static GVSPacket FromBuffer(byte[] buf)
        {
            return new GVSPacket
            {
                command = buf[0],
                direction = buf[1],
                frequency = buf[2] | (buf[3] << 8) | (buf[4] << 16) | (buf[5] << 24),
                amplitude = buf[6] | (buf[7] << 8) | (buf[8] << 16) | (buf[9] << 24)
            };
        }

        public override string ToString()
        {
            return "cmd=" + command + " dir=" + direction + " freq=" + frequency + " amp=" + amplitude + " uA";
        }
    }

    // ---------------- BLE / threading state ----------------
    private BLE ble;
    private BLE.BLEScan activeScan;
    private Thread bleConnectThread;
    private Thread bleSenderThread;
    private Thread bleReceiverThread;
    private readonly ManualResetEventSlim shutdownEvent = new ManualResetEventSlim(false);

    // Resolved connection info. Written by the connect thread before the sender starts.
    private volatile string connDeviceId;
    private volatile string connServiceUuid;
    private volatile string connCharUuid;

    private volatile bool isConnectedAndReady = false;
    private volatile bool isRunning = false;
    private volatile bool linkLost = false;
    private volatile bool outputEnabled = true;
    private volatile bool appPaused = false;
    private volatile bool appUnfocused = false;
    private int shutdownStarted = 0;
    private int senderGeneration = 0;
    private long writeInFlightSince = 0;   // Stopwatch ticks; 0 = no write in progress
    private const int MaxAbandonedSenders = 3;
    private readonly List<Thread> abandonedThreads = new List<Thread>(); // senders stuck in a native write
    private readonly object nativeLock = new object(); // reset's Quit() vs shutdown's STOP + Quit()
    private string dropReason;                 // set once per session by RequestReconnect
    private string lastFailure = "";
    private long lastNotifyTicks;              // Stopwatch ticks of the last notification
    private volatile bool notifySubscribed;
    private volatile bool gotNotification;     // at least one notification arrived this session
    private bool warnedBadSize;

    // Target handed from the main thread (producer) to the sender (consumer).
    private readonly object targetLock = new object();
    private int sharedTargetSignedUa = 0;
    private long sharedTargetTimestamp = 0; // Stopwatch ticks; 0 = never published

    // Notifications go from the sender thread to Update() through this queue.
    private readonly object rxLock = new object();
    private readonly Queue<byte[]> rxQueue = new Queue<byte[]>();
    private Action<byte[], int> rxCallback;

    // ---------------- Kinematics state (main thread only) ----------------
    private Rigidbody motionRb;
    private SamplingMode activeMode;
    private Vector3 lastMotionPosition;
    private Quaternion lastMotionRotation = Quaternion.identity;
    private Vector3 lastMotionVelocity;
    private bool hasLastPosition;
    private bool hasLastVelocity;
    private bool hasLastRotation;
    private bool wasManual;

    // =====================================================================
    // Unity lifecycle
    // =====================================================================

    void OnValidate()
    {
        maxAmplitudeMicroAmps = Mathf.Clamp(maxAmplitudeMicroAmps, 0, HardMaxAmplitudeMicroAmps);
        accelDeadzone = Mathf.Max(0f, accelDeadzone);
        maxExpectedAccel = Mathf.Max(accelDeadzone + 0.01f, maxExpectedAccel);
        spikeRejectAccel = Mathf.Max(maxExpectedAccel * 1.5f, spikeRejectAccel);
        teleportSpeedThreshold = Mathf.Max(1f, teleportSpeedThreshold);
        maxYawRateDegPerSec = Mathf.Max(1f, maxYawRateDegPerSec);
        slewRateMicroAmpsPerSec = Mathf.Clamp(slewRateMicroAmpsPerSec, 500f, 100000f);
        maxStepPerPacketMicroAmps = Mathf.Clamp(maxStepPerPacketMicroAmps, 0f, HardMaxAmplitudeMicroAmps);
    }

    void Start()
    {
        OnValidate(); // also enforce limits on values set from code / old scenes
        hasReceivedPacket = false;
        HasReceivedPacket = false;

        if (motionSource == null) motionSource = this.transform;
        if (headTransform == null)
            headTransform = (Camera.main != null) ? Camera.main.transform : motionSource;

        motionRb = motionSource.GetComponentInParent<Rigidbody>();
        activeMode = ResolveSamplingMode(true);
        WarnAboutSetup();

        ResetKinematicsState();

        if (!string.IsNullOrEmpty(deviceId) || !string.IsNullOrEmpty(targetDeviceName) || !string.IsNullOrEmpty(targetMacAddress))
        {
            InitComm();
        }
    }

    void OnEnable()
    {
        outputEnabled = true;
        // Re-warm so the time spent disabled does not show up as a velocity/acceleration jump.
        hasLastPosition = hasLastVelocity = hasLastRotation = false;
    }

    void OnDisable()
    {
        // FixedUpdate/LateUpdate stop running while disabled; tell the sender to ramp to zero now
        // rather than waiting for the target to go stale.
        outputEnabled = false;
    }

    void OnApplicationPause(bool paused) { appPaused = paused; }
    void OnApplicationFocus(bool hasFocus) { appUnfocused = !hasFocus; }

    void Update()
    {
        isBleReady = isConnectedAndReady && !linkLost;
        ProcessReceivedPackets();

        if (manualMode) StepManual();
        else if (wasManual) { wasManual = false; ResetKinematicsState(); }
    }

    // Manual test input: skips the motion tracking, keeps everything after it.
    private void StepManual()
    {
        float dt = Time.deltaTime;
        if (dt <= 1e-6f) return; // paused: the sender ramps to zero when the target goes stale
        wasManual = true;

        if (manualInputIsCurrent)
        {
            int cap = Mathf.Clamp(maxAmplitudeMicroAmps, 0, HardMaxAmplitudeMicroAmps);
            int signedUa = Mathf.RoundToInt(Mathf.Clamp(manualInput, -1f, 1f) * cap);
            rawLateralAccel = smoothedLateralAccel = 0f;
            targetAmplitudeSigned = signedUa;
            lock (targetLock)
            {
                sharedTargetSignedUa = signedUa;
                sharedTargetTimestamp = Stopwatch.GetTimestamp();
            }
            return;
        }

        float accel = Mathf.Clamp(manualInput, -1f, 1f) * maxExpectedAccel;
        if (manualRelativeToRig && motionSource != null && headTransform != null)
            accel *= Vector3.Dot(motionSource.right, headTransform.right);

        rawLateralAccel = accel;
        UpdateOutput(accel, dt);
    }

    void FixedUpdate()
    {
        if (motionSource == null || manualMode) return;
        RefreshSamplingMode();

        float dt = Time.fixedDeltaTime;
        if (dt <= 1e-6f) return;

        if (activeMode == SamplingMode.RigidbodyVelocity)
        {
            if (motionRb == null) return;
            Vector3 evalPos = (headTransform != null) ? headTransform.position : motionSource.position;
            Vector3 currentVel = motionRb.GetPointVelocity(evalPos);
            float yawRate = Vector3.Dot(motionRb.angularVelocity, motionSource.up);
            if (Mathf.Abs(yawRate) > maxYawRateDegPerSec * Mathf.Deg2Rad) yawRate = 0f;
            StepKinematics(currentVel, yawRate, dt);
        }
        else if (activeMode == SamplingMode.FixedUpdatePosition)
        {
            Vector3 pos = (motionRb != null) ? motionRb.position : motionSource.position;
            Quaternion rot = (motionRb != null) ? motionRb.rotation : motionSource.rotation;
            SamplePosition(pos, rot, dt);
        }
    }

    void LateUpdate()
    {
        if (motionSource == null || manualMode || activeMode != SamplingMode.LateUpdatePosition) return;

        float dt = Time.deltaTime;
        if (dt <= 1e-6f) return; // paused: stop publishing, the sender ramps to zero when stale

        SamplePosition(motionSource.position, motionSource.rotation, dt);
    }

    // =====================================================================
    // Kinematics
    // =====================================================================

    private SamplingMode ResolveSamplingMode(bool logFallback)
    {
        SamplingMode m = samplingMode;
        if (m == SamplingMode.Auto)
        {
            if (motionRb == null) m = SamplingMode.LateUpdatePosition;
            else m = motionRb.isKinematic ? SamplingMode.FixedUpdatePosition : SamplingMode.RigidbodyVelocity;
        }
        if (m == SamplingMode.RigidbodyVelocity && (motionRb == null || motionRb.isKinematic))
        {
            if (logFallback) Debug.LogWarning("[GVS] RigidbodyVelocity mode needs a non-kinematic Rigidbody on/above motionSource. Falling back to " +
                             (motionRb != null ? "FixedUpdatePosition." : "LateUpdatePosition."));
            m = (motionRb != null) ? SamplingMode.FixedUpdatePosition : SamplingMode.LateUpdatePosition;
        }
        return m;
    }

    private void RefreshSamplingMode()
    {
        if (motionRb == null && motionSource != null) motionRb = motionSource.GetComponentInParent<Rigidbody>();

        // Re-resolved every tick so Inspector changes and isKinematic toggles take effect.
        SamplingMode m = ResolveSamplingMode(false);
        if (m != activeMode)
        {
            activeMode = m;
            ResetKinematicsState(); // switching sources mid-stream would create a fake acceleration step
        }
    }

    private void WarnAboutSetup()
    {
        if (motionSource != null && (motionSource.GetComponent<Camera>() != null ||
                                     (headTransform != null && motionSource == headTransform && headTransform.GetComponent<Camera>() != null)))
        {
            Debug.LogWarning("[GVS] motionSource is the HMD camera. Real head movement would drive stimulation. " +
                             "Assign the vehicle / XR rig root instead (headTransform is used for orientation only).");
        }

        if (activeMode == SamplingMode.LateUpdatePosition && motionRb != null && motionRb.interpolation == RigidbodyInterpolation.None)
        {
            Debug.LogWarning("[GVS] Sampling a Rigidbody-driven object in LateUpdate without Rigidbody interpolation. " +
                             "Velocity will alias (0 / 2x on alternating frames). Enable interpolation or use FixedUpdatePosition.");
        }
    }

    /// <summary>Call from teleport / respawn / scene-reset code.</summary>
    public void ResetKinematicsState()
    {
        rawLateralAccel = 0f;
        smoothedLateralAccel = 0f;
        worldAccel = Vector3.zero;
        hasLastPosition = false;
        hasLastVelocity = false;
        hasLastRotation = false;
        if (motionSource != null)
        {
            lastMotionPosition = motionSource.position;
            lastMotionRotation = motionSource.rotation;
        }
    }

    private void SamplePosition(Vector3 pos, Quaternion rot, float dt)
    {
        float yawRate = YawRateFromRotation(rot, dt);

        if (!hasLastPosition)
        {
            lastMotionPosition = pos;
            hasLastPosition = true;
            UpdateOutput(0f, dt);
            return;
        }

        Vector3 vel = (pos - lastMotionPosition) / dt;
        lastMotionPosition = pos;

        if (vel.magnitude > teleportSpeedThreshold)
        {
            // Teleport / respawn: re-warm the velocity stage so the jump never becomes acceleration.
            rejectedSpikes++;
            hasLastVelocity = false;
            UpdateOutput(0f, dt);
            return;
        }

        StepKinematics(vel, yawRate, dt);
    }

    private float YawRateFromRotation(Quaternion current, float dt)
    {
        if (!hasLastRotation)
        {
            lastMotionRotation = current;
            hasLastRotation = true;
            return 0f;
        }

        Quaternion delta = current * Quaternion.Inverse(lastMotionRotation);
        lastMotionRotation = current;

        delta.ToAngleAxis(out float angleDeg, out Vector3 axis);
        if (float.IsNaN(axis.x) || float.IsInfinity(axis.x) || axis.sqrMagnitude < 1e-8f) return 0f;
        if (angleDeg > 180f) angleDeg -= 360f;

        float yawRate = angleDeg * Mathf.Deg2Rad * Vector3.Dot(axis.normalized, motionSource.up) / dt;
        if (Mathf.Abs(yawRate) > maxYawRateDegPerSec * Mathf.Deg2Rad) return 0f; // snap turn
        return yawRate;
    }

    private void StepKinematics(Vector3 currentWorldVelocity, float yawRate, float dt)
    {
        if (dt <= 1e-6f) return;

        if (!hasLastVelocity)
        {
            lastMotionVelocity = currentWorldVelocity;
            hasLastVelocity = true;
            UpdateOutput(0f, dt);
            return;
        }

        // Acceleration in WORLD space first, then project onto the head's right axis,
        // so head rotation alone cannot create fake acceleration.
        Vector3 worldAcceleration = (currentWorldVelocity - lastMotionVelocity) / dt;
        lastMotionVelocity = currentWorldVelocity;
        worldAccel = worldAcceleration;

        float signal;
        if (worldAcceleration.magnitude > spikeRejectAccel)
        {
            // Teleport, snap turn (rig moves through an arc), respawn, or rb.velocity being set
            // directly. The velocity state has been resynced above; contribute nothing this tick.
            rejectedSpikes++;
            rawLateralAccel = 0f;
            signal = 0f;
        }
        else
        {
            Transform orientation = (headTransform != null) ? headTransform : motionSource;
            rawLateralAccel = Vector3.Dot(worldAcceleration, orientation.right);
            signal = rawLateralAccel + yawRateGain * yawRate;
        }

        UpdateOutput(signal, dt);
    }

    private void UpdateOutput(float signal, float dt)
    {
        if (useSmoothing)
        {
            float alpha = 1f - Mathf.Exp(-smoothingSpeed * dt);
            smoothedLateralAccel = Mathf.Lerp(smoothedLateralAccel, signal, alpha);
        }
        else
        {
            smoothedLateralAccel = signal;
        }

        int signedTarget = ComputeSignedTarget(smoothedLateralAccel);
        targetAmplitudeSigned = signedTarget;

        lock (targetLock)
        {
            sharedTargetSignedUa = signedTarget;
            sharedTargetTimestamp = Stopwatch.GetTimestamp();
        }
    }

    /// <summary>Maps lateral acceleration to a signed current target (positive = direction 1).</summary>
    public int ComputeSignedTarget(float lateralAccel)
    {
        float absAccel = Mathf.Abs(lateralAccel);
        if (float.IsNaN(absAccel) || absAccel < accelDeadzone) return 0;

        int cap = Mathf.Clamp(maxAmplitudeMicroAmps, 0, HardMaxAmplitudeMicroAmps);
        float normalized = Mathf.InverseLerp(accelDeadzone, maxExpectedAccel, absAccel);
        int amplitude = Mathf.Clamp(Mathf.RoundToInt(normalized * cap), 0, cap);

        bool isRightward = lateralAccel > 0f;
        if (invertDirection) isRightward = !isRightward;
        return isRightward ? amplitude : -amplitude;
    }

    /// <summary>Unslewed packet for a given acceleration (kept for external callers / tests).</summary>
    public GVSPacket ProcessMovement(float lateralAccel)
    {
        int s = ComputeSignedTarget(lateralAccel);
        return new GVSPacket
        {
            command = CMD_DATA,
            direction = (byte)(s > 0 ? 1 : 0),
            frequency = stimulationFrequency,
            amplitude = Math.Abs(s)
        };
    }

    // =====================================================================
    // BLE connection: a session loop that never gives up.
    //   scan -> discover -> subscribe -> START -> stream ... drop -> full reset -> scan again
    // A session drops on: too many failed writes in a row, notification silence, a STOP notify
    // from the ESP32 (e-stop / sleep button), or a hung native write. A failed attempt (device
    // not found, service missing, subscribe failed, ...) is handled the same way: reset, retry.
    // =====================================================================

    public void InitComm()
    {
        if (bleConnectThread != null && bleConnectThread.IsAlive)
        {
            Debug.LogWarning("[GVS] InitComm ignored: BLE threads are already running.");
            return;
        }

        if (rxCallback == null) rxCallback = QueueReceived;

        Interlocked.Exchange(ref shutdownStarted, 0);
        isRunning = true;
        isConnectedAndReady = false;
        linkLost = false;
        consecutiveWriteFailures = 0;
        connDeviceId = connServiceUuid = connCharUuid = null;
        bleStatus = "Starting";
        outputEnabled = isActiveAndEnabled;
        shutdownEvent.Reset();

        bleConnectThread = new Thread(BleSessionLoop) { IsBackground = true, Name = "GVS BLE Session" };
        bleConnectThread.Start();
    }

    private static string NormalizeMac(string mac)
    {
        return string.IsNullOrEmpty(mac) ? "" : mac.Trim().ToLowerInvariant().Replace('-', ':');
    }

    private static bool IdMatchesMac(string id, string normalizedMac)
    {
        return !string.IsNullOrEmpty(id) && id.Trim().ToLowerInvariant().EndsWith(normalizedMac, StringComparison.Ordinal);
    }

    private static double MsBetween(long fromTicks, long toTicks)
    {
        return (toTicks - fromTicks) * 1000.0 / Stopwatch.Frequency;
    }

    private void BleSessionLoop()
    {
        // Configuration errors can never succeed, so they are the only reason to stop for good.
        string mac = NormalizeMac(targetMacAddress);
        string fixedId = (deviceId ?? "").Trim();
        if (string.IsNullOrEmpty(fixedId) && string.IsNullOrEmpty(mac) && string.IsNullOrEmpty((targetDeviceName ?? "").Trim()))
        {
            bleStatus = "STOPPED: no deviceId, targetMacAddress or targetDeviceName set";
            Debug.LogError("[GVS] " + bleStatus);
            return;
        }
        if (!string.IsNullOrEmpty(fixedId) && !string.IsNullOrEmpty(mac) && !IdMatchesMac(fixedId, mac))
        {
            bleStatus = "STOPPED: deviceId does not end with targetMacAddress";
            Debug.LogError("[GVS] deviceId '" + fixedId + "' does not end with targetMacAddress '" + mac + "'. Refusing to connect to a possibly different stimulator.");
            return;
        }

        bool first = true;
        while (isRunning)
        {
            if (!first)
            {
                ResetBleSession(); // wipe the DLL's cached device, services and subscription
                if (!isRunning) break;
                if (StuckWriterCount() > MaxAbandonedSenders)
                {
                    bleStatus = "STOPPED: native BLE writes hung " + StuckWriterCount() + " times (restart the app)";
                    Debug.LogError("[GVS] " + bleStatus);
                    break;
                }
                bleStatus = "Not connected (" + lastFailure + "). Retrying...";
                if (shutdownEvent.Wait(1000)) break; // short pause between attempts
            }
            first = false;
            connectAttempts++;
            lastFailure = "unknown";

            try
            {
                if (ConnectOnce(mac, fixedId)) RunSession();
            }
            catch (Exception e)
            {
                lastFailure = "exception: " + e.Message;
                if (isRunning) Debug.LogWarning("[GVS] BLE attempt exception: " + e.Message + ". DLL: " + BLE.GetError());
            }
        }
    }

    // One connection attempt. Returns true once START has been queued; false (with lastFailure set) otherwise.
    private bool ConnectOnce(string mac, string fixedId)
    {
        ble = new BLE();
        string dev = fixedId;

        if (string.IsNullOrEmpty(dev))
        {
            dev = ScanForDevice(mac);
            if (string.IsNullOrEmpty(dev)) { lastFailure = "device not found within " + scanTimeoutSeconds + " s"; return false; }
        }
        else
        {
            // No scan will run, so clear the DLL's quit flag left by the last reset / Play session.
            BLE.ResetNativeState();
        }
        connectedDeviceId = dev;
        if (!isRunning) return false;

        // Discover Services
        bleStatus = "Found " + dev + ". Discovering services";
        List<string> services = BLE.ScanAndGetServices(dev);
        string svc = MatchUuid(serviceUuid, services);
        if (string.IsNullOrEmpty(svc))
        {
            lastFailure = "service not found";
            Debug.LogWarning("[GVS] Service UUID not found: " + serviceUuid + " (found " + services.Count + " services). DLL: " + BLE.GetError());
            return false;
        }
        if (!isRunning) return false;

        // Discover Characteristics
        bleStatus = "Service found. Discovering characteristics";
        Dictionary<string, string> charMap = BLE.ScanAndGetCharacteristics(dev, svc);
        string writeChar = MatchUuid(characteristicUuid, charMap.Values);
        if (string.IsNullOrEmpty(writeChar))
        {
            lastFailure = "write characteristic not found";
            Debug.LogWarning("[GVS] Write characteristic not found: " + characteristicUuid + ". DLL: " + BLE.GetError());
            return false;
        }
        string notifyChar = MatchUuid(notifyCharacteristicUuid, charMap.Values);

        // From here on, shutdown can address the device with a STOP even if later steps fail.
        connDeviceId = dev;
        connServiceUuid = svc;
        connCharUuid = writeChar;
        if (!isRunning) return false;

        if (!string.IsNullOrEmpty(notifyChar))
        {
            bleStatus = "Subscribing to notifications";
            if (!ble.Connect(dev, svc, new string[] { notifyChar }))
            {
                lastFailure = "subscribe failed";
                Debug.LogWarning("[GVS] Subscribe to notify characteristic failed. DLL: " + BLE.GetError());
                return false;
            }
            notifySubscribed = true;
            Thread.Sleep(200); // let the CCCD write settle before the handshake
        }
        else
        {
            Debug.LogWarning("[GVS] Notify characteristic " + notifyCharacteristicUuid + " not found; continuing without subscription (no silence detection).");
        }
        if (!isRunning) return false;

        // Handshake. Write-without-response: success means Windows queued it, not that the ESP32 got it.
        bleStatus = "Sending START";
        if (!SendCommandWithRetry(new BLE.PacketWriter(dev, svc, writeChar), CMD_START, 3))
        {
            lastFailure = "START write failed";
            Debug.LogWarning("[GVS] START handshake write failed. DLL: " + BLE.GetError());
            return false;
        }
        return isRunning;
    }

    private string ScanForDevice(string mac)
    {
        string wantName = (targetDeviceName ?? "").Trim();

        // Not disposed on purpose: a late callback from the scan thread must never hit a disposed handle.
        ManualResetEventSlim foundSignal = new ManualResetEventSlim(false);
        string discoveredId = null;
        string what = !string.IsNullOrEmpty(wantName)
            ? "'" + wantName + "'" + (!string.IsNullOrEmpty(mac) ? " with MAC " + mac : "")
            : "MAC " + mac;
        string attempt = connectAttempts > 1 ? " (attempt " + connectAttempts + ")" : "";
        HashSet<string> seen = new HashSet<string>(); // scan thread only
        bleStatus = "Scanning for " + what + attempt + "...";

        activeScan = BLE.ScanDevices((id, name) =>
        {
            if (seen.Add(id)) bleStatus = "Scanning for " + what + attempt + "... (" + seen.Count + " BLE devices seen)";
            // Name is the main match; the MAC, if set, is an extra filter on top of it.
            bool nameOk = string.IsNullOrEmpty(wantName) ||
                          (!string.IsNullOrEmpty(name) && string.Equals(name.Trim(), wantName, StringComparison.OrdinalIgnoreCase));
            bool macOk = string.IsNullOrEmpty(mac) || IdMatchesMac(id, mac);
            bool match = nameOk && macOk;
            if (!match) return;

            if (Interlocked.CompareExchange(ref discoveredId, id, null) == null)
            {
                Debug.Log("[GVS] Found " + name + " (" + id + ")");
                foundSignal.Set();
            }
        });

        int waitedMs = 0, timeoutMs = Mathf.RoundToInt(scanTimeoutSeconds * 1000f);
        while (isRunning && waitedMs < timeoutMs && !foundSignal.Wait(100)) waitedMs += 100;

        activeScan.Cancel();
        if (!BLE.WaitForScanToFinish(2000))
            Debug.LogWarning("[GVS] Scan thread did not exit within 2 s.");

        if (!isRunning) return null;
        string result = Volatile.Read(ref discoveredId);
        if (string.IsNullOrEmpty(result))
            Debug.LogWarning("[GVS] " + what + " not found within " + scanTimeoutSeconds + " s. Resetting BLE and scanning again.");
        return result;
    }

    // Streams until the session drops (or shutdown). Runs on the session thread.
    private void RunSession()
    {
        Volatile.Write(ref dropReason, null);
        linkLost = false;
        consecutiveWriteFailures = 0;
        gotNotification = false;
        long sessionStart = Stopwatch.GetTimestamp();
        Interlocked.Exchange(ref lastNotifyTicks, sessionStart);
        bool warnedNoData = false;
        isConnectedAndReady = true;
        sessionsStarted++;
        bleStatus = "Streaming";
        Debug.Log("[GVS] Pipeline active" + (sessionsStarted > 1 ? " (reconnect #" + (sessionsStarted - 1) + ")" : "") +
                  ". Streaming at up to " + sendRateHz + " Hz on a dedicated thread.");

        // Sending and receiving run on separate threads, so a slow native write can never
        // stop notifications from being read (and vice versa).
        int gen = Interlocked.Increment(ref senderGeneration);
        Thread sender = StartBleThread(() => BleSenderLoop(gen), "GVS BLE Sender #" + gen, System.Threading.ThreadPriority.AboveNormal);
        bleSenderThread = sender;
        Thread receiver = null;
        if (notifySubscribed)
        {
            receiver = StartBleThread(() => BleReceiverLoop(gen), "GVS BLE Receiver #" + gen, System.Threading.ThreadPriority.Normal);
            bleReceiverThread = receiver;
        }

        while (isRunning && Volatile.Read(ref dropReason) == null)
        {
            if (shutdownEvent.Wait(100)) break;
            long now = Stopwatch.GetTimestamp();

            // The DLL's rare "SendData never returns" hang. While stuck no packets flow, so the
            // ESP32 watchdog has already zeroed the output.
            long since = Interlocked.Read(ref writeInFlightSince);
            if (since != 0 && MsBetween(since, now) > writeStallTimeoutMs)
                RequestReconnect("a native write hung for over " + writeStallTimeoutMs + " ms");

            // The ESP32 notifies every 12 ms while connected, so silence means the link is gone.
            // Only armed once data has actually arrived: if notifications never work, keep sending.
            if (notifySubscribed && notifyTimeoutSeconds > 0f)
            {
                if (gotNotification)
                {
                    if (MsBetween(Interlocked.Read(ref lastNotifyTicks), now) > notifyTimeoutSeconds * 1000f)
                        RequestReconnect("no data from the ESP32 for " + notifyTimeoutSeconds + " s");
                }
                else if (!warnedNoData && MsBetween(sessionStart, now) > 3000)
                {
                    warnedNoData = true;
                    Debug.LogWarning("[GVS] Subscribed, but nothing has arrived from the ESP32 after 3 s. Sending continues; " +
                                     "silence detection stays off until the first packet arrives. Check that the firmware notifies.");
                }
            }
        }

        isConnectedAndReady = false;
        StopSessionThreads(sender, receiver);
        currentOutputAmplitude = 0;
        measuredSendRateHz = 0f;

        if (isRunning)
        {
            lastFailure = "dropped: " + Volatile.Read(ref dropReason);
            Debug.LogWarning("[GVS] BLE session " + lastFailure + ". Resetting BLE and scanning again.");
        }
    }

    // Any thread. The first reason wins; the session thread tears down and reconnects.
    private void RequestReconnect(string reason)
    {
        if (Interlocked.CompareExchange(ref dropReason, reason, null) == null)
            linkLost = true; // the sender zeroes its target immediately
    }

    // Full reset between sessions: stop scanning, call native Quit() (closes the device and clears
    // the DLL's caches and subscriptions), drop queued notifications. The next attempt rescans.
    private void ResetBleSession()
    {
        bleStatus = "Resetting BLE";
        isConnectedAndReady = false;
        notifySubscribed = false;
        connDeviceId = connServiceUuid = connCharUuid = null;
        connectedDeviceId = "";

        try { if (activeScan != null) activeScan.Cancel(); } catch { }
        BLE.WaitForScanToFinish(2000);

        lock (nativeLock)
        {
            if (!isRunning) return; // shutdown owns the final Quit()
            // Quit() is called even if a write is stuck: without it Windows keeps the link open, the
            // ESP32 never advertises again, and the scan can never find it. A stuck SendData waits
            // on its own private signal, which Quit() does not touch (checked in the DLL).
            if (StuckWriterCount() > 0)
                Debug.LogWarning("[GVS] A native write is still stuck; calling Quit() anyway so Windows releases the connection.");
            try { BLE.Impl.Quit(); }
            catch (Exception e) { Debug.LogWarning("[GVS] Quit() during reset threw: " + e.Message); }
        }

        ble = null;
        lock (rxLock) rxQueue.Clear();
    }

    private bool SendCommandWithRetry(BLE.PacketWriter writer, byte command, int attempts)
    {
        byte[] buf = new byte[GVSPacket.Size];
        new GVSPacket { command = command }.WriteToBuffer(buf);
        for (int i = 0; i < attempts; i++)
        {
            if (writer.Write(buf, GVSPacket.Size)) return true;
            if (i + 1 < attempts) Thread.Sleep(100);
        }
        return false;
    }

    private static Thread StartBleThread(ThreadStart body, string name, System.Threading.ThreadPriority priority)
    {
        Thread t = new Thread(body) { IsBackground = true, Name = name, Priority = priority };
        t.Start();
        return t;
    }

    // Ends this session's sender and receiver. A write can legitimately block for a while when the
    // link is going down, so the sender gets up to Write Stall Timeout to come back before it is
    // treated as stuck and abandoned (it exits on its own if the call ever returns).
    private void StopSessionThreads(Thread sender, Thread receiver)
    {
        Interlocked.Increment(ref senderGeneration);
        if (receiver != null) receiver.Join(1000); // only does quick non-blocking polls

        // Wait for whatever is left of the stall timeout of the write in progress (at least 1 s).
        int waitMs = writeStallTimeoutMs;
        long since = Interlocked.Read(ref writeInFlightSince);
        if (since != 0) waitMs -= (int)MsBetween(since, Stopwatch.GetTimestamp());
        waitMs = Mathf.Max(1000, waitMs);

        if (sender != null && !sender.Join(waitMs))
        {
            lock (abandonedThreads) abandonedThreads.Add(sender);
            Debug.LogError("[GVS] Sender thread still stuck in a native write after " + writeStallTimeoutMs + " ms in total; abandoning it.");
        }
        Interlocked.Exchange(ref writeInFlightSince, 0);
    }

    // Receiver thread: reads queued notifications out of the DLL every ~5 ms.
    private void BleReceiverLoop(int myGen)
    {
        while (isRunning && myGen == Volatile.Read(ref senderGeneration))
        {
            try { notificationsReceived += BLE.DrainNotifications(64, rxCallback); }
            catch (Exception ex) { if (isRunning) Debug.LogWarning("[GVS] Notification read failed: " + ex.Message); }
            if (shutdownEvent.Wait(5)) break;
        }
    }

    private int StuckWriterCount()
    {
        lock (abandonedThreads)
        {
            abandonedThreads.RemoveAll(th => !th.IsAlive);
            return abandonedThreads.Count;
        }
    }

    // =====================================================================
    // Sender thread
    // =====================================================================

    private void BleSenderLoop(int myGen)
    {
        BLE.PacketWriter writer = new BLE.PacketWriter(connDeviceId, connServiceUuid, connCharUuid);
        byte[] buf = new byte[GVSPacket.Size];
        long freq = Stopwatch.Frequency;
        long next = Stopwatch.GetTimestamp();
        long lastTick = next;
        long rateWindowStart = next;
        int sentInWindow = 0;
        float slewed = 0f;          // signed uA actually commanded

        while (isRunning && myGen == Volatile.Read(ref senderGeneration))
        {
            // ---- Deadline scheduling (no drift; no burst after falling behind) ----
            float rate = Mathf.Clamp(sendRateHz, 20f, 100f);
            long interval = (long)(freq / rate);
            next += interval;
            long now = Stopwatch.GetTimestamp();
            if (now - next > interval) next = now;
            int waitMs = (int)((next - now) * 1000 / freq);
            if (waitMs > 0 && shutdownEvent.Wait(waitMs)) break;
            if (!isRunning || myGen != Volatile.Read(ref senderGeneration)) break;

            now = Stopwatch.GetTimestamp();
            float dt = Mathf.Min((float)(now - lastTick) / freq, 0.05f);
            lastTick = now;

            // ---- Target: zero when stale, disabled, paused, unfocused or the link is dropping ----
            int target;
            long stamp;
            lock (targetLock)
            {
                target = sharedTargetSignedUa;
                stamp = sharedTargetTimestamp;
            }
            bool stale = stamp == 0 || (now - stamp) * 1000 / freq > staleTimeoutMs;
            bool muted = !outputEnabled || appPaused || (zeroOutputWhenUnfocused && appUnfocused);
            if (stale || muted || linkLost) target = 0;

            int cap = Mathf.Clamp(maxAmplitudeMicroAmps, 0, HardMaxAmplitudeMicroAmps);
            target = Mathf.Clamp(target, -cap, cap);

            // ---- Slew limit on the SIGNED value: polarity changes pass through zero ----
            float maxStep = Mathf.Max(500f, slewRateMicroAmpsPerSec) * dt;
            float perPacketCap = maxStepPerPacketMicroAmps;
            if (perPacketCap > 0f) maxStep = Mathf.Min(maxStep, perPacketCap);
            slewed = Mathf.MoveTowards(slewed, target, maxStep);

            int amp = Mathf.Clamp(Mathf.RoundToInt(Mathf.Abs(slewed)), 0, HardMaxAmplitudeMicroAmps);
            byte dir = (byte)(slewed > 0f ? 1 : 0);

            try
            {
                new GVSPacket { command = CMD_DATA, direction = dir, frequency = stimulationFrequency, amplitude = amp }.WriteToBuffer(buf);
                bool ok = TrackedWrite(writer, buf, myGen);
                if (myGen != Volatile.Read(ref senderGeneration)) break; // abandoned while blocked

                if (ok)
                {
                    consecutiveWriteFailures = 0;
                    currentOutputAmplitude = amp;
                    currentOutputDirection = dir;
                    sentInWindow++;
                }
                else
                {
                    OnWriteFailed(ref slewed);
                }
            }
            catch (Exception ex)
            {
                if (isRunning) Debug.LogWarning("[GVS] Write exception: " + ex.Message);
                OnWriteFailed(ref slewed);
            }

            // ---- Measured rate ----
            double windowSec = (double)(now - rateWindowStart) / freq;
            if (windowSec >= 1.0)
            {
                measuredSendRateHz = (float)(sentInWindow / windowSec);
                sentInWindow = 0;
                rateWindowStart = now;
            }
        }
    }

    private bool TrackedWrite(BLE.PacketWriter writer, byte[] buf, int myGen)
    {
        Interlocked.Exchange(ref writeInFlightSince, Stopwatch.GetTimestamp());
        try
        {
            return writer.Write(buf, GVSPacket.Size);
        }
        finally
        {
            if (myGen == Volatile.Read(ref senderGeneration))
                Interlocked.Exchange(ref writeInFlightSince, 0);
        }
    }

    private void OnWriteFailed(ref float slewed)
    {
        consecutiveWriteFailures++;
        if (consecutiveWriteFailures == 1 && isRunning)
        {
            // Note: this DLL reports failed WRITES as "Error subscribing to characteristic ...".
            Debug.LogWarning("[GVS] BLE write failed. DLL: " + BLE.GetError());
        }
        if (consecutiveWriteFailures >= linkLossFailureThreshold)
        {
            slewed = 0f; // the ESP32 watchdog will have zeroed the output; restart the ramp from zero
            RequestReconnect(consecutiveWriteFailures + " failed writes in a row");
        }
    }

    // =====================================================================
    // Receiving: packets the ESP32 sends on the notify characteristic
    // =====================================================================

    // Receiver thread: copy the bytes and hand them to the main thread.
    private void QueueReceived(byte[] buf, int len)
    {
        if (buf == null || len <= 0) return;
        Interlocked.Exchange(ref lastNotifyTicks, Stopwatch.GetTimestamp());
        gotNotification = true;
        // Before shutting BLE down for e-stop / sleep, the ESP32 sends one STOP: reconnect right away.
        if (len == GVSPacket.Size && buf[0] == CMD_STOP)
            RequestReconnect("the ESP32 sent STOP (e-stop or sleep button)");
        byte[] copy = new byte[len];
        Buffer.BlockCopy(buf, 0, copy, 0, len);
        lock (rxLock)
        {
            if (rxQueue.Count >= 64) rxQueue.Dequeue(); // keep the newest
            rxQueue.Enqueue(copy);
        }
    }

    // Main thread (called from Update): parse, store, log.
    private void ProcessReceivedPackets()
    {
        while (true)
        {
            byte[] data;
            lock (rxLock)
            {
                if (rxQueue.Count == 0) return;
                data = rxQueue.Dequeue();
            }

            lastReceivedLength = data.Length;
            if (data.Length != GVSPacket.Size)
            {
                badSizePackets++;
                if (logReceivedPackets || !warnedBadSize)
                    Debug.LogWarning("[GVS] Received " + data.Length + " bytes, not a 10-byte GVS packet: [" +
                                     BitConverter.ToString(data, 0, Mathf.Min(data.Length, 32)) + "]" +
                                     (warnedBadSize ? "" : ". All such packets are ignored. A 12-byte packet usually means the firmware struct is not packed."));
                warnedBadSize = true;
                continue;
            }

            lastReceivedPacket = GVSPacket.FromBuffer(data);
            hasReceivedPacket = true;
            LatestReceivedPacket = lastReceivedPacket;
            HasReceivedPacket = true;

            if (logReceivedPackets)
                Debug.Log("[GVS] Received packet: " + lastReceivedPacket);
        }
    }

    // =====================================================================
    // Helpers
    // =====================================================================

    private static string CleanUuid(string uuid)
    {
        return string.IsNullOrEmpty(uuid) ? "" : uuid.Trim().Trim('{', '}').ToLowerInvariant();
    }

    private static string MatchUuid(string target, IEnumerable<string> candidates)
    {
        string cleanTarget = CleanUuid(target);
        if (cleanTarget.Length == 0) return null;
        foreach (string c in candidates)
        {
            if (CleanUuid(c) == cleanTarget)
                return c;
        }
        return null;
    }

    // =====================================================================
    // Shutdown: strictly ordered, runs once, never freezes the main thread.
    //   1. stop producing / sending
    //   2. wait (bounded) for the sender to leave native code
    //   3. send STOP (queued write-without-response), give the radio time to transmit it
    //   4. stop the session thread (its reconnect loop checks isRunning)
    //   5. call native Quit() only if no native write is still in flight
    // The firmware must ALSO zero its outputs on BLE disconnect and on watchdog timeout.
    // =====================================================================
    void OnApplicationQuit() { ShutdownBle(); }
    void OnDestroy() { ShutdownBle(); }

    private void ShutdownBle()
    {
        if (Interlocked.Exchange(ref shutdownStarted, 1) == 1) return;
        if (!isRunning && bleConnectThread == null) return; // never started

        Debug.Log("[GVS] Shutdown: begin");

        isRunning = false;
        isConnectedAndReady = false;
        outputEnabled = false;
        Interlocked.Increment(ref senderGeneration);
        shutdownEvent.Set();

        BLE bleToClose = ble;
        ble = null;
        string dev = connDeviceId, svc = connServiceUuid, chr = connCharUuid;
        Thread sender = bleSenderThread;
        Thread receiver = bleReceiverThread;
        Thread connector = bleConnectThread;
        BLE.BLEScan scan = activeScan;

        Thread teardown = new Thread(() =>
        {
            try
            {
                try { if (scan != null) scan.Cancel(); } catch { }

                if (receiver != null && receiver.IsAlive) receiver.Join(200);
                bool senderStopped = sender == null || !sender.IsAlive || sender.Join(1000);
                Debug.Log("[GVS] Shutdown: sender stopped = " + senderStopped);

                // Don't overlap a reset's Quit() on the session thread (it holds this lock only briefly).
                bool locked = false;
                Monitor.TryEnter(nativeLock, 1000, ref locked);
                try
                {
                    if (!string.IsNullOrEmpty(dev) && !string.IsNullOrEmpty(svc) && !string.IsNullOrEmpty(chr))
                    {
                        byte[] stopBuf = new byte[GVSPacket.Size];
                        new GVSPacket { command = CMD_STOP }.WriteToBuffer(stopBuf);
                        BLE.PacketWriter w = new BLE.PacketWriter(dev, svc, chr);
                        bool ok = w.Write(stopBuf, GVSPacket.Size) || w.Write(stopBuf, GVSPacket.Size);
                        if (ok)
                            Debug.Log("[GVS] Shutdown: STOP queued (write-without-response: delivery is not acknowledged)");
                        else
                            Debug.LogWarning("[GVS] Shutdown: STOP write failed. Relying on firmware disconnect/watchdog. DLL: " + BLE.GetError());

                        // Give Windows time to put the queued STOP on air before the link is torn down.
                        Thread.Sleep(100);
                    }

                    if (connector != null && connector.IsAlive) connector.Join(500);

                    if (senderStopped && StuckWriterCount() == 0)
                    {
                        Debug.Log("[GVS] Shutdown: calling native Quit()");
                        if (bleToClose != null) bleToClose.Close();
                        else BLE.Impl.Quit();
                        Debug.Log("[GVS] Shutdown: native Quit() returned");
                    }
                    else
                    {
                        Debug.LogWarning("[GVS] Shutdown: a native write is still in flight; skipping Quit() to avoid a crash in the DLL.");
                    }
                }
                finally
                {
                    if (locked) Monitor.Exit(nativeLock);
                }
            }
            catch (Exception e)
            {
                Debug.LogWarning("[GVS] Shutdown exception: " + e.Message);
            }
        })
        { IsBackground = true, Name = "GVS BLE Teardown" };

        teardown.Start();

        if (!teardown.Join(3000))
            Debug.LogWarning("[GVS] Shutdown: native teardown still blocked after 3 s - abandoning it so Unity can exit.");
    }
}