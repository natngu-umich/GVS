using System.Text;
using UnityEngine;
using UnityEngine.UI;
using UnityEngine.XR;

/// <summary>
/// Exhibition demo: a VR thumbstick sets the GVS current directly ("rate control").
///   Hold right   -> current ramps toward +max (direction 1)
///   Hold left    -> current ramps down, through 0, toward -max (direction 0)
///   Let go       -> current stays where it is
///   Hold A / X   -> back to 0 (GVSController's ramp makes the drop smooth)
///   Press B / Y  -> move the info panel in front of you
/// The stick tilt sets how FAST the current changes, not the current itself.
///
/// Put this on the same GameObject as GVSController (which does BLE, the 3000 uA cap,
/// the ramp, heartbeat and shutdown). Do NOT also add GVSJoystickTest: both write manualInput.
/// Menu "GVS > Build Joystick Demo Scene" creates a scene with all the display fields wired up.
/// </summary>
[DefaultExecutionOrder(-50)] // run before GVSController.Update so it uses this frame's value
[RequireComponent(typeof(GVSController))]
public class GVSJoystickRampDemo : MonoBehaviour
{
    [Header("Controller")]
    [Tooltip("Which hand's thumbstick drives the demo.")]
    public XRNode hand = XRNode.RightHand;
    [Tooltip("Stick tilt (0..1) below which nothing changes, so a resting thumb doesn't drift the current.")]
    [Range(0f, 0.9f)] public float stickDeadzone = 0.2f;

    [Header("Ramp")]
    [Tooltip("How fast the current changes at full tilt (uA per second). 500 -> 6 s from 0 to 3000 uA.")]
    public float rampRateMicroAmpsPerSec = 500f;
    [Tooltip("Demo range (uA). Also limited by GVSController's Max Amplitude and its 3000 uA hard cap.")]
    [Range(0, GVSController.HardMaxAmplitudeMicroAmps)] public int demoMaxMicroAmps = GVSController.HardMaxAmplitudeMicroAmps;
    [Tooltip("Arrow keys ramp, Space resets, C re-centres the panel: for testing without the headset.")]
    public bool keyboardFallback = true;

    [Header("Display (all optional)")]
    [Tooltip("World-space panel, placed in front of the head shortly after Play starts and when B / Y is pressed.")]
    public Transform panel;
    public float panelDistance = 1.3f;
    [Tooltip("How far below eye height the panel's centre sits (m).")]
    public float panelBelowEyes = 0.15f;
    public Text statusText;
    public Text commandedText;
    public Slider commandedSlider;
    public Text measuredText;
    public Slider measuredSlider;
    public Text infoText;
    [Tooltip("Also draw everything as plain text on the PC monitor (Game view). Not visible in the headset.")]
    public bool showOnMonitor = true;

    [Header("Read-Only")]
    public bool controllerFound;
    public float stickX;
    [Tooltip("The value being commanded, signed (+ = direction 1).")]
    public float commandedMicroAmps;

    private GVSController gvs;
    private InputDevice device;
    private XRNode deviceHand;
    private bool hadController;
    private bool recenterWasDown;
    private bool panelPlaced;
    private float nextTextTime;
    private string readout = "";
    private GUIStyle guiStyle;
    private readonly StringBuilder sb = new StringBuilder(512);

    void Start()
    {
        gvs = GetComponent<GVSController>();
        gvs.manualMode = true;
        gvs.manualInputIsCurrent = true;
        gvs.manualInput = 0f;
        gvs.logReceivedPackets = false; // 83 packets/s of Console logging would hurt the frame rate
    }

    void OnDisable()
    {
        commandedMicroAmps = 0f;
        if (gvs != null) gvs.manualInput = 0f;
    }

    void Update()
    {
        ReadController(out float x, out bool reset, out bool recenter);
#if ENABLE_LEGACY_INPUT_MANAGER
        if (keyboardFallback)
        {
            if (Input.GetKey(KeyCode.RightArrow)) x = 1f;
            else if (Input.GetKey(KeyCode.LeftArrow)) x = -1f;
            if (Input.GetKey(KeyCode.Space)) reset = true;
            if (Input.GetKeyDown(KeyCode.C)) recenter = true;
        }
#endif
        stickX = x;

        int cap = Mathf.Min(demoMaxMicroAmps, gvs.maxAmplitudeMicroAmps);
        bool muted = !gvs.isBleReady || (gvs.zeroOutputWhenUnfocused && !Application.isFocused);

        if (muted || reset)
        {
            // Restart from 0 rather than jumping back to the old value when the link / focus returns.
            commandedMicroAmps = 0f;
        }
        else
        {
            // Rate control: 0 inside the deadzone, rising linearly to 1 at full tilt.
            float speed = Mathf.InverseLerp(stickDeadzone, 1f, Mathf.Abs(x));
            commandedMicroAmps += Mathf.Sign(x) * speed * rampRateMicroAmpsPerSec * Time.deltaTime;
        }
        commandedMicroAmps = Mathf.Clamp(commandedMicroAmps, -cap, cap);

        // GVSController with Manual Input Is Current: manualInput x maxAmplitude = signed uA.
        gvs.manualInput = gvs.maxAmplitudeMicroAmps > 0 ? commandedMicroAmps / gvs.maxAmplitudeMicroAmps : 0f;

        // Head tracking needs a moment to start, so the panel is placed after 1 s.
        if (recenter || (!panelPlaced && Time.timeSinceLevelLoad > 1f)) PlacePanel();

        UpdateSliders(cap); // every frame, so the handles move smoothly
        if (Time.unscaledTime >= nextTextTime)
        {
            nextTextTime = Time.unscaledTime + 0.1f; // 10 Hz is plenty for text
            UpdateTexts(cap);
        }
    }

    // Thumbstick X, reset button (A / X, held), recenter button (B / Y, on press).
    private void ReadController(out float x, out bool reset, out bool recenter)
    {
        x = 0f;
        reset = false;
        recenter = false;

        if (!device.isValid || deviceHand != hand)
        {
            device = InputDevices.GetDeviceAtXRNode(hand);
            deviceHand = hand;
        }
        controllerFound = device.isValid;

        if (!controllerFound)
        {
            recenterWasDown = false;
            if (hadController)
            {
                hadController = false;
                commandedMicroAmps = 0f;
                Debug.LogWarning("[GVS Demo] Controller lost: current reset to 0.");
            }
            return;
        }
        hadController = true;

        if (device.TryGetFeatureValue(CommonUsages.primary2DAxis, out Vector2 axis)) x = axis.x;
        device.TryGetFeatureValue(CommonUsages.primaryButton, out reset);
        device.TryGetFeatureValue(CommonUsages.secondaryButton, out bool b);
        recenter = b && !recenterWasDown;
        recenterWasDown = b;
    }

    private void PlacePanel()
    {
        panelPlaced = true;
        Camera cam = Camera.main;
        if (panel == null || cam == null) return;

        Transform head = cam.transform;
        Vector3 fwd = Vector3.ProjectOnPlane(head.forward, Vector3.up); // ignore head pitch
        if (fwd.sqrMagnitude < 1e-4f) fwd = Vector3.ProjectOnPlane(head.up, Vector3.up);
        fwd.Normalize();
        panel.position = head.position + fwd * panelDistance - Vector3.up * panelBelowEyes;
        panel.rotation = Quaternion.LookRotation(fwd, Vector3.up);
    }

    private void UpdateSliders(int cap)
    {
        float range = Mathf.Max(1, cap);
        if (commandedSlider != null)
        {
            commandedSlider.minValue = -range;
            commandedSlider.maxValue = range;
            commandedSlider.value = commandedMicroAmps;
        }
        if (measuredSlider != null)
        {
            bool live = gvs.hasReceivedPacket && gvs.lastReceivedPacket.command == GVSController.CMD_DATA;
            measuredSlider.minValue = -range;
            measuredSlider.maxValue = range;
            measuredSlider.value = live ? gvs.lastReceivedPacket.amplitude : 0f;
        }
    }

    private void UpdateTexts(int cap)
    {
        int cmd = Mathf.RoundToInt(commandedMicroAmps);
        string status = "BLE: " + gvs.bleStatus;
        string commanded = "Commanded: " + Signed(cmd) + " µA  " +
                           (cmd > 0 ? "(direction 1)" : cmd < 0 ? "(direction 0)" : "(off)") + "     range ±" + cap + " µA";

        string measured;
        GVSController.GVSPacket p = gvs.lastReceivedPacket;
        if (!gvs.hasReceivedPacket)
            measured = "Measured by ESP32: nothing received yet";
        else if (p.command == GVSController.CMD_STOP)
            measured = "ESP32 sent STOP (e-stop or sleep button): its output is off";
        else
            // Firmware: real current = Unity's uA x pot fraction, so that is what the sensor should read.
            measured = "Measured by ESP32: " + Signed(p.amplitude) + " µA   (pot " + p.frequency + " %, expect about " +
                       Mathf.RoundToInt(gvs.currentOutputAmplitude * p.frequency / 100f) + " µA)";

        sb.Length = 0;
        sb.Append("Sending:  DATA  dir ").Append(gvs.currentOutputDirection).Append("  ").Append(gvs.currentOutputAmplitude)
          .Append(" µA  at ").Append(gvs.measuredSendRateHz.ToString("F0")).Append(" packets/s\n");
        sb.Append("Received: ").Append(gvs.notificationsReceived).Append(" packets from ESP32");
        if (gvs.hasReceivedPacket) sb.Append("   last: ").Append(p.ToString());
        sb.Append('\n');
        if (controllerFound)
            sb.Append("Stick right = +   left = -   let go = hold\nA / X = back to 0     B / Y = move this panel");
        else
            sb.Append("VR controller not found").Append(keyboardFallback ? " (keyboard: arrows, Space = 0, C = panel)" : "");
        string info = sb.ToString();

        if (statusText != null) statusText.text = status;
        if (commandedText != null) commandedText.text = commanded;
        if (measuredText != null) measuredText.text = measured;
        if (infoText != null) infoText.text = info;

        readout = status + "\n" + commanded + "\n" + measured + "\n" + info;
    }

    private static string Signed(int v) { return v > 0 ? "+" + v : v.ToString(); }

    // Monitor readout. IMGUI draws on the PC screen, not inside the headset.
    void OnGUI()
    {
        if (!showOnMonitor) return;
        if (guiStyle == null)
            guiStyle = new GUIStyle(GUI.skin.label) { fontSize = Mathf.Max(14, Screen.height / 36) };
        Rect r = new Rect(20, 20, Screen.width - 40, guiStyle.fontSize * 10f);
        GUI.Box(r, GUIContent.none);
        GUI.Label(new Rect(r.x + 10, r.y + 5, r.width - 20, r.height - 10), readout, guiStyle);
    }
}
