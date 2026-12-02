using System.Text;
using UnityEngine;
using UnityEngine.XR;

/// <summary>
/// Small stats overlay in the top-left of the PC monitor (Game view), like an FPS counter.
/// It is drawn with IMGUI, so it is NOT visible inside the headset.
///   F1, ` (backquote) or a click on the LEFT thumbstick cycles:  tag -> expanded -> hidden -> tag
/// Read-only: it only displays GVSController's public telemetry and never changes anything.
/// </summary>
public class GVSDebugOverlay : MonoBehaviour
{
    public enum Mode { Tag, Expanded, Hidden }

    [Tooltip("Controller to read. Empty = the one on this GameObject, otherwise the first one in the scene.")]
    public GVSController gvs;
    [Tooltip("State when Play starts.")]
    public Mode mode = Mode.Tag;
    public KeyCode toggleKey = KeyCode.F1;
    [Tooltip("Clicking the left thumbstick also cycles the overlay.")]
    public bool toggleWithLeftStickClick = true;
    [Range(0.5f, 2f)] public float textScale = 1f;

    private float fps;
    private float nextRefresh;
    private readonly GUIContent tagContent = new GUIContent("");
    private readonly GUIContent fullContent = new GUIContent("");
    private readonly StringBuilder sb = new StringBuilder(1024);
    private GUIStyle style;
    private int styleSize;
    private InputDevice leftHand;
    private bool clickWasDown;

    void Start()
    {
        if (gvs == null) gvs = GetComponent<GVSController>();
        if (gvs == null) gvs = FindObjectOfType<GVSController>();
        if (gvs == null) Debug.LogWarning("[GVS Overlay] No GVSController found; nothing to show.");
    }

    void Update()
    {
        float dt = Time.unscaledDeltaTime;
        if (dt > 0f) fps = fps <= 0f ? 1f / dt : Mathf.Lerp(fps, 1f / dt, 0.1f); // smoothed so it is readable

        if (TogglePressed()) mode = (Mode)(((int)mode + 1) % 3);

        if (gvs != null && mode != Mode.Hidden && Time.unscaledTime >= nextRefresh)
        {
            nextRefresh = Time.unscaledTime + 0.1f; // 10 Hz text refresh
            BuildText();
        }
    }

    private bool TogglePressed()
    {
        bool pressed = false;
#if ENABLE_LEGACY_INPUT_MANAGER
        if (Input.GetKeyDown(toggleKey) || Input.GetKeyDown(KeyCode.BackQuote)) pressed = true;
#endif
        if (toggleWithLeftStickClick)
        {
            if (!leftHand.isValid) leftHand = InputDevices.GetDeviceAtXRNode(XRNode.LeftHand);
            bool down = leftHand.isValid && leftHand.TryGetFeatureValue(CommonUsages.primary2DAxisClick, out bool c) && c;
            if (down && !clickWasDown) pressed = true;
            clickWasDown = down;
        }
        return pressed;
    }

    private void BuildText()
    {
        bool live = gvs.isBleReady;
        string colour = live ? "#66ff66" : (gvs.bleStatus.StartsWith("STOPPED") ? "#ff6666" : "#ffcc44");
        int sent = gvs.currentOutputDirection == 1 ? gvs.currentOutputAmplitude : -gvs.currentOutputAmplitude;

        // ---- Tag (one line) ----
        tagContent.text = "GVS <color=" + colour + ">" + (live ? "LINK" : "NO LINK") + "</color>  " +
                          gvs.measuredSendRateHz.ToString("F0") + " Hz  |  " + Signed(sent) + " µA  |  " +
                          fps.ToString("F0") + " fps   <color=#888888>[" + toggleKey + "]</color>";

        // ---- Expanded ----
        sb.Length = 0;
        sb.Append(tagContent.text).Append('\n');

        sb.Append("\n<b>CONNECTION</b>\n");
        sb.Append("  status: <color=").Append(colour).Append('>').Append(gvs.bleStatus).Append("</color>\n");
        sb.Append("  sessions: ").Append(gvs.sessionsStarted)
          .Append("  (reconnects: ").Append(Mathf.Max(0, gvs.sessionsStarted - 1)).Append(")   attempts: ").Append(gvs.connectAttempts)
          .Append("   failed writes in a row: ").Append(gvs.consecutiveWriteFailures).Append('\n');
        float age = gvs.SecondsSinceLastNotification;
        sb.Append("  last data from ESP32: ").Append(age < 0f ? "never" : age.ToString("F2") + " s ago")
          .Append("   notifications: ").Append(gvs.notificationsReceived).Append('\n');
        if (gvs.badSizePackets > 0)
            sb.Append("  <color=#ff6666>ignored ").Append(gvs.badSizePackets).Append(" packets of ").Append(gvs.lastReceivedLength)
              .Append(" bytes (expected 10): firmware struct not packed?</color>\n");

        sb.Append("\n<b>RECEIVED  (ESP32 -> Unity)</b>\n");
        GVSController.GVSPacket p = gvs.lastReceivedPacket;
        if (!gvs.hasReceivedPacket)
            sb.Append("  nothing yet\n");
        else if (p.command == GVSController.CMD_STOP)
            sb.Append("  <color=#ff6666>STOP received (e-stop or sleep button)</color>\n");
        else
            sb.Append("  direction ").Append(p.direction).Append("   measured ").Append(Signed(p.amplitude)).Append(" µA")
              .Append("   intensity dial ").Append(p.frequency).Append(" %")
              .Append("   (expect ~").Append(Mathf.RoundToInt(gvs.currentOutputAmplitude * p.frequency / 100f)).Append(" µA)\n");

        sb.Append("\n<b>SENT  (Unity -> ESP32)</b>\n");
        sb.Append("  target before ramp: ").Append(Signed(gvs.targetAmplitudeSigned)).Append(" µA")
          .Append("   ->   packet: DATA dir ").Append(gvs.currentOutputDirection).Append(", ").Append(gvs.currentOutputAmplitude).Append(" µA\n");
        sb.Append("  limits: cap ").Append(gvs.maxAmplitudeMicroAmps).Append(" µA, ramp ").Append(gvs.slewRateMicroAmpsPerSec.ToString("F0"))
          .Append(" µA/s, max ").Append(gvs.maxStepPerPacketMicroAmps.ToString("F0")).Append(" µA per packet\n");

        sb.Append("\n<b>MOTION MATH</b>\n");
        if (gvs.manualMode && gvs.manualInputIsCurrent)
        {
            sb.Append("  manual, direct current: input ").Append(gvs.manualInput.ToString("+0.000;-0.000"))
              .Append(" x cap = target (motion math bypassed)\n");
        }
        else
        {
            if (gvs.manualMode)
                sb.Append("  manual acceleration: input ").Append(gvs.manualInput.ToString("+0.00;-0.00")).Append(" x ")
                  .Append(gvs.maxExpectedAccel.ToString("F1")).Append(" m/s²\n");
            else
            {
                Vector3 a = gvs.worldAccel;
                sb.Append("  sampling: ").Append(gvs.ActiveSamplingMode).Append("   rejected spikes: ").Append(gvs.rejectedSpikes).Append('\n');
                sb.Append("  a_world = ").Append(V(a)).Append(" m/s²   |a| = ").Append(a.magnitude.ToString("F2")).Append('\n');
                if (gvs.headTransform != null)
                    sb.Append("  head right = ").Append(V(gvs.headTransform.right)).Append('\n');
                sb.Append("  a_lat = a_world · head right = ").Append(gvs.rawLateralAccel.ToString("+0.00;-0.00")).Append(" m/s²\n");
            }
            sb.Append("  smoothed a_lat: ").Append(gvs.smoothedLateralAccel.ToString("+0.00;-0.00"))
              .Append(" m/s²   deadzone ").Append(gvs.accelDeadzone.ToString("F1"))
              .Append(", full scale at ").Append(gvs.maxExpectedAccel.ToString("F1")).Append(" m/s²\n");
        }
        if (gvs.headTransform != null && gvs.motionSource != null && gvs.headTransform != gvs.motionSource)
        {
            Vector3 hf = Vector3.ProjectOnPlane(gvs.headTransform.forward, gvs.motionSource.up);
            Vector3 rf = Vector3.ProjectOnPlane(gvs.motionSource.forward, gvs.motionSource.up);
            float yaw = Vector3.SignedAngle(rf, hf, gvs.motionSource.up);
            float share = Vector3.Dot(gvs.motionSource.right, gvs.headTransform.right);
            sb.Append("  head yaw vs rig: ").Append(yaw.ToString("+0;-0")).Append("°   rig-sideways share felt: ")
              .Append(share.ToString("F2")).Append(" (= rig right · head right)\n");
        }

        fullContent.text = sb.ToString().TrimEnd('\n');
    }

    private static string Signed(int v) { return v > 0 ? "+" + v : v.ToString(); }
    private static string V(Vector3 v) { return "(" + v.x.ToString("F2") + ", " + v.y.ToString("F2") + ", " + v.z.ToString("F2") + ")"; }

    void OnGUI()
    {
        if (mode == Mode.Hidden || gvs == null) return;

        int size = Mathf.RoundToInt(Mathf.Max(11f, Screen.height / 70f) * textScale);
        if (style == null || styleSize != size)
        {
            style = new GUIStyle(GUI.skin.label) { fontSize = size, richText = true, wordWrap = false };
            style.normal.textColor = Color.white;
            styleSize = size;
        }

        GUIContent content = mode == Mode.Tag ? tagContent : fullContent;
        Vector2 sz = style.CalcSize(content);
        Rect box = new Rect(8f, 8f, sz.x + 12f, sz.y + 8f);

        Color old = GUI.color;
        GUI.color = new Color(0f, 0f, 0f, 0.6f);
        GUI.DrawTexture(box, Texture2D.whiteTexture);
        GUI.color = old;
        GUI.Label(new Rect(box.x + 6f, box.y + 4f, sz.x, sz.y), content, style);
    }
}
