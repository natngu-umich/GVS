using System.Text;
using UnityEngine;
using UnityEngine.XR;

/// <summary>
/// Small stats overlay in the top-left of the PC monitor (Game view), like an FPS counter.
/// It is drawn with IMGUI, so it is NOT visible inside the headset.
///   F1, ` (backquote) or a click on the LEFT thumbstick cycles:  tag -> expanded -> hidden -> tag
///   F2 shows / hides a graph of sent vs measured current over time.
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

    [Header("Current graph")]
    [Tooltip("Graph of sent vs measured current over time, under the text (F2 toggles it).")]
    public bool showGraph = false;
    public KeyCode graphKey = KeyCode.F2;
    [Tooltip("Seconds of history across the graph.")]
    [Range(2f, 60f)] public float graphSeconds = 10f;
    [Tooltip("Flip the measured trace, if the current sensor reads the opposite sign to the direction sent.")]
    public bool invertMeasured = false;

    private float fps;
    private float nextRefresh;
    private readonly GUIContent tagContent = new GUIContent("");
    private readonly GUIContent fullContent = new GUIContent("");
    private readonly StringBuilder sb = new StringBuilder(1024);
    private GUIStyle style;
    private int styleSize;
    private InputDevice leftHand;
    private bool clickWasDown;

    // Graph: one sample per pixel column, in a ring buffer. NaN = no data (gap in the line).
    private const int GraphW = 400, GraphH = 280;
    // Fixed vertical scale: -3.5 mA .. +3.5 mA, so going over the 3 mA limit is visible.
    private const float GraphRangeUa = 3500f, GridStepUa = 500f, LimitUa = 3000f;
    private static readonly Color GridLabelColour = new Color(0.85f, 0.85f, 0.85f);
    private static readonly Color LimitColour = new Color(1f, 0.35f, 0.35f);
    private static readonly string[] gridLabels = BuildGridLabels();
    private GUIStyle labelStyle;
    private readonly float[] gSent = new float[GraphW];
    private readonly float[] gExpected = new float[GraphW];
    private readonly float[] gMeasured = new float[GraphW];
    private int gHead, gCount;
    private float sampleAccum, nextGraphDraw;
    private Texture2D graphTex;
    private Color32[] pixels;
    private readonly GUIContent legend = new GUIContent("");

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
#if ENABLE_LEGACY_INPUT_MANAGER
        if (Input.GetKeyDown(graphKey)) showGraph = !showGraph;
#endif
        if (gvs == null) return;

        SampleGraph(Time.unscaledDeltaTime); // keeps recording while hidden, so history is there when shown
        if (showGraph && Time.unscaledTime >= nextGraphDraw)
        {
            nextGraphDraw = Time.unscaledTime + 0.05f; // redraw at 20 Hz
            DrawGraph();
        }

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
        GVSController.GVSPacket p = gvs.lastReceivedPacket;
        string battery = gvs.hasReceivedPacket && p.command == GVSController.CMD_DATA ? RoundTo5(p.battery) + " %" : "--";

        // ---- Tag (one line) ----
        tagContent.text = "GVS <color=" + colour + ">" + (live ? "LINK" : "NO LINK") + "</color>  " +
                          gvs.measuredSendRateHz.ToString("F0") + " Hz  |  " + Signed(sent) + " µA  |  " +
                          fps.ToString("F0") + " fps  |  battery " + battery + "   <color=#888888>[" + toggleKey + "]</color>";

        // ---- Expanded ----
        sb.Length = 0;
        sb.Append(tagContent.text).Append('\n');

        sb.Append("\n<b>CONNECTION</b>\n");
        sb.Append("  status: <color=").Append(colour).Append('>').Append(gvs.bleStatus).Append("</color>\n");
        sb.Append("  sessions: ").Append(gvs.sessionsStarted)
          .Append("  (reconnects: ").Append(Mathf.Max(0, gvs.sessionsStarted - 1)).Append(")   attempts: ").Append(gvs.connectAttempts)
          .Append('\n');
        float age = gvs.SecondsSinceLastNotification;
        sb.Append("  last data from ESP32: ").Append(age < 0f ? "never" : age.ToString("F2") + " s ago")
          .Append("   notifications: ").Append(gvs.notificationsReceived).Append('\n');
        if (gvs.badSizePackets > 0)
            sb.Append("  <color=#ff6666>ignored ").Append(gvs.badSizePackets).Append(" packets of ").Append(gvs.lastReceivedLength)
              .Append(" bytes (expected ").Append(GVSController.GVSPacket.Size).Append("): 10 = firmware has no battery byte, 16 = struct not packed</color>\n");

        sb.Append("\n<b>RECEIVED  (ESP32 -> Unity)</b>\n");
        if (!gvs.hasReceivedPacket)
            sb.Append("  nothing yet\n");
        else if (p.command == GVSController.CMD_STOP)
            sb.Append("  <color=#ff6666>STOP received (e-stop or sleep button)</color>\n");
        else
            sb.Append("  direction ").Append(p.direction).Append("   measured ").Append(Signed(p.amplitude)).Append(" µA")
              .Append("   intensity dial ").Append(p.frequency).Append(" %")
              .Append("   (expect ~").Append(Mathf.RoundToInt(gvs.currentOutputAmplitude * p.frequency / 100f)).Append(" µA)")
              .Append("   battery ").Append(RoundTo5(p.battery)).Append(" %\n");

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
    // Battery shown to the nearest 5 % (52 -> 50, 53 -> 55); the Inspector and Console keep the exact value.
    private static int RoundTo5(int percent) { return Mathf.RoundToInt(percent / 5f) * 5; }
    private static string V(Vector3 v) { return "(" + v.x.ToString("F2") + ", " + v.y.ToString("F2") + ", " + v.z.ToString("F2") + ")"; }

    // ---------------- Graph ----------------

    private void SampleGraph(float dt)
    {
        float interval = graphSeconds / GraphW;
        sampleAccum += dt;
        int added = 0;
        while (sampleAccum >= interval && added < GraphW)
        {
            sampleAccum -= interval;
            added++;

            // Sent = what is in the packet right now (+ = direction 1).
            float sent = gvs.currentOutputDirection == 1 ? gvs.currentOutputAmplitude : -gvs.currentOutputAmplitude;
            float measured = float.NaN, expected = float.NaN;
            GVSController.GVSPacket p = gvs.lastReceivedPacket;
            float age = gvs.SecondsSinceLastNotification;
            if (gvs.hasReceivedPacket && p.command == GVSController.CMD_DATA && age >= 0f && age < 0.5f)
            {
                measured = invertMeasured ? -p.amplitude : p.amplitude;
                expected = sent * p.frequency / 100f; // the firmware scales by the intensity dial
            }

            gSent[gHead] = sent;
            gExpected[gHead] = expected;
            gMeasured[gHead] = measured;
            gHead = (gHead + 1) % GraphW;
            if (gCount < GraphW) gCount++;
        }
        if (added >= GraphW) sampleAccum = 0f; // long hitch: don't try to catch up
    }

    private void DrawGraph()
    {
        if (graphTex == null)
        {
            graphTex = new Texture2D(GraphW, GraphH, TextureFormat.RGBA32, false)
                { filterMode = FilterMode.Point, wrapMode = TextureWrapMode.Clamp };
            pixels = new Color32[GraphW * GraphH];
        }

        float range = GraphRangeUa;
        Color32 bg = new Color32(0, 0, 0, 160);
        for (int i = 0; i < pixels.Length; i++) pixels[i] = bg;

        // Grid every 0.5 mA: brightest at 0, brighter every 1 mA, red at the +-3 mA limit.
        for (int i = 0; i < gridLabels.Length; i++)
        {
            float ua = -GraphRangeUa + i * GridStepUa;
            Color32 c;
            if (Mathf.Abs(Mathf.Abs(ua) - LimitUa) < 1f) c = new Color32(255, 70, 70, 200);
            else if (Mathf.Abs(ua) < 1f) c = new Color32(255, 255, 255, 150);
            else if (Mathf.Abs(ua % 1000f) < 1f) c = new Color32(255, 255, 255, 60);
            else c = new Color32(255, 255, 255, 30);
            HLine(Y(ua, range), c);
        }

        DrawSeries(gExpected, new Color32(255, 220, 80, 255), range);
        DrawSeries(gSent, new Color32(255, 140, 40, 255), range);
        DrawSeries(gMeasured, new Color32(80, 210, 255, 255), range);

        graphTex.SetPixels32(pixels);
        graphTex.Apply(false);

        legend.text = "<color=#ff8c28>sent</color>   <color=#ffdc50>sent × dial (expected)</color>   <color=#50d2ff>measured</color>" +
                      "      ±3.5 mA, lines every 0.5 mA, <color=#ff5a5a>red = ±3.0 mA limit</color>, last " + graphSeconds.ToString("F0") +
                      " s   <color=#888888>[" + graphKey + "]</color>";
    }

    // "-3.5 mA" ... "0.0 mA" ... "+3.5 mA", one per grid line, bottom to top.
    private static string[] BuildGridLabels()
    {
        int n = Mathf.RoundToInt(2f * GraphRangeUa / GridStepUa) + 1;
        string[] labels = new string[n];
        for (int i = 0; i < n; i++)
            labels[i] = ((-GraphRangeUa + i * GridStepUa) / 1000f).ToString("+0.0;-0.0;0.0") + " mA";
        return labels;
    }

    // Value (uA) -> pixel row; row 0 is the bottom of the texture.
    private static int Y(float v, float range)
    {
        return Mathf.Clamp(Mathf.RoundToInt((v / range * 0.5f + 0.5f) * (GraphH - 1)), 0, GraphH - 1);
    }

    private void HLine(int y, Color32 c)
    {
        float a = c.a / 255f;
        int row = y * GraphW;
        for (int x = 0; x < GraphW; x++)
        {
            Color32 d = pixels[row + x];
            pixels[row + x] = new Color32((byte)(c.r * a + d.r * (1f - a)), (byte)(c.g * a + d.g * (1f - a)),
                                          (byte)(c.b * a + d.b * (1f - a)), (byte)Mathf.Max(d.a, c.a));
        }
    }

    // Oldest sample at the left, newest at the right edge; vertical fill joins neighbours into a line.
    private void DrawSeries(float[] values, Color32 c, float range)
    {
        int prevY = -1;
        for (int k = 0; k < gCount; k++)
        {
            float v = values[(gHead - gCount + k + GraphW) % GraphW];
            if (float.IsNaN(v)) { prevY = -1; continue; }

            int x = GraphW - gCount + k;
            int y = Y(v, range);
            int y0 = prevY < 0 ? y : Mathf.Min(prevY, y);
            int y1 = prevY < 0 ? y : Mathf.Max(prevY, y);
            for (int yy = y0; yy <= Mathf.Min(y1 + 1, GraphH - 1); yy++) pixels[yy * GraphW + x] = c; // 2 px thick
            prevY = y;
        }
    }

    // ---------------- Drawing ----------------

    void OnGUI()
    {
        if (gvs == null) return;

        int size = Mathf.RoundToInt(Mathf.Max(11f, Screen.height / 70f) * textScale);
        if (style == null || styleSize != size)
        {
            style = new GUIStyle(GUI.skin.label) { fontSize = size, richText = true, wordWrap = false };
            style.normal.textColor = Color.white;
            styleSize = size;
        }

        Color old = GUI.color;
        float top = 8f;

        if (mode != Mode.Hidden)
        {
            GUIContent content = mode == Mode.Tag ? tagContent : fullContent;
            Vector2 sz = style.CalcSize(content);
            Rect box = new Rect(8f, top, sz.x + 12f, sz.y + 8f);
            GUI.color = new Color(0f, 0f, 0f, 0.6f);
            GUI.DrawTexture(box, Texture2D.whiteTexture);
            GUI.color = old;
            GUI.Label(new Rect(box.x + 6f, box.y + 4f, sz.x, sz.y), content, style);
            top = box.yMax + 6f;
        }

        if (showGraph && graphTex != null)
        {
            float scale = Mathf.Max(1f, Screen.height / 720f) * textScale;
            Vector2 lsz = style.CalcSize(legend);
            Rect lr = new Rect(8f, top, Mathf.Max(lsz.x + 12f, GraphW * scale), lsz.y + 4f);
            GUI.color = new Color(0f, 0f, 0f, 0.6f);
            GUI.DrawTexture(lr, Texture2D.whiteTexture);
            GUI.color = old;
            GUI.Label(new Rect(lr.x + 6f, lr.y + 2f, lsz.x, lsz.y), legend, style);
            Rect gr = new Rect(8f, lr.yMax, GraphW * scale, GraphH * scale);
            GUI.DrawTexture(gr, graphTex);
            DrawGridLabels(gr, scale);
        }
    }

    // mA value next to each grid line, in a dark column to the right of the graph.
    private void DrawGridLabels(Rect gr, float scale)
    {
        int labelSize = Mathf.Max(9, Mathf.RoundToInt(style.fontSize * 0.8f));
        if (labelStyle == null || labelStyle.fontSize != labelSize)
            labelStyle = new GUIStyle(GUI.skin.label) { fontSize = labelSize, alignment = TextAnchor.MiddleLeft, wordWrap = false };

        float w = labelStyle.CalcSize(new GUIContent("-3.5 mA")).x + 10f;
        float h = labelStyle.lineHeight + 2f;
        Color old = GUI.color;
        GUI.color = new Color(0f, 0f, 0f, 0.6f);
        GUI.DrawTexture(new Rect(gr.xMax, gr.y, w, gr.height), Texture2D.whiteTexture);
        GUI.color = old;

        for (int i = 0; i < gridLabels.Length; i++)
        {
            float ua = -GraphRangeUa + i * GridStepUa;
            float centreY = gr.yMax - (Y(ua, GraphRangeUa) + 0.5f) * scale; // texture row 0 is drawn at the bottom
            labelStyle.normal.textColor = Mathf.Abs(Mathf.Abs(ua) - LimitUa) < 1f ? LimitColour : GridLabelColour;
            GUI.Label(new Rect(gr.xMax + 5f, centreY - h * 0.5f, w, h), gridLabels[i], labelStyle);
        }
    }

    void OnDestroy()
    {
        if (graphTex != null) Destroy(graphTex);
    }
}
