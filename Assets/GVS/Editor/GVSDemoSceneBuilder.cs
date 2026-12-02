using System.Collections.Generic;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;
using UnityEngine.UI;

/// <summary>
/// Editor-only. Menu "GVS > Build Joystick Demo Scene" creates Assets/Scenes/GVSJoystickDemo.unity:
///   Main Camera (tracked by XR automatically), Directional Light,
///   "GVS" object with GVSController + GVSJoystickRampDemo + GVSDebugOverlay,
///   "GVS Panel": a world-space canvas with two sliders (commanded and measured current) and text,
///   already wired into GVSJoystickRampDemo. Edit the result freely afterwards.
/// </summary>
public static class GVSDemoSceneBuilder
{
    private const string ScenePath = "Assets/Scenes/GVSJoystickDemo.unity";
    private static Font font;

    [MenuItem("GVS/Build Joystick Demo Scene")]
    public static void Build()
    {
        if (System.IO.File.Exists(ScenePath) &&
            !EditorUtility.DisplayDialog("GVS", ScenePath + " already exists. Replace it?", "Replace", "Cancel"))
            return;
        if (!EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo()) return;

        Scene scene = EditorSceneManager.NewScene(NewSceneSetup.DefaultGameObjects, NewSceneMode.Single);
        font = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");

        // ---- Camera: XR drives its pose automatically. Do not add a Tracked Pose Driver without bindings.
        Camera cam = Object.FindObjectOfType<Camera>();
        cam.transform.position = new Vector3(0f, 1.4f, 0f); // only used when no headset is running
        cam.nearClipPlane = 0.05f;
        cam.clearFlags = CameraClearFlags.SolidColor;
        cam.backgroundColor = new Color(0.05f, 0.06f, 0.08f);

        // ---- GVS object
        GameObject gvsGo = new GameObject("GVS");
        GVSController gvs = gvsGo.AddComponent<GVSController>();
        gvs.manualMode = true;
        gvs.manualInputIsCurrent = true;
        GVSJoystickRampDemo demo = gvsGo.AddComponent<GVSJoystickRampDemo>();
        demo.reverseDirection = true; // our electrodes are mounted swapped (see README section 3)
        gvsGo.AddComponent<GVSDebugOverlay>(); // stats tag on the PC monitor (F1)

        // ---- Panel: 1000 x 640 canvas units at 1 mm each = 1.0 m x 0.64 m
        GameObject canvasGo = new GameObject("GVS Panel", typeof(RectTransform), typeof(Canvas), typeof(CanvasScaler));
        Canvas canvas = canvasGo.GetComponent<Canvas>();
        canvas.renderMode = RenderMode.WorldSpace;
        canvas.worldCamera = cam;
        canvasGo.GetComponent<CanvasScaler>().dynamicPixelsPerUnit = 3f; // sharper text up close
        RectTransform root = (RectTransform)canvasGo.transform;
        root.sizeDelta = new Vector2(1000f, 640f);
        root.localScale = Vector3.one * 0.001f;
        root.position = new Vector3(0f, 1.25f, 1.3f);
        Image bg = canvasGo.AddComponent<Image>();
        bg.color = new Color(0.08f, 0.09f, 0.12f, 0.92f);
        bg.raycastTarget = false;

        Transform p = canvasGo.transform;
        MakeText(p, "Title", "GVS LIVE CONTROL", 46, 270f, 70f, TextAnchor.MiddleCenter).fontStyle = FontStyle.Bold;
        demo.statusText = MakeText(p, "BLE Status", "BLE: Starting", 28, 210f, 44f, TextAnchor.MiddleCenter);

        demo.commandedText = MakeText(p, "Commanded Label", "Commanded: 0 µA", 32, 145f, 50f, TextAnchor.MiddleLeft);
        demo.commandedSlider = MakeSlider(p, "Commanded Slider", 95f, new Color(1f, 0.6f, 0.15f));
        MakeText(p, "Scale Left", "< stick left", 22, 55f, 30f, TextAnchor.MiddleLeft);
        MakeText(p, "Scale Zero", "0", 22, 55f, 30f, TextAnchor.MiddleCenter);
        MakeText(p, "Scale Right", "stick right >", 22, 55f, 30f, TextAnchor.MiddleRight);

        demo.measuredText = MakeText(p, "Measured Label", "Measured by ESP32: nothing received yet", 30, -10f, 50f, TextAnchor.MiddleLeft);
        demo.measuredSlider = MakeSlider(p, "Measured Slider", -60f, new Color(0.3f, 0.8f, 1f));

        demo.infoText = MakeText(p, "Info", "", 24, -205f, 190f, TextAnchor.UpperLeft);
        demo.panel = canvasGo.transform;

        // ---- Save and add to Build Settings
        System.IO.Directory.CreateDirectory("Assets/Scenes");
        EditorSceneManager.SaveScene(scene, ScenePath);
        var scenes = new List<EditorBuildSettingsScene>(EditorBuildSettings.scenes);
        if (!scenes.Exists(s => s.path == ScenePath))
        {
            scenes.Insert(0, new EditorBuildSettingsScene(ScenePath, true));
            EditorBuildSettings.scenes = scenes.ToArray();
        }

        Selection.activeGameObject = gvsGo;
        Debug.Log("[GVS] Built " + ScenePath + ". Press Play.");
    }

    private static Text MakeText(Transform parent, string name, string text, int size, float y, float height, TextAnchor anchor)
    {
        GameObject go = new GameObject(name, typeof(RectTransform), typeof(Text));
        go.transform.SetParent(parent, false);
        RectTransform rt = (RectTransform)go.transform;
        rt.anchoredPosition = new Vector2(0f, y);
        rt.sizeDelta = new Vector2(900f, height);
        Text t = go.GetComponent<Text>();
        t.font = font;
        t.fontSize = size;
        t.text = text;
        t.alignment = anchor;
        t.color = Color.white;
        t.horizontalOverflow = HorizontalWrapMode.Wrap;
        t.verticalOverflow = VerticalWrapMode.Overflow;
        t.raycastTarget = false;
        return t;
    }

    // Display-only slider for a signed value: no fill bar (it would always grow from the left end),
    // just a coloured handle and a mark at zero.
    private static Slider MakeSlider(Transform parent, string name, float y, Color handleColor)
    {
        DefaultControls.Resources res = new DefaultControls.Resources
        {
            standard = AssetDatabase.GetBuiltinExtraResource<Sprite>("UI/Skin/UISprite.psd"),
            background = AssetDatabase.GetBuiltinExtraResource<Sprite>("UI/Skin/Background.psd"),
            knob = AssetDatabase.GetBuiltinExtraResource<Sprite>("UI/Skin/Knob.psd")
        };
        GameObject go = DefaultControls.CreateSlider(res);
        go.name = name;
        go.transform.SetParent(parent, false);
        RectTransform rt = (RectTransform)go.transform;
        rt.anchoredPosition = new Vector2(0f, y);
        rt.sizeDelta = new Vector2(860f, 36f);

        Slider s = go.GetComponent<Slider>();
        s.interactable = false;
        s.transition = Selectable.Transition.None; // keep the handle colour when not interactable
        s.minValue = -GVSController.HardMaxAmplitudeMicroAmps;
        s.maxValue = GVSController.HardMaxAmplitudeMicroAmps;
        s.value = 0f;

        Transform fillArea = go.transform.Find("Fill Area");
        if (fillArea != null) fillArea.gameObject.SetActive(false);
        s.fillRect = null;

        // Round handle as tall as the bar; slide area inset by half a handle so the ends line up.
        ((RectTransform)go.transform.Find("Handle Slide Area")).sizeDelta = new Vector2(-36f, 0f);
        s.handleRect.sizeDelta = new Vector2(36f, 0f);
        s.handleRect.GetComponent<Image>().color = handleColor;

        GameObject zero = new GameObject("Zero Mark", typeof(RectTransform), typeof(Image));
        zero.transform.SetParent(go.transform, false);
        zero.transform.SetSiblingIndex(go.transform.Find("Handle Slide Area").GetSiblingIndex()); // behind the handle
        ((RectTransform)zero.transform).sizeDelta = new Vector2(4f, 56f);
        Image zi = zero.GetComponent<Image>();
        zi.color = new Color(1f, 1f, 1f, 0.8f);
        zi.raycastTarget = false;
        return s;
    }
}
