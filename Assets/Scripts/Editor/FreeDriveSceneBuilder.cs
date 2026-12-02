using System.Linq;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;

/// <summary>
/// Menu: GVS -> Build Free Drive Scene
///
/// Builds Assets/Scenes/FreeDrive.unity: a copy of Race.unity with the track, the AI cars and the
/// checkpoints removed, and a large flat grid to drive on instead. Kept: the player car (with
/// GVSController and the overlay), the race managers the car scripts need, the start lights
/// (the 4 s countdown still runs), lighting and audio.
/// Also adds a FreeDriveSwitch to both scenes (Race -> FreeDrive, FreeDrive -> Race) and adds
/// FreeDrive to Build Settings so it can be loaded.
/// FreeDrive is a copy: after changing the car or GVS settings in Race.unity, run this again.
/// </summary>
public static class FreeDriveSceneBuilder
{
    const string RacePath = "Assets/Scenes/Race.unity";
    const string FreePath = "Assets/Scenes/FreeDrive.unity";
    const string AssetFolder = "Assets/Scenes/FreeDrive";
    const float GroundSizeMetres = 4000f; // 2 km in every direction from the start
    const float GridCellMetres = 5f;

    // Children of FinalTrack that stay: the start lights (StartingManager changes their material).
    static readonly string[] KeepFromTrack = { "Traffic Light", "LightFrame" };

    [MenuItem("GVS/Build Free Drive Scene")]
    static void Build()
    {
        if (!EditorSceneManager.SaveCurrentModifiedScenesIfUserWantsTo()) return;
        if (AssetDatabase.LoadAssetAtPath<SceneAsset>(FreePath) != null &&
            !EditorUtility.DisplayDialog("Free Drive", FreePath + " already exists. Rebuild it from Race.unity? " +
                                         "Changes made directly in FreeDrive.unity will be lost.", "Rebuild", "Cancel"))
            return;

        // 1. Race: hold B (or press F) to go to Free Drive.
        Scene race = EditorSceneManager.OpenScene(RacePath, OpenSceneMode.Single);
        SetSwitch(race, "FreeDrive");
        EditorSceneManager.SaveScene(race);

        // 2. Copy the race scene and open the copy.
        AssetDatabase.DeleteAsset(FreePath);
        if (!AssetDatabase.CopyAsset(RacePath, FreePath)) { Debug.LogError("[FreeDrive] Could not copy " + RacePath); return; }
        Scene free = EditorSceneManager.OpenScene(FreePath, OpenSceneMode.Single);

        GVSController gvs = Object.FindObjectOfType<GVSController>();
        GameObject player = gvs != null ? gvs.gameObject : GameObject.Find("PlayerCar");
        if (player == null) { Debug.LogError("[FreeDrive] Player car not found."); return; }

        // 3. Measure the road height under the car before the track is removed.
        Vector3 carPos = player.transform.position;
        bool onRoad = FindRoadUnder(player, out RaycastHit road);
        float groundY = onRoad ? road.point.y : LowestWheelBottom(player, carPos.y - 1.5f);
        // Read these now: once the track is deleted, road.collider is null.
        int roadLayer = onRoad ? road.collider.gameObject.layer : 0;
        PhysicMaterial roadMaterial = onRoad ? road.collider.sharedMaterial : null;

        // 4. Remove the track (keeping the start lights), the AI cars and the checkpoints.
        GameObject[] roots = free.GetRootGameObjects();
        GameObject track = roots.FirstOrDefault(g => g.name == "FinalTrack");
        if (track != null)
        {
            foreach (string keep in KeepFromTrack)
            {
                Transform t = track.transform.Find(keep);
                if (t == null) continue;
                t.SetParent(null, true);
                foreach (Collider c in t.GetComponentsInChildren<Collider>(true)) Object.DestroyImmediate(c); // nothing to crash into
            }
        }
        int removed = 0;
        foreach (GameObject root in roots)
        {
            if (root == null || root == player) continue;
            bool aiCar = root.GetComponent<CarData>() != null;
            if (aiCar || root.name == "FinalTrack" || root.name == "Checkpoints") { Object.DestroyImmediate(root); removed++; }
        }

        // 5. Ground: a flat plane with a 5 m grid (the lines let the eye see speed and sideways motion).
        GameObject ground = GameObject.CreatePrimitive(PrimitiveType.Plane); // 10 m x 10 m, top surface at its position
        ground.name = "FreeDriveGround";
        ground.transform.position = new Vector3(carPos.x, groundY, carPos.z);
        ground.transform.localScale = new Vector3(GroundSizeMetres / 10f, 1f, GroundSizeMetres / 10f);
        ground.GetComponent<MeshRenderer>().sharedMaterial = GridMaterial();
        if (onRoad)
        {
            // Same layer and physics material as the road, so the car treats it the same way.
            ground.layer = roadLayer;
            ground.GetComponent<Collider>().sharedMaterial = roadMaterial;
        }

        // 6. Free Drive: hold B (or press F) to go back to the race.
        SetSwitch(free, "Race");
        EditorSceneManager.MarkSceneDirty(free);
        EditorSceneManager.SaveScene(free);

        // 7. A scene can only be loaded by name if it is in Build Settings. Added last, so the
        //    menu -> tutorial -> race order (buildIndex + 1) is unchanged.
        var scenes = EditorBuildSettings.scenes.ToList();
        if (!scenes.Any(s => s.path == FreePath))
        {
            scenes.Add(new EditorBuildSettingsScene(FreePath, true));
            EditorBuildSettings.scenes = scenes.ToArray();
        }

        Selection.activeGameObject = ground;
        Debug.Log("[FreeDrive] Built " + FreePath + ": removed " + removed + " root objects (track, AI cars, checkpoints). Ground at y = " +
                  groundY.ToString("F3") + (onRoad ? " (road height under the car)." : " (estimated from the wheels: check the car is not sunk into the plane)."));
    }

    // Highest non-trigger collider under the car that is not part of the car.
    static bool FindRoadUnder(GameObject player, out RaycastHit road)
    {
        Physics.SyncTransforms();
        road = default;
        bool found = false;
        Vector3 from = player.transform.position + Vector3.up * 2f;
        foreach (RaycastHit h in Physics.RaycastAll(from, Vector3.down, 20f, ~0, QueryTriggerInteraction.Ignore))
        {
            if (h.collider.transform.IsChildOf(player.transform)) continue;
            if (!found || h.point.y > road.point.y) { road = h; found = true; }
        }
        return found;
    }

    // Fallback: bottom of the lowest wheel with the suspension fully extended.
    static float LowestWheelBottom(GameObject player, float fallback)
    {
        float y = float.PositiveInfinity;
        foreach (WheelCollider w in player.GetComponentsInChildren<WheelCollider>(true))
            y = Mathf.Min(y, w.transform.TransformPoint(w.center).y - w.suspensionDistance - w.radius * w.transform.lossyScale.y);
        return float.IsInfinity(y) ? fallback : y;
    }

    static void SetSwitch(Scene scene, string target)
    {
        FreeDriveSwitch sw = null;
        foreach (GameObject root in scene.GetRootGameObjects())
            if ((sw = root.GetComponentInChildren<FreeDriveSwitch>(true)) != null) break;
        if (sw == null)
        {
            GameObject go = new GameObject("FreeDriveSwitch");
            SceneManager.MoveGameObjectToScene(go, scene);
            sw = go.AddComponent<FreeDriveSwitch>();
        }
        sw.targetScene = target;
        EditorUtility.SetDirty(sw);
        EditorSceneManager.MarkSceneDirty(scene);
    }

    // Grey ground with light lines every GridCellMetres.
    static Material GridMaterial()
    {
        if (!AssetDatabase.IsValidFolder(AssetFolder)) AssetDatabase.CreateFolder("Assets/Scenes", "FreeDrive");
        string texPath = AssetFolder + "/FreeDriveGrid.asset";
        string matPath = AssetFolder + "/FreeDriveGrid.mat";

        // One cell: grey fill with a light line along two edges; tiled, the lines form a grid.
        const int N = 256, Line = 6;
        Texture2D tex = new Texture2D(N, N, TextureFormat.RGBA32, true)
            { name = "FreeDriveGrid", wrapMode = TextureWrapMode.Repeat, filterMode = FilterMode.Trilinear, anisoLevel = 9 };
        Color fill = new Color(0.30f, 0.32f, 0.34f), line = new Color(0.85f, 0.85f, 0.85f);
        Color[] px = new Color[N * N];
        for (int y = 0; y < N; y++)
            for (int x = 0; x < N; x++)
                px[y * N + x] = (x < Line || y < Line) ? line : fill;
        tex.SetPixels(px);
        tex.Apply(true);
        AssetDatabase.DeleteAsset(texPath);
        AssetDatabase.CreateAsset(tex, texPath);

        Material mat = new Material(Shader.Find("Standard")) { name = "FreeDriveGrid", mainTexture = tex };
        mat.mainTextureScale = Vector2.one * (GroundSizeMetres / GridCellMetres);
        mat.SetFloat("_Glossiness", 0.1f);
        AssetDatabase.DeleteAsset(matPath);
        AssetDatabase.CreateAsset(mat, matPath);
        return mat;
    }
}
