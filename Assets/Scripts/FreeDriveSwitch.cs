using UnityEngine;
using UnityEngine.SceneManagement;
using UnityEngine.XR;

/// <summary>
/// Loads another scene when B on the right controller is held for a moment, or F is pressed.
/// Race.unity uses it to go to FreeDrive.unity, and FreeDrive.unity uses it to go back.
/// The target scene must be listed in File > Build Settings.
/// Switching scenes destroys the GVSController (it sends STOP and disconnects); the
/// GVSController in the new scene reconnects on its own within a few seconds.
/// </summary>
public class FreeDriveSwitch : MonoBehaviour
{
    [Tooltip("Scene to load, by name (must be in Build Settings).")]
    public string targetScene = "FreeDrive";
    [Tooltip("Seconds B must be held, so brushing the button doesn't switch scenes.")]
    [Range(0.2f, 3f)] public float holdSeconds = 1f;
    public KeyCode keyboardKey = KeyCode.F;

    private float heldFor;
    private bool waitForRelease = true; // B may still be held from the switch that loaded this scene
    private bool loading;

    void Update()
    {
        if (loading) return;

        InputDevice right = InputDevices.GetDeviceAtXRNode(XRNode.RightHand);
        bool bDown = right.isValid && right.TryGetFeatureValue(CommonUsages.secondaryButton, out bool b) && b;

        if (!bDown) { waitForRelease = false; heldFor = 0f; }
        else if (!waitForRelease) heldFor += Time.unscaledDeltaTime;

        if (heldFor >= holdSeconds || Input.GetKeyDown(keyboardKey))
        {
            if (!Application.CanStreamedLevelBeLoaded(targetScene))
            {
                Debug.LogError("[FreeDrive] Scene '" + targetScene + "' is not in File > Build Settings.");
                heldFor = 0f;
                waitForRelease = true;
                return;
            }
            loading = true;
            Debug.Log("[FreeDrive] Loading " + targetScene);
            SceneManager.LoadScene(targetScene);
        }
    }
}
