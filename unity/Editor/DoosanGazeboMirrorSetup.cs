using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

/// <summary>Creates Assets/Scenes/Plant_GazeboMirror.unity from Plant_Inspection with Gazebo /odom mirroring enabled.</summary>
[InitializeOnLoad]
public static class DoosanGazeboMirrorSetup
{
    public const string SourceScene = "Assets/Scenes/Plant_Inspection.unity";
    public const string ScenePath = "Assets/Scenes/Plant_GazeboMirror.unity";
    const string CliRunning = "DoosanGazeboMirrorSetup.Cli";
    static double nextSnapshot;
    static string Logs => Path.Combine(Application.dataPath, "../Logs");
    static string StopFile => Path.Combine(Logs, "GazeboMirrorStop");

    static DoosanGazeboMirrorSetup() { if (SessionState.GetBool(CliRunning, false)) EditorApplication.update += CliTick; }

    /// <summary>CLI: Unity -projectPath &lt;project&gt; -executeMethod DoosanGazeboMirrorSetup.RunCli — opens the mirror scene, plays at
    /// 20 fps, writes Logs/GazeboMirrorRun.json every 2 s and exits when Logs/GazeboMirrorStop appears (0 if /odom was mirrored, else 2).</summary>
    public static void RunCli()
    {
        EditorSceneManager.OpenScene(ScenePath);
        File.Delete(StopFile);
        ConfigurePreview(GameObject.Find("Spot_Robot").GetComponent<UnityRosBridge>());
        QualitySettings.vSyncCount = 0; Application.targetFrameRate = 20;
        SessionState.SetBool(CliRunning, true);
        EditorApplication.update -= CliTick;
        EditorApplication.update += CliTick;
        EditorApplication.isPlaying = true;
    }

    static void CliTick()
    {
        var root = GameObject.Find("Spot_Robot");
        var bridge = root ? root.GetComponent<UnityRosBridge>() : null;
        if (EditorApplication.isPlaying && bridge && EditorApplication.timeSinceStartup >= nextSnapshot)
        {
            nextSnapshot = EditorApplication.timeSinceStartup + 2;
            Directory.CreateDirectory(Logs);
            File.WriteAllText(Path.Combine(Logs, "GazeboMirrorRun.json"), JsonUtility.ToJson(new CliSnapshot { time = EditorApplication.timeSinceStartup, connected = bridge.Connected, odom = bridge.AcceptedCommands, fps = 1f / Time.smoothDeltaTime, position = root.transform.position }, true));
        }
        if (!File.Exists(StopFile)) return;
        SessionState.SetBool(CliRunning, false);
        File.Delete(StopFile);
        EditorApplication.Exit(bridge && bridge.AcceptedCommands > 0 ? 0 : 2);
    }

    [System.Serializable] class CliSnapshot { public double time; public bool connected; public int odom; public float fps; public Vector3 position; }

    [MenuItem("Doosan/ROS 2/Create Gazebo Mirror Scene")]
    public static void Create()
    {
        var scene = EditorSceneManager.OpenScene(SourceScene);
        var root = GameObject.Find("Spot_Robot");
        if (!root) throw new System.InvalidOperationException("Spot_Robot not found in " + SourceScene);
        var bridge = root.GetComponent<UnityRosBridge>();
        var drive = root.GetComponent<DoosanReferencePatrol>();
        if (!bridge || !drive) throw new System.InvalidOperationException("UnityRosBridge or DoosanReferencePatrol missing on Spot_Robot.");

        bridge.gazeboMirror = true;
        // Gazebo unity_plant world shares this frame (origin = Spot start), so mirror /odom absolutely.
        bridge.mirrorRelativeOrigin = false;
        bridge.originAtStart = true;
        bridge.publishLidar = false;
        bridge.publishImu = false;
        bridge.publishCamera = true;
        ConfigurePreview(bridge);
        drive.gazeboMirror = true;

        EditorSceneManager.SaveScene(scene, ScenePath);
        Debug.Log("Created Gazebo Mirror scene: " + ScenePath);
    }

    static void ConfigurePreview(UnityRosBridge bridge)
    {
        bridge.cameraHz = 5f;
        bridge.imageWidth = 320;
        bridge.imageHeight = 240;
        var inspection = bridge.GetComponent<UnityPlantInspection>();
        if (inspection)
        {
            inspection.thermalWidth = 40;
            inspection.thermalHeight = 30;
        }
    }
}
