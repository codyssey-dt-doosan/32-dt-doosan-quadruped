using System;
using System.Diagnostics;
using System.IO;
using UnityEditor;
using UnityEngine;
using UnityEngine.SceneManagement;
using Debug = UnityEngine.Debug;

/// <summary>Each fresh Play of the Gazebo mirror restarts the existing sim service.
/// SessionState + a host helper result survive domain reloads and quick Stop/Play.</summary>
[InitializeOnLoad]
public static class DoosanGazeboPlayReset
{
    public const string PendingKey = "Doosan.GazeboPlayReset.Pending";
    public const string FailedKey = "Doosan.GazeboPlayReset.Failed";
    const string StartedKey = "Doosan.GazeboPlayReset.Started";
    const string RequestKey = "Doosan.GazeboPlayReset.Request";
    const string TimeKey = "Doosan.GazeboPlayReset.Time";
    const string ResultKey = "Doosan.GazeboPlayReset.Result";
    static string Logs => Path.GetFullPath(Path.Combine(Application.dataPath, "../Logs"));

    [Serializable] class RestartResult { public string requestId, error; public bool success; }

    static DoosanGazeboPlayReset()
    {
        EditorApplication.playModeStateChanged += OnPlayMode;
        EditorApplication.update += Poll;
    }

    static void OnPlayMode(PlayModeStateChange state)
    {
        if (state == PlayModeStateChange.ExitingEditMode)
        {
            if (SceneManager.GetActiveScene().path != DoosanGazeboMirrorSetup.ScenePath) return;
            // A fast Stop/Play during an unfinished restart shares that operation.
            if (SessionState.GetBool(PendingKey, false)) return;
            Directory.CreateDirectory(Logs);
            SessionState.SetString(RequestKey, Guid.NewGuid().ToString("N"));
            SessionState.SetString(ResultKey, Path.Combine(Logs, "GazeboMirrorRestart.json"));
            SessionState.SetString(TimeKey, DateTime.UtcNow.Ticks.ToString());
            SessionState.SetBool(StartedKey, false);
            SessionState.SetBool(FailedKey, false);
            SessionState.SetBool(PendingKey, true);
        }
        else if (state == PlayModeStateChange.EnteredPlayMode) StartIfNeeded();
        else if (state == PlayModeStateChange.EnteredEditMode && !SessionState.GetBool(StartedKey, false))
            SessionState.SetBool(PendingKey, false); // Cancelled before the helper launched.
    }

    static string FindRepository()
    {
        for (var dir = new DirectoryInfo(Application.dataPath); dir != null; dir = dir.Parent)
            if (File.Exists(Path.Combine(dir.FullName, "compose.yaml")) &&
                File.Exists(Path.Combine(dir.FullName, "unity/tools/restart_gazebo_mirror.py")))
                return dir.FullName;
        throw new DirectoryNotFoundException("Cannot locate the project compose.yaml and Unity restart helper.");
    }

    static string Python()
    {
        foreach (var path in new[] { "/usr/bin/python3", "/opt/homebrew/bin/python3", "/usr/local/bin/python3" })
            if (File.Exists(path)) return path;
        return "python3";
    }

    static string Quote(string value) => "\"" + value.Replace("\\", "\\\\").Replace("\"", "\\\"") + "\"";

    static void StartIfNeeded()
    {
        if (!EditorApplication.isPlaying || !SessionState.GetBool(PendingKey, false) ||
            SessionState.GetBool(StartedKey, false)) return;
        SessionState.SetBool(StartedKey, true);
        try
        {
            var repo = FindRepository();
            var args = Quote(Path.Combine(repo, "unity/tools/restart_gazebo_mirror.py")) +
                " --repo " + Quote(repo) + " --result " + Quote(SessionState.GetString(ResultKey, "")) +
                " --request-id " + Quote(SessionState.GetString(RequestKey, ""));
            var info = new ProcessStartInfo(Python(), args) {
                WorkingDirectory = repo, UseShellExecute = false, CreateNoWindow = true
            };
            // The helper is independent of Unity's managed domain. It reports to a JSON file.
            using (var process = Process.Start(info))
                if (process == null) throw new InvalidOperationException("Failed to launch the restart helper.");
            Debug.Log("[GazeboPlayReset] Restarting Gazebo and ROS patrol for a fresh Play session.");
        }
        catch (Exception error) { Finish(false, error.Message); }
    }

    static void Poll()
    {
        if (!SessionState.GetBool(PendingKey, false)) return;
        StartIfNeeded();
        if (!SessionState.GetBool(PendingKey, false)) return;
        if (long.TryParse(SessionState.GetString(TimeKey, ""), out var started) &&
            new TimeSpan(DateTime.UtcNow.Ticks-started).TotalSeconds > 90)
        {
            Finish(false, "Restart timed out. Check Docker Desktop, stop Play, then try again.");
            return;
        }
        var path = SessionState.GetString(ResultKey, "");
        if (!File.Exists(path)) return;
        try
        {
            var result = JsonUtility.FromJson<RestartResult>(File.ReadAllText(path));
            if (result != null && result.requestId == SessionState.GetString(RequestKey, ""))
                Finish(result.success, result.error);
        }
        catch (IOException) { /* Atomic result replacement may race this read; retry next update. */ }
        catch (ArgumentException error) { Finish(false, error.Message); }
    }

    static void Finish(bool success, string error)
    {
        SessionState.SetBool(FailedKey, !success);
        SessionState.SetBool(PendingKey, false);
        if (success) Debug.Log("[GazeboPlayReset] Reset complete. Connecting Unity to the new patrol.");
        else Debug.LogError("[GazeboPlayReset] " + error + " Unity remains at the start; stop Play and try again.");
    }
}
