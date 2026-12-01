using System;
using System.Collections;
using System.IO;
using UnityEngine;
using Doosan.Ros2;

/// <summary>Gazebo 미러(gazeboMirror) Play 때 Assets/DoosanReference/gazebo_extras.json의 추가 모델(배관·잔해판·펌프 스키드)을
/// unity_plant.sdf include와 같은 자리에 그린다(simulation/scripts/unity_layout_to_sdf.py가 같은 파일을 읽는다).
/// 충돌체는 지운다 — 남기면 Export Gazebo Layout 때 격자에 구워져 include와 겹치고 미러 바닥 맞춤·라이다에 걸린다.</summary>
public class GazeboExtrasMirror : MonoBehaviour
{
    [Serializable] class Item { public string kind, name; public float x, y, yaw; }
    [Serializable] class Doc { public Item[] models; }

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Boot()
    {
        var bridge = FindAnyObjectByType<UnityRosBridge>();
        if (bridge != null && bridge.gazeboMirror) bridge.gameObject.AddComponent<GazeboExtrasMirror>();
    }

    IEnumerator Start()
    {
        yield return null; // 브리지 Start(originAtStart)가 원점을 잡은 뒤
        var bridge = GetComponent<UnityRosBridge>();
        var path = Path.Combine(Application.dataPath, "DoosanReference", "gazebo_extras.json");
        if (!File.Exists(path)) { Debug.LogWarning("[GazeboExtrasMirror] 없음: " + path); yield break; }
        var doc = JsonUtility.FromJson<Doc>(File.ReadAllText(path));
        var rot0 = Quaternion.Euler(0, bridge.originYawDegrees, 0);
        var root = new GameObject("GazeboExtras");
        int n = 0;
        foreach (var m in doc.models ?? new Item[0])
        {
            var pos = bridge.originUnity + rot0 * RosCoordinates.ToUnity(new Vector3(m.x, m.y, 0));
            // 격자 내보내기(DoosanGazeboLayoutExport Probe 3 m)·미러 로봇과 같이 시작 바닥 +3 m에서 — 지붕·덕트에 걸리지 않게
            if (Physics.Raycast(new Vector3(pos.x, bridge.originUnity.y + 3f, pos.z), Vector3.down, out var hit, 6f, bridge.worldLayers, QueryTriggerInteraction.Ignore)) pos.y = hit.point.y;
            float h = m.yaw / 2;
            var g = new GameObject(m.name);
            g.transform.SetParent(root.transform);
            g.transform.SetPositionAndRotation(pos, rot0 * RosCoordinates.ToUnity(new Quaternion(0, 0, Mathf.Sin(h), Mathf.Cos(h))));
            if (m.kind == "pipe_debris")
                foreach (var px in new[] { -0.6f, 0f, 0.6f }) Part(g, PrimitiveType.Cylinder, new Vector3(px, 0, 0.02f), new Vector3(0.04f, 0.04f, 2.4f), true, new Color(.55f, .55f, .6f));
            else if (m.kind == "rubble_slab")
                Part(g, PrimitiveType.Cube, new Vector3(0, 0, 0.025f), new Vector3(1.6f, 1.2f, 0.05f), false, new Color(.62f, .6f, .56f));
            else if (m.kind == "pump_skid")
            {
                Part(g, PrimitiveType.Cube, new Vector3(0, 0, 0.075f), new Vector3(1.8f, 0.9f, 0.15f), false, new Color(.25f, .25f, .25f));
                Part(g, PrimitiveType.Cube, new Vector3(-0.4f, 0, 0.425f), new Vector3(0.8f, 0.55f, 0.55f), false, new Color(.15f, .35f, .7f));
                Part(g, PrimitiveType.Cylinder, new Vector3(0.45f, 0, 0.45f), new Vector3(0.6f, 0.6f, 0.6f), false, new Color(.7f, .15f, .15f));
                Part(g, PrimitiveType.Cylinder, new Vector3(0.45f, 0, 1.35f), new Vector3(0.16f, 0.16f, 1.2f), false, new Color(.6f, .6f, .62f));
                Part(g, PrimitiveType.Cube, new Vector3(-0.85f, 0, 0.75f), new Vector3(0.1f, 0.6f, 1.2f), false, new Color(.75f, .68f, .15f));
            }
            n++;
        }
        Debug.Log($"[GazeboExtrasMirror] {n}개 표시 ({path})");
    }

    /// <summary>ROS 모델 프레임의 위치·크기(박스 sx·sy·sz, 원기둥 지름·지름·길이)로 충돌체 없는 도형. lying = 원기둥 축이 모델 y(누운 배관), 아니면 z(세로).</summary>
    static void Part(GameObject parent, PrimitiveType type, Vector3 rosPos, Vector3 rosSize, bool lying, Color color)
    {
        var p = GameObject.CreatePrimitive(type);
        Destroy(p.GetComponent<Collider>());
        p.layer = 8; // 센서 카메라 cullingMask = 1<<8
        p.transform.SetParent(parent.transform, false);
        p.transform.localPosition = RosCoordinates.ToUnity(rosPos);
        if (type == PrimitiveType.Cylinder)
        {
            // Unity 원기둥: 축 Y, 높이 2, 지름 1. 누운 배관(ROS 모델 y = Unity -X) → Z축 90° 회전
            if (lying) p.transform.localRotation = Quaternion.Euler(0, 0, 90);
            p.transform.localScale = new Vector3(rosSize.x, rosSize.z / 2, rosSize.y);
        }
        else p.transform.localScale = new Vector3(rosSize.y, rosSize.z, rosSize.x); // ROS (x,y,z) → Unity (-y,z,x) 축 크기
        var r = p.GetComponent<Renderer>();
        r.material.SetColor("_BaseColor", color);
        r.material.color = color;
    }
}
