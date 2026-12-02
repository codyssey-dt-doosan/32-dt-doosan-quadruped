using System;
using System.IO;
using UnityEngine;
using UnityEngine.InputSystem;

/// <summary>Unity body/animation adapter for local preview or ROS velocity input.
/// Leg dynamics and foot contact forces are not simulated.</summary>
[RequireComponent(typeof(CharacterController))]
public class DoosanReferencePatrol : MonoBehaviour
{
    public Transform[] route;
    public Camera followCamera;
    public Camera corridorCamera;
    public Animator robotAnimator;
    public float speed = 1.3f;
    public float followDistance = 3.1f;
    public float followHeight = 1.35f;
    public bool automatic = true;
    [Tooltip("ROS mode ignores Unity waypoints and keyboard movement. Set by UnityRosBridge.")]
    public bool rosControl;
    [Tooltip("Gazebo mirror mode applies external /odom pose directly and disables CharacterController motion.")]
    public bool gazeboMirror;
    [Tooltip("Gazebo /odom is 2D (z=0): keep the mirrored robot on the plant floor (layer 8) so ramps and stairs show their height.")]
    public bool mirrorSnapToGround = true;
    float rideHeight = -1f;
    float rosLinear, rosAngular;
    Vector3 mirrorPos;
    Quaternion mirrorRot = Quaternion.identity;
    [Tooltip("Body speed (m/s) at which spot_move feet do not slip at animator speed 1 — stance-foot FK of the clip gives 0.40.")]
    public float mirrorClipSpeed = 0.40f;
    float mirrorScreenSpeed;
    bool hasMirrorPose;
    public void SetRosCommand(float linear, float angular){rosLinear=linear;rosAngular=angular;}
    public void ClearRosCommand(){rosLinear=rosAngular=0;}
    public void SetMirrorPose(Vector3 pos, Quaternion rot){mirrorPos=pos;mirrorRot=rot;hasMirrorPose=true;}
    public void ClearMirrorPose(){hasMirrorPose=false;mirrorScreenSpeed=0;}
    public bool paused;
    public int routeIndex;
    CharacterController body;
    float vertical, dwell;
    Vector3 initialPosition;
    float startTime;
    bool recorded;
    void Start()
    {
        body=GetComponent<CharacterController>();
        initialPosition=transform.position;startTime=Time.time;
        if(robotAnimator){robotAnimator.applyRootMotion=false;robotAnimator.Play("spot_move",0,0);}
        PositionCamera(true);
    }
    void Update()
    {
        var kb=Keyboard.current;
        if(kb!=null){
            if(kb.spaceKey.wasPressedThisFrame)paused=!paused;
            if(kb.tabKey.wasPressedThisFrame&&!rosControl)automatic=!automatic;
            if(kb.vKey.wasPressedThisFrame&&corridorCamera)corridorCamera.enabled=!corridorCamera.enabled;
        }
        if(gazeboMirror){
            if(body&&body.enabled)body.enabled=false;
            if(hasMirrorPose){
                var target=mirrorPos;
                if(mirrorSnapToGround){
                    if(rideHeight<0f)rideHeight=Physics.Raycast(transform.position+Vector3.up*.5f,Vector3.down,out var g,3f,1<<8,QueryTriggerInteraction.Ignore)?transform.position.y-g.point.y:0f;
                    // Highest of 5 rays across the footprint so the robot does not drop into ramp grating holes.
                    // Rays start at a fixed height (start floor + 3 m, as DoosanGazeboLayoutExport) so a mirror that
                    // begins on the raised plant floor still finds it.
                    float top=initialPosition.y+3f,best=float.NegativeInfinity;
                    foreach(var o in new[]{Vector3.zero,Vector3.right*.15f,Vector3.left*.15f,Vector3.forward*.15f,Vector3.back*.15f})
                        if(Physics.Raycast(new Vector3(target.x+o.x,top,target.z+o.z),Vector3.down,out var hit,5f,1<<8,QueryTriggerInteraction.Ignore))best=Mathf.Max(best,hit.point.y);
                    if(best>float.NegativeInfinity)target.y=best+rideHeight;
                }
                float k=1f-Mathf.Exp(-25f*Time.deltaTime);
                var before=transform.position;float yawBefore=transform.eulerAngles.y;
                transform.position=Vector3.Lerp(transform.position,target,k);
                transform.rotation=Quaternion.Slerp(transform.rotation,mirrorRot,k);
                // Legs follow the on-screen motion, not /odom twist: twist is sim-time speed, the body moves at sim speed × RTF.
                float dt=Mathf.Max(Time.deltaTime,1e-4f);
                var moved=transform.position-before;moved.y=0;
                float screen=moved.magnitude/dt+0.35f*Mathf.Abs(Mathf.DeltaAngle(yawBefore,transform.eulerAngles.y))*Mathf.Deg2Rad/dt;
                mirrorScreenSpeed=Mathf.Lerp(mirrorScreenSpeed,screen,1f-Mathf.Exp(-5f*dt));  // /odom arrives in bursts at low RTF
            }
            if(robotAnimator)robotAnimator.speed=mirrorScreenSpeed>0.02f?Mathf.Min(mirrorScreenSpeed/mirrorClipSpeed,3f):0f;
            return;
        }
        if(body&&!body.enabled)body.enabled=true;
        Vector3 direction=Vector3.zero;
        float movementSpeed=speed;
        if(!paused){
            if(rosControl){
                transform.Rotate(0,-rosAngular*Mathf.Rad2Deg*Time.deltaTime,0);
                direction=transform.forward*rosLinear;
                movementSpeed=1;
            }else if(automatic&&route!=null&&route.Length>0){
                if(dwell>0)dwell-=Time.deltaTime;
                else{
                    var delta=route[routeIndex].position-transform.position;delta.y=0;
                    if(delta.magnitude<.10f){dwell=route[routeIndex].name.Contains("Inspect")?2f:.1f;routeIndex=(routeIndex+1)%route.Length;}
                    else direction=delta.normalized;
                }
            }else if(kb!=null){
                float x=(kb.dKey.isPressed||kb.rightArrowKey.isPressed?1:0)-(kb.aKey.isPressed||kb.leftArrowKey.isPressed?1:0);
                float z=(kb.wKey.isPressed||kb.upArrowKey.isPressed?1:0)-(kb.sKey.isPressed||kb.downArrowKey.isPressed?1:0);
                transform.Rotate(0,x*100f*Time.deltaTime,0);
                direction=transform.forward*z;
            }
        }
        if(body.isGrounded&&vertical<0)vertical=-2;
        else vertical-=9.81f*Time.deltaTime;
        if(!rosControl&&automatic&&direction.sqrMagnitude>.01f)transform.rotation=Quaternion.Slerp(transform.rotation,Quaternion.LookRotation(direction),8f*Time.deltaTime);
        body.Move((direction*movementSpeed+Vector3.up*vertical)*Time.deltaTime);
        if(robotAnimator)robotAnimator.speed=(direction.sqrMagnitude>.0001f||(rosControl&&Mathf.Abs(rosAngular)>.01f))?1:0;
        if(!recorded&&Time.time-startTime>12f){
            recorded=true;
            Directory.CreateDirectory(Path.Combine(Application.dataPath,"../Logs"));
            File.WriteAllText(Path.Combine(Application.dataPath,"../Logs/PlantReferenceRuntime.json"),
              JsonUtility.ToJson(new Observation{elapsed=Time.time-startTime,start=initialPosition,end=transform.position,distance=Vector3.Distance(initialPosition,transform.position),grounded=body.isGrounded,waypoint=routeIndex,animatorPlaying=robotAnimator&&robotAnimator.GetCurrentAnimatorStateInfo(0).IsName("spot_move")},true));
        }
    }
    void LateUpdate(){PositionCamera(false);}
    public void PositionCamera(bool snap)
    {
        if(!followCamera)return;
        Vector3 target=transform.position+Vector3.up*.36f;
        // Body pitch/roll over pipes must not swing the chase camera above the robot.
        Vector3 forward=Vector3.ProjectOnPlane(transform.forward,Vector3.up);
        forward=forward.sqrMagnitude>1e-4f?forward.normalized:Vector3.forward;
        Vector3 desired=transform.position-forward*followDistance+Vector3.up*followHeight;
        Vector3 delta=desired-target;
        if(Physics.SphereCast(target,.12f,delta.normalized,out var hit,delta.magnitude,1<<8,QueryTriggerInteraction.Ignore))desired=target+delta.normalized*Mathf.Max(.5f,hit.distance-.15f);
        Vector3 next=snap?desired:Vector3.Lerp(followCamera.transform.position,desired,1-Mathf.Exp(-8*Time.deltaTime));
        Vector3 horizontal=Vector3.ProjectOnPlane(next-target,Vector3.up);
        // On a sharp turn, smoothing can take the camera directly across the target.
        if(horizontal.magnitude<Mathf.Min(.75f,followDistance*.4f)){
            next=desired;horizontal=Vector3.ProjectOnPlane(next-target,Vector3.up);
        }
        next.y=Mathf.Min(next.y,target.y+horizontal.magnitude*Mathf.Tan(30f*Mathf.Deg2Rad));
        followCamera.transform.position=next;
        followCamera.transform.LookAt(target,Vector3.up);
    }
    [Serializable] class Observation{public float elapsed;public Vector3 start,end;public float distance;public bool grounded;public int waypoint;public bool animatorPlaying;}
    void OnGUI()
    {
        var inspection=GetComponent<UnityPlantInspection>();
        var matrix=DoosanHudLayout.Begin(corridorCamera,inspection&&inspection.isActiveAndEnabled,out var panel,out _);
        GUI.color=Color.white;
        GUI.Box(panel,GUIContent.none);
        GUI.Label(new Rect(panel.x+10,panel.y+1,panel.width-20,18),"PLANT PATROL  |  "+(gazeboMirror?"GAZEBO PHYSICS MIRROR":rosControl?"ROS 2":automatic?"AUTO":"MANUAL")+(paused?"  PAUSED":""));
        var bridge=GetComponent<UnityRosBridge>();
        GUI.Label(new Rect(panel.x+10,panel.y+17,panel.width-20,18),gazeboMirror&&bridge?bridge.ConnectionStatus+" | "+(hasMirrorPose?"mirroring Gazebo /odom":"waiting for Gazebo /odom"):rosControl&&bridge?bridge.ConnectionStatus+" | "+(bridge.CommandFresh?"cmd_vel active":"waiting for cmd_vel"):"Space: pause   Tab: auto/manual   WASD: move   V: inset");
        GUI.matrix=matrix;
    }
    void OnDrawGizmosSelected(){if(route==null)return;Gizmos.color=Color.cyan;for(int i=0;i<route.Length;i++)if(route[i]){Gizmos.DrawSphere(route[i].position,.12f);if(i>0&&route[i-1])Gizmos.DrawLine(route[i-1].position,route[i].position);}}
}
