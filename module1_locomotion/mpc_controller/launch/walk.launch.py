"""SRB 지평 MPC 보행 go2(C안 ④, 옵트인). balance.launch.py와 같은 변환본(ApplyJointForce·구형 발·damping 0·게인 0)에
walk_node를 붙인다. slope_deg>0이면 스폰 앞 2 m에 오르막·평지·내리막 경사로. 기본 구동·legged.launch.py·balance.launch.py와 별개.
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from mpc_controller.legged_model import write_legged_assets


def parse_xyz(text: str) -> tuple:
    xyz = tuple(float(v) for v in text.split(","))
    if len(xyz) != 3:
        raise ValueError(f"payload_xyz는 x,y,z 3개여야 함: {text!r}")
    return xyz


def _launch_setup(context, *args, **kwargs):
    cfg = lambda k: LaunchConfiguration(k).perform(context)  # noqa: E731
    controller = cfg("controller")
    if controller not in ("mpc", "rl"):
        raise ValueError(f"controller는 mpc|rl: {controller!r}")
    fall_mode = cfg("fall_mode")
    if fall_mode not in ("set_pose", "joint"):
        raise ValueError(f"fall_mode는 set_pose|joint: {fall_mode!r}")
    if cfg("gait_mode") not in ("trot", "crawl", "auto"):
        raise ValueError(f"gait_mode는 trot|crawl|auto: {cfg('gait_mode')!r}")
    if cfg("gait_slope_dir") not in ("any", "down"):
        raise ValueError(f"gait_slope_dir는 any|down: {cfg('gait_slope_dir')!r}")
    world, gui = cfg("world"), cfg("gui").lower() == "true"
    foothold, calf_min, fh_map = cfg("foothold") == "true", cfg("calf_min"), cfg("foothold_map")
    if foothold and controller != "mpc":
        raise ValueError("foothold:=true는 controller:=mpc(walk_node)에서만")
    if fh_map not in ("lidar", "oracle"):
        raise ValueError(f"foothold_map는 lidar|oracle: {fh_map!r}")
    lidar = foothold and fh_map == "lidar"
    sim_share = get_package_share_directory("simulation")
    world_file, legged_yaml, legged_models = write_legged_assets(
        sim_share, world, float(cfg("mu")), 0.0, 0.0, force_ctrl=True, foot_r=0.02, wrench=True,
        ramp_deg=float(cfg("ramp_deg")), damping=0.0, slope_deg=float(cfg("slope_deg")), slope_len=float(cfg("slope_len")),
        contact=cfg("contact_sensors") == "true" or cfg("contact_source") == "sensor",
        real_time_factor=float(cfg("real_time_factor")),
        stairs_h=float(cfg("stairs_h")), stairs_n=int(cfg("stairs_n")), pipes_d=float(cfg("pipes_d")), pipes_n=int(cfg("pipes_n")),
        plate_mu=float(cfg("plate_mu")), calf_min=float(calf_min) if calf_min else None,
        payload_kg=float(cfg("payload_kg")), payload_xyz=parse_xyz(cfg("payload_xyz")),
        odom_3d=lidar,
    )
    split_gui = gui and sys.platform == "darwin"
    gz_args = f"{world_file}" if gui and not split_gui else f"-s {world_file}"  # -r 없음: 일시정지 시작
    gz_gui = [ExecuteProcess(cmd=["gz", "sim", "-g"], output="screen")] if split_gui else []
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": gz_args}.items(),
    )
    bridges = [
        Node(package="ros_gz_bridge", executable="parameter_bridge", name=name, parameters=[{"config_file": config}], output="screen")
        for name, config in (
            ("bridge_common", os.path.join(sim_share, "config", "ros_gz_bridge.yaml")),
            ("bridge_legged", legged_yaml),
        )
    ]
    walk_params = {
        "use_sim_time": True,
        "world": world,
        "stride_hz": float(cfg("stride_hz")),
        "lift": float(cfg("lift")),
        "k_raibert": float(cfg("k_raibert")),
        "v_gain": float(cfg("v_gain")),
        "touch_h": float(cfg("touch_h")),
        "contact_source": cfg("contact_source"),
        "swing_knee_min": float(cfg("swing_knee_min")),
        "step_anchor": cfg("step_anchor") == "true",
        "fall_mode": fall_mode,
        "gait_mode": cfg("gait_mode"),
        "gait_slope_dir": cfg("gait_slope_dir"),
        **{k: float(cfg(k)) for k in (
            "duty", "crawl_hz", "crawl_duty", "crawl_v_max",
            "gait_slope_enter_deg", "gait_slope_exit_deg", "gait_slow_enter", "gait_slow_exit",
        )},
    }
    if foothold:  # 오라클 지도 = 이 런치가 만든 코스 기하, 라이다 = elevation_map /foothold_map
        walk_params.update(foothold=True, fh_map=fh_map, stairs_h=float(cfg("stairs_h")), stairs_n=int(cfg("stairs_n")), pipes_d=float(cfg("pipes_d")), pipes_n=int(cfg("pipes_n")))
    fh_nodes = [Node(
        package="elevation_map", executable="elevation_map_node", name="elevation_map", output="screen",
        parameters=[{"use_sim_time": True, "foothold_map": True}],
    )] if lidar and cfg("fh_node") == "true" else []
    if calf_min:
        walk_params["calf_min"] = float(calf_min)
    def parse_q_weights(name):
        w = [float(v) for v in cfg(name).split(",")]
        if len(w) != 13:
            raise ValueError(f"{name}는 13개(rpy3 p3 ω3 v3 g)여야 함: {len(w)}개")
        return w

    if cfg("q_weights"):
        walk_params["q_weights"] = parse_q_weights("q_weights")
    if cfg("q_weights_walk"):
        walk_params["q_weights_walk"] = parse_q_weights("q_weights_walk")
    if cfg("alpha"):
        walk_params["alpha"] = float(cfg("alpha"))
    if cfg("height"):
        walk_params["height"] = float(cfg("height"))
    if cfg("height_walk"):
        walk_params["height_walk"] = float(cfg("height_walk"))
    walk = Node(
        package="mpc_controller",
        executable="walk_node",
        name="walk",
        output="screen",
        parameters=[walk_params],
    )
    if controller == "rl":  # walk_node 대신 numpy 정책 노드, 나머지(자산·브리지·servo)는 공유
        walk = Node(
            package="mpc_controller", executable="rl_node", name="rl", output="screen",
            parameters=[{"use_sim_time": True, "world": world, "policy": cfg("policy"), "fall_mode": fall_mode}],
        )
    fall = []
    if cfg("fall_recovery") == "true":  # 전도 → set_pose 기립(fall_mode:=joint면 관절 기립 정책) → walk_node·rl_node hold 해제
        fall = [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("fall_recovery"), "launch", "fall_recovery.launch.py")),
            launch_arguments={"world": world, "mode": fall_mode}.items(),
        )]
    servo = Node(package="mpc_controller", executable="joint_servo", name="joint_servo", output="screen", parameters=[{"use_sim_time": True}])
    resource_path = os.pathsep.join([legged_models, os.path.join(sim_share, "models")])
    return [SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", resource_path), gz_sim, *gz_gui, *bridges, walk, servo, *fall, *fh_nodes]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("world", default_value="corridor"),
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("controller", default_value="mpc", description="mpc(walk_node) | rl(rl_node, 옵트인)"),
            DeclareLaunchArgument("policy", default_value="flat_v3.npz", description="controller:=rl 정책: share/policies 안 파일 이름 또는 .npz 경로"),
            DeclareLaunchArgument("fall_recovery", default_value="false", description="true면 fall_recovery 노드(전도 감지 → 기립, walk_node·rl_node는 recovered에서 재개). 기본 false — 실측 전도 판정 유지"),
            DeclareLaunchArgument("fall_mode", default_value="set_pose", description="fall_recovery:=true의 기립 방식: set_pose(포즈 리셋, 기본) | joint(관절 기립 정책 recovery_v1.npz, 전도 중 /walk/joint_cmd를 fall_recovery가 맡음)"),
            DeclareLaunchArgument("mu", default_value="0.8", description="다리·발 충돌 마찰"),
            DeclareLaunchArgument("slope_deg", default_value="0.0", description="스폰 앞 2 m 오르막·평지·내리막 경사(0이면 없음)"),
            DeclareLaunchArgument("slope_len", default_value="3.0", description="오르막·내리막 길이 m"),
            DeclareLaunchArgument("ramp_deg", default_value="0.0", description="스폰 밑 경사 판(balance와 동일, slope_deg와 배타)"),
            DeclareLaunchArgument("stairs_h", default_value="0.0", description="스폰 앞 2 m 오르는 계단·평지·내리는 계단 단 높이 m(0이면 없음, 디딤면 0.30). 지형 인자는 하나만"),
            DeclareLaunchArgument("stairs_n", default_value="3", description="계단 단 수(한쪽)"),
            DeclareLaunchArgument("pipes_d", default_value="0.0", description="스폰 앞 2 m 바닥에 가로로 누운 파이프 지름 m(0이면 없음, 간격 0.6)"),
            DeclareLaunchArgument("pipes_n", default_value="5", description="파이프 수"),
            DeclareLaunchArgument("plate_mu", default_value="0.0", description="스폰 앞 2 m 길이 3 m 얇은 판(두께 0.01) 표면 마찰(0이면 없음)"),
            DeclareLaunchArgument("payload_kg", default_value="0.0", description="Gazebo base_link에 얹는 짐 kg(walk_node 모델은 그대로 — 모르는 질량 실측용, 0이면 없음)"),
            DeclareLaunchArgument("payload_xyz", default_value="0,0,0", description="짐 위치 x,y,z m(base_link 원점 기준)"),
            DeclareLaunchArgument("stride_hz", default_value="3.0"),
            DeclareLaunchArgument("gait_mode", default_value="trot", description="trot | crawl(3발 지지 duty 0.75) | auto(경사 OR 저속이면 crawl)"),
            DeclareLaunchArgument("duty", default_value="0.5", description="trot duty"),
            DeclareLaunchArgument("crawl_hz", default_value="1.5", description="crawl 주파수 — 스윙 167 ms(trot 3 Hz와 같음)"),
            DeclareLaunchArgument("crawl_duty", default_value="0.75", description="crawl duty [0.75, 1)"),
            DeclareLaunchArgument("crawl_v_max", default_value="0.20", description="crawl 중 목표 선속도 상한 m/s"),
            DeclareLaunchArgument("gait_slope_enter_deg", default_value="6.0", description="auto: max(지형 법선 각, 기울기 저역통과) 진입 °"),
            DeclareLaunchArgument("gait_slope_dir", default_value="any", description="auto 경사 판정: any(오르막·내리막 모두 crawl) | down(진행 방향 내리막만 crawl, 오르막은 trot)"),
            DeclareLaunchArgument("gait_slope_exit_deg", default_value="3.5", description="auto: 경사 이탈 °"),
            DeclareLaunchArgument("gait_slow_enter", default_value="0.15", description="auto: 원시 명령 max(|v|, 0.4|w|) 저속 진입 m/s"),
            DeclareLaunchArgument("gait_slow_exit", default_value="0.22", description="auto: 저속 이탈 m/s"),
            DeclareLaunchArgument("lift", default_value="0.025"),
            DeclareLaunchArgument("k_raibert", default_value="0.03"),
            DeclareLaunchArgument("v_gain", default_value="1.12", description="전진 보정 손잡이 — MPC 추종이 89%로 일관(실측)"),
            DeclareLaunchArgument("touch_h", default_value="0.008", description="조기 착지 판정 높이 m(스윙 후반 발이 평면 위 이 높이 미만이면 지지로)"),
            DeclareLaunchArgument("contact_source", default_value="sensor", description="조기 착지 판정: sensor(gz 발 contact 센서, 센서 자동 추가) | kinematic(발 높이 < touch_h — 추정 튐에 속아 가짜 착지)"),
            DeclareLaunchArgument("contact_sensors", default_value="false", description="발 contact 센서만 추가(계측: status td_ms 착지 지연·scuff), 판정은 contact_source"),
            DeclareLaunchArgument("swing_knee_min", default_value="0.7", description="스윙 목표 무릎 최소 굽힘 rad(펴진 다리 착지 방지, 0이면 완전히 펼 수 있음)"),
            DeclareLaunchArgument("step_anchor", default_value="false", description="밟은 자리 기록으로 스윙 착지 높이 보정 + 발 기억 경사 추종 이동(⑤-1, contact_source:=sensor에서만). 기본 false — 실측상 이득 근거 없음(2026-10-20), 실험용 옵트인"),
            DeclareLaunchArgument("foothold", default_value="false", description="발 디딤(로드맵 6): 지도(foothold_map)로 착지점·착지 z·lift·몸체 높이를 지형에 맞춤 — 계단·파이프 같은 불연속 단차용. 기본 false"),
            DeclareLaunchArgument("foothold_map", default_value="lidar", description="foothold:=true 지도: lidar(elevation_map 라이다 누적 /foothold_map, /odom 3D — 요구사항 근거) | oracle(코스 기하 정답, 비교용)"),
            DeclareLaunchArgument("fh_node", default_value="true", description="foothold_map:=lidar일 때 /foothold_map용 elevation_map 노드를 이 런치가 띄움. false면 밖에서(full_system walk가 내비 격자와 한 노드로)"),
            DeclareLaunchArgument("calf_min", default_value="", description="calf 하한 rad(모델·IK 같이, 비우면 원본 −1.57) — 무릎 한계 대조용 옵트인"),
            DeclareLaunchArgument("real_time_factor", default_value="1.0", description="시뮬 실시간 비율(<1이면 느리게 — 머신 부하에 덜 흔들리는 실측용, walk_metrics --rtf 같이)"),
            DeclareLaunchArgument("q_weights", default_value="", description="13개 쉼표 구분(rpy3 p3 ω3 v3 g), 비우면 기본"),
            DeclareLaunchArgument("q_weights_walk", default_value="", description="보행 중(gait 활성) Q, 13개 쉼표 구분, 비우면 기본"),
            DeclareLaunchArgument("alpha", default_value="", description="비우면 기본"),
            DeclareLaunchArgument("height", default_value="", description="정지 목표 높이, 비우면 기본"),
            DeclareLaunchArgument("height_walk", default_value="", description="보행 목표 높이, 비우면 기본"),
            OpaqueFunction(function=_launch_setup),
        ]
    )
