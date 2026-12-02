"""다리 구동 go2 변형(C안, 옵트인) — 런치 시 go2/model.sdf·월드를 구조 변환한다. ROS 의존 없음.

원본 구조가 기대와 다르면 ValueError로 시끄럽게 실패한다(조용히 깨진 모델로 시뮬이 뜨는 것 방지).
"""
import math
import os
import tempfile
import xml.etree.ElementTree as ET

LEGS = ("FL", "FR", "RL", "RR")
PARTS = ("hip", "thigh", "calf")
JOINTS = tuple(f"{leg}_{part}_joint" for leg in LEGS for part in PARTS)
VEL_CTRL = "gz-sim-velocity-control-system"
POS_CTRL = "gz-sim-joint-position-controller-system"
FORCE_CTRL = "gz-sim-apply-joint-force-system"
WRENCH_SYS = "gz-sim-apply-link-wrench-system"
CONTACT_SYS = "gz-sim-contact-system"
ODOM_PUB = "gz-sim-odometry-publisher-system"
RAMP_NAME = "balance_ramp"
RAMP_SIZE, RAMP_T = 3.0, 0.1
SPAWN_CLEARANCE = 0.4  # go2 기본 스폰 z와 같음
SLOPE_W, SLOPE_T, SLOPE_FLAT, SLOPE_ENTRY = 3.4, 0.1, 2.0, 2.0
STAIR_TREAD = 0.30
PIPE_GAP = 0.6
PIPE_LEAD = 0.5  # 코스 시작 → 첫 파이프(끝에도 같은 여유)
PLATE_LEN, PLATE_T = 3.0, 0.01
MODEL_CONFIG = (
    '<?xml version="1.0"?><model><name>go2_legged</name><version>1.0</version>'
    '<sdf version="1.10">model.sdf</sdf></model>'
)


def contact_gz_topic(world: str, leg: str) -> str:
    return f"/world/{world}/model/go2/link/{leg}_calf/sensor/{leg}_foot_contact/contact"  # <topic> 태그는 무시됨(2026-09-22 스파이크)


def contact_ros_topic(leg: str) -> str:
    return f"/legged_contact/{leg}"


def force_topic(joint: str) -> str:
    return f"/model/go2/joint/{joint}/cmd_force"  # ApplyJointForce 기본 토픽


def ros_force_topic(joint: str) -> str:
    return f"/legged_force/{joint}"


def ramp_spawn_z(deg: float) -> float:
    """판 최저 모서리가 z 0에 닿게 놓은 판의 중심 위 표면 + 스폰 여유."""
    th = math.radians(deg)
    return RAMP_SIZE / 2 * math.sin(th) + RAMP_T / 2 * math.cos(th) + RAMP_T / 2 + SPAWN_CLEARANCE


def _expect(step: str, expected, actual) -> None:
    if expected != actual:
        raise ValueError(f"legged 변환 실패[{step}]: 기대 {expected}, 실제 {actual} — 원본 SDF 구조가 바뀜")


def make_legged_model(
    sdf_text: str,
    mu: float = 0.8,
    p_gain: float = 120.0,
    d_gain: float = 2.0,
    *,
    force_ctrl: bool = False,
    foot_r: float = 0.0,
    damping: float | None = None,
    contact: bool = False,
    payload_kg: float = 0.0,
    payload_xyz: tuple = (0.0, 0.0, 0.0),
    calf_min: float | None = None,
    odom_3d: bool = False,
    sensor_profile: str = "full",
) -> str:
    """VelocityControl 제거, 관절별 위치 컨트롤러 12개, 다리 마찰 복원, 관절 스프링 제거.

    payload_kg > 0이면 base_link(링크 원점 기준 payload_xyz)에 점질량 짐을 합친다 — 제어기 모델에 없는 질량·CoM 변화 실측용.

    damping은 None이면 원본(1.0) 유지. 힘 제어(balance)는 0.0 — gz-sim 8.6/DART가 정지 상태에도 감쇠 토크를
    먹어(calf ≈1 N·m) τ=−Jᵀf가 30% 부족해지고 무릎이 한계까지 접힘(2026-09-22 스파이크).
    calf_min: calf 하한 rad(원본 −1.57) — 무릎 한계 대조용 옵트인. odom_3d: /odom에 z(원본 2D) — 라이다 발 디딤 지도가
    스캔마다 몸체 높이를 알아야 계단을 오르내리며 쌓은 셀이 맞는다.
    """
    if sensor_profile not in ("full", "balanced"):
        raise ValueError(f"sensor_profile must be full or balanced: {sensor_profile}")
    if contact and foot_r <= 0:
        raise ValueError("contact 센서는 발 구(foot_r > 0)에 단다")
    root = ET.fromstring(sdf_text)
    model = root.find("model")
    if sensor_profile == "balanced":
        # Docker uses software rendering. Keep navigation sensors and physics intact;
        # reduce only the fallback RGB/thermal video rendered alongside Unity.
        for name, width, height in (("camera", 320, 240), ("thermal", 160, 120)):
            sensor = model.find(f"link/sensor[@name='{name}']")
            if sensor is None:
                raise ValueError(f"balanced sensor profile: missing {name}")
            sensor.find("update_rate").text = "5"
            sensor.find("camera/image/width").text = str(width)
            sensor.find("camera/image/height").text = str(height)
    plugins = model.findall("plugin")
    vel = [p for p in plugins if p.get("filename") == VEL_CTRL]
    _expect("VelocityControl 플러그인 수", 1, len(vel))
    for p in vel + [p for p in plugins if p.get("filename") == POS_CTRL]:
        model.remove(p)
    if odom_3d:
        odom = [p for p in plugins if p.get("filename") == ODOM_PUB]
        _expect("OdometryPublisher 플러그인 수", 1, len(odom))
        ET.SubElement(odom[0], "dimensions").text = "3"

    joints = [j for j in model.findall("joint") if j.get("type") == "revolute"]
    _expect("revolute 관절", sorted(JOINTS), sorted(j.get("name") for j in joints))
    for j in joints:
        dyn = j.find("axis/dynamics")
        for tag in ("spring_stiffness", "spring_reference"):
            el = dyn.find(tag) if dyn is not None else None
            if el is not None:
                dyn.remove(el)
        if damping is not None:
            dyn.find("damping").text = str(damping)
        if calf_min is not None and j.get("name").endswith("_calf_joint"):
            j.find("axis/limit/lower").text = str(calf_min)
        # 다중 <joint_name>은 첫 관절만 피드백하므로 관절마다 플러그인 하나
        ctrl = ET.SubElement(model, "plugin", filename=POS_CTRL, name="gz::sim::systems::JointPositionController")
        for tag, text in (
            ("joint_name", j.get("name")),
            ("topic", f"/model/go2/legged/{j.get('name')}"),
            ("p_gain", p_gain),
            ("i_gain", 0),
            ("d_gain", d_gain),
            ("cmd_max", 30),
            ("cmd_min", -30),
        ):
            ET.SubElement(ctrl, tag).text = str(text)

    if force_ctrl:  # 위치 컨트롤러 뒤에 있어야 힘이 합산됨(스파이크 확인)
        for j in joints:
            ctrl = ET.SubElement(model, "plugin", filename=FORCE_CTRL, name="gz::sim::systems::ApplyJointForce")
            ET.SubElement(ctrl, "joint_name").text = j.get("name")

    n_mu = 0
    for link in model.findall("link"):
        if link.get("name", "").endswith(("_thigh", "_calf")):
            for ode in link.findall("collision/surface/friction/ode"):
                ode.find("mu").text = ode.find("mu2").text = str(mu)
                n_mu += 1
        if foot_r > 0 and link.get("name", "").endswith("_calf"):
            col = ET.SubElement(link, "collision", name="foot")
            ET.SubElement(col, "pose").text = "0 0 -0.1 0 0 0"  # calf 축에서 L2 아래 = 구 중심
            ET.SubElement(ET.SubElement(ET.SubElement(col, "geometry"), "sphere"), "radius").text = str(foot_r)
            ode = ET.SubElement(ET.SubElement(ET.SubElement(col, "surface"), "friction"), "ode")
            ET.SubElement(ode, "mu").text = str(mu)
            ET.SubElement(ode, "mu2").text = str(mu)
            if contact:
                sensor = ET.SubElement(link, "sensor", name=f"{link.get('name')[:-5]}_foot_contact", type="contact")
                ET.SubElement(sensor, "always_on").text = "1"
                ET.SubElement(sensor, "update_rate").text = "500"
                ET.SubElement(ET.SubElement(sensor, "contact"), "collision").text = "foot"
    _expect("다리 충돌 마찰", 8, n_mu)
    if payload_kg > 0:
        add_payload(model.find("link[@name='base_link']/inertial"), payload_kg, payload_xyz)
    return ET.tostring(root, encoding="unicode")


def add_payload(inertial: ET.Element, kg: float, xyz) -> None:
    """원점이 링크 원점인 inertial에 점질량 kg(위치 xyz)을 합친다: 질량 합, 원점 = 합성 CoM, 대각 관성은 평행축.

    ponytail: 대각 항만 더한다(짐이 두 축 이상에 걸치면 생기는 곱관성 무시) — 한 축 오프셋 실측엔 정확, 필요하면 텐서로.
    """
    _expect("base_link inertial 원점(pose 없음)", None, inertial.find("pose"))
    M = float(inertial.find("mass").text)
    d = [float(v) for v in xyz]
    c = [kg * v / (M + kg) for v in d]
    for i, axis in enumerate("xyz"):
        j, k = [n for n in range(3) if n != i]
        el = inertial.find(f"inertia/i{axis}{axis}")
        el.text = str(float(el.text) + M * (c[j] ** 2 + c[k] ** 2) + kg * ((d[j] - c[j]) ** 2 + (d[k] - c[k]) ** 2))
    inertial.find("mass").text = str(M + kg)
    pose = ET.Element("pose")
    pose.text = f"{c[0]} {c[1]} {c[2]} 0 0 0"
    inertial.insert(0, pose)


def slope_boxes(x0: float, deg: float, L: float) -> list:
    """오르막 L → 평지 SLOPE_FLAT → 내리막 L. 판 두께 T. (경사 스파이크 재현식.) 반환 (name, (x,y,z), pitch, length)."""
    th = math.radians(deg)
    c, s, T = math.cos(th), math.sin(th), SLOPE_T
    x1 = x0 + L * c
    x2 = x1 + SLOPE_FLAT
    return [
        ("walk_slope_up", (x0 + L / 2 * c + T / 2 * s, 0.0, L / 2 * s - T / 2 * c), -th, L),
        ("walk_slope_flat", (x1 + SLOPE_FLAT / 2, 0.0, L * s - T / 2), 0.0, SLOPE_FLAT),
        ("walk_slope_down", (x2 + L / 2 * c - T / 2 * s, 0.0, L / 2 * s - T / 2 * c), th, L),
    ]


def stairs_len(n: int) -> float:
    return 2 * (n - 1) * STAIR_TREAD + SLOPE_FLAT


def stairs_boxes(x0: float, h: float, n: int) -> list:
    """오르는 계단 n단 → 평지 SLOPE_FLAT → 내리는 계단. 단 k(1..n)는 앞뒤로 (k−1)·디딤면만큼 좁은 상자를 높이 h씩 쌓는다.
    반환 (name, (x,y,z), size_x)."""
    L = stairs_len(n)
    return [(f"walk_stair_{k}", (x0 + L / 2, 0.0, (k - 0.5) * h), L - 2 * (k - 1) * STAIR_TREAD) for k in range(1, n + 1)]


def pipe_xs(x0: float, n: int) -> list:
    return [x0 + PIPE_LEAD + i * PIPE_GAP for i in range(n)]


def pipes_len(n: int) -> float:
    return 2 * PIPE_LEAD + (n - 1) * PIPE_GAP


def course_height(x, x0: float, *, stairs_h: float = 0.0, stairs_n: int = 3, pipes_d: float = 0.0, pipes_n: int = 5):
    """시험 코스 지형 높이(지면 0) — make_legged_world와 같은 기하(계단 상자·파이프 원 단면). 발 디딤 오라클 지도.

    ponytail: y 무시(코스 폭 SLOPE_W 3.4 m 안에서만 맞음), 경사·판 코스는 0
    """
    import numpy as np  # 런치 변환 경로는 stdlib만 쓰게 지역 import

    x = np.asarray(x, float)
    z = np.zeros_like(x)
    if stairs_h:
        L = stairs_len(stairs_n)
        for k in range(1, stairs_n + 1):
            z = np.where((x >= x0 + (k - 1) * STAIR_TREAD) & (x <= x0 + L - (k - 1) * STAIR_TREAD), k * stairs_h, z)
    if pipes_d:
        r = pipes_d / 2
        for xc in pipe_xs(x0, pipes_n):
            dx = x - xc
            z = np.maximum(z, np.where(np.abs(dx) < r, r + np.sqrt(np.clip(r * r - dx * dx, 0.0, None)), 0.0))
    return z


def _static_box(name: str, pose: tuple, pitch: float, size: tuple, mu: float | None = None) -> ET.Element:
    x, y, z = pose
    sz = " ".join(str(v) for v in size)
    surface = "" if mu is None else f"<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface>"
    return ET.fromstring(
        f'<model name="{name}"><static>true</static><pose>{x:.6f} {y:.6f} {z:.6f} 0 {pitch:.8f} 0</pose>'
        f'<link name="link"><collision name="c"><geometry><box><size>{sz}</size></box></geometry>{surface}</collision>'
        f'<visual name="v"><geometry><box><size>{sz}</size></box></geometry></visual></link></model>'
    )


def make_legged_world(
    world_text: str, *, wrench: bool = False, ramp_deg: float = 0.0, slope_deg: float = 0.0, slope_len: float = 3.0,
    contact: bool = False, real_time_factor: float = 1.0,
    stairs_h: float = 0.0, stairs_n: int = 3, pipes_d: float = 0.0, pipes_n: int = 5, plate_mu: float = 0.0,
    sensor_profile: str = "full",
    max_step_size: float | None = None,
) -> str:
    """월드의 model://go2 include를 model://go2_legged로. include 이름(go2)은 유지 → 토픽명 불변.

    real_time_factor < 1이면 시뮬을 실시간보다 느리게 — 노드(Python, MPC+1 kHz 토크 루프 한 스레드)가 부하로 늦어도
    sim 시간 기준으로는 제때 돌게 해 실측이 머신 부하에 덜 흔들린다(1이면 원본 그대로)."""
    courses = {"slope_deg": slope_deg, "ramp_deg": ramp_deg, "stairs_h": stairs_h, "pipes_d": pipes_d, "plate_mu": plate_mu}
    if sum(map(bool, courses.values())) > 1:
        raise ValueError(f"지형 인자는 하나만 쓸 수 있다: {courses}")
    root = ET.fromstring(world_text)
    uris = [u for u in root.iter("uri") if (u.text or "").strip() == "model://go2"]
    _expect("model://go2 include 수", 1, len(uris))
    uris[0].text = "model://go2_legged"

    world = root.find("world")
    if max_step_size is not None:
        if not math.isfinite(max_step_size) or max_step_size <= 0:
            raise ValueError("max_step_size must be finite and positive")
        step = world.find("physics/max_step_size")
        _expect("physics max_step_size 수", True, step is not None)
        step.text = str(max_step_size)
    if sensor_profile not in ("full", "balanced"):
        raise ValueError(f"sensor_profile must be full or balanced: {sensor_profile}")
    if sensor_profile == "balanced":
        scene = world.find("scene")
        if scene is None:
            scene = ET.SubElement(world, "scene")
        shadows = scene.find("shadows")
        if shadows is None:
            shadows = ET.SubElement(scene, "shadows")
        shadows.text = "false"
        for shadow in world.findall("light/cast_shadows"):
            shadow.text = "false"
    if real_time_factor != 1.0:
        rtf = world.find("physics/real_time_factor")
        _expect("physics real_time_factor 수", True, rtf is not None)
        rtf.text = str(real_time_factor)
    if wrench:
        ET.SubElement(world, "plugin", filename=WRENCH_SYS, name="gz::sim::systems::ApplyLinkWrench")
    if contact:
        ET.SubElement(world, "plugin", filename=CONTACT_SYS, name="gz::sim::systems::Contact")
    if ramp_deg:
        include = next(i for i in world.findall("include") if i.find("uri") is uris[0])
        x, y, _z, *rest = include.find("pose").text.split()
        include.find("pose").text = " ".join([x, y, f"{ramp_spawn_z(ramp_deg):.8f}", *rest])
        th = math.radians(ramp_deg)
        zc = RAMP_SIZE / 2 * math.sin(th) + RAMP_T / 2 * math.cos(th)
        world.append(
            ET.fromstring(
                f'<model name="{RAMP_NAME}"><static>true</static><pose>{x} {y} {zc:.4f} 0 {-th:.8f} 0</pose>'
                f'<link name="link"><collision name="c"><geometry><box><size>{RAMP_SIZE} {RAMP_SIZE} {RAMP_T}</size></box>'
                f'</geometry></collision><visual name="v"><geometry><box><size>{RAMP_SIZE} {RAMP_SIZE} {RAMP_T}</size>'
                "</box></geometry></visual></link></model>"
            )
        )
    if slope_deg or stairs_h or pipes_d or plate_mu:  # 코스는 모두 스폰 x + SLOPE_ENTRY에서 시작
        include = next(i for i in world.findall("include") if i.find("uri") is uris[0])
        x0 = float(include.find("pose").text.split()[0]) + SLOPE_ENTRY
    if slope_deg:
        for name, pose, pitch, length in slope_boxes(x0, slope_deg, slope_len):
            world.append(_static_box(name, pose, pitch, (length, SLOPE_W, SLOPE_T)))
    if stairs_h:
        for name, pose, size_x in stairs_boxes(x0, stairs_h, stairs_n):
            world.append(_static_box(name, pose, 0.0, (size_x, SLOPE_W, stairs_h)))
    if pipes_d:  # 바닥에 누운 원기둥, 축 y(roll π/2)
        r = pipes_d / 2
        geo = f"<geometry><cylinder><radius>{r}</radius><length>{SLOPE_W}</length></cylinder></geometry>"
        for i, x in enumerate(pipe_xs(x0, pipes_n)):
            world.append(
                ET.fromstring(
                    f'<model name="walk_pipe_{i}"><static>true</static><pose>{x:.6f} 0 {r:.6f} {math.pi / 2:.8f} 0 0</pose>'
                    f'<link name="link"><collision name="c">{geo}</collision><visual name="v">{geo}</visual></link></model>'
                )
            )
    if plate_mu:
        world.append(_static_box("walk_plate", (x0 + PLATE_LEN / 2, 0.0, PLATE_T / 2), 0.0, (PLATE_LEN, SLOPE_W, PLATE_T), mu=plate_mu))
    return ET.tostring(root, encoding="unicode")


def bridge_entries(*, force: bool = False, contact_world: str | None = None) -> list:
    """ros_gz_bridge yaml 항목: /legged/<joint>(Float64) → /model/go2/legged/<joint>."""
    entries = [
        {
            "ros_topic_name": f"/legged/{j}",
            "gz_topic_name": f"/model/go2/legged/{j}",
            "ros_type_name": "std_msgs/msg/Float64",
            "gz_type_name": "gz.msgs.Double",
            "direction": "ROS_TO_GZ",
        }
        for j in JOINTS
    ]
    if force:
        entries += [
            {
                "ros_topic_name": ros_force_topic(j),
                "gz_topic_name": force_topic(j),
                "ros_type_name": "std_msgs/msg/Float64",
                "gz_type_name": "gz.msgs.Double",
                "direction": "ROS_TO_GZ",
            }
            for j in JOINTS
        ]
    if contact_world:
        entries += [
            {
                "ros_topic_name": contact_ros_topic(leg),
                "gz_topic_name": contact_gz_topic(contact_world, leg),
                "ros_type_name": "ros_gz_interfaces/msg/Contacts",
                "gz_type_name": "gz.msgs.Contacts",
                "direction": "GZ_TO_ROS",
            }
            for leg in LEGS
        ]
    return entries


def write_legged_assets(
    sim_share: str,
    world: str,
    mu: float = 0.8,
    p_gain: float = 120.0,
    d_gain: float = 2.0,
    *,
    force_ctrl: bool = False,
    foot_r: float = 0.0,
    wrench: bool = False,
    ramp_deg: float = 0.0,
    damping: float | None = None,
    slope_deg: float = 0.0,
    slope_len: float = 3.0,
    contact: bool = False,
    real_time_factor: float = 1.0,
    stairs_h: float = 0.0,
    stairs_n: int = 3,
    pipes_d: float = 0.0,
    pipes_n: int = 5,
    plate_mu: float = 0.0,
    payload_kg: float = 0.0,
    payload_xyz: tuple = (0.0, 0.0, 0.0),
    calf_min: float | None = None,
    odom_3d: bool = False,
    sensor_profile: str = "full",
    max_step_size: float | None = None,
) -> tuple:
    """변환한 모델·월드·브리지 yaml을 임시 dir에 쓰고 (world_file, bridge_yaml, models_dir)를 돌려준다.

    sim_share는 simulation 패키지 share(또는 소스) 경로. 변환을 먼저 해서 실패하면 임시 dir도 안 남는다.
    """
    import yaml  # 런치에서만 필요 — 모듈 import는 stdlib만으로 되게

    def read(*parts: str) -> str:
        with open(os.path.join(sim_share, *parts), encoding="utf-8") as f:
            return f.read()

    model_sdf = make_legged_model(
        read("models", "go2", "model.sdf"), mu, p_gain, d_gain, force_ctrl=force_ctrl, foot_r=foot_r, damping=damping, contact=contact,
        payload_kg=payload_kg, payload_xyz=payload_xyz, calf_min=calf_min, odom_3d=odom_3d, sensor_profile=sensor_profile,
    )
    world_sdf = make_legged_world(read("worlds", f"{world}.sdf"), wrench=wrench, ramp_deg=ramp_deg, slope_deg=slope_deg, slope_len=slope_len, contact=contact,
        real_time_factor=real_time_factor, stairs_h=stairs_h, stairs_n=stairs_n, pipes_d=pipes_d, pipes_n=pipes_n, plate_mu=plate_mu,
        sensor_profile=sensor_profile, max_step_size=max_step_size,
    )
    # ponytail: 실행마다 임시 dir 하나가 남는다(수십 KB). 거슬리면 런치 종료 핸들러에서 삭제
    out = tempfile.mkdtemp(prefix="go2_legged_")
    models_dir = os.path.join(out, "models")
    os.makedirs(os.path.join(models_dir, "go2_legged"))
    files = {
        os.path.join(models_dir, "go2_legged", "model.sdf"): model_sdf,
        os.path.join(models_dir, "go2_legged", "model.config"): MODEL_CONFIG,
        os.path.join(out, f"{world}.sdf"): world_sdf,
        os.path.join(out, "bridge.yaml"): yaml.safe_dump(bridge_entries(force=force_ctrl, contact_world=world if contact else None)),
    }
    for path, text in files.items():
        with open(path, "w", encoding="utf-8") as f:
            f.write(text)
    return os.path.join(out, f"{world}.sdf"), os.path.join(out, "bridge.yaml"), models_dir
