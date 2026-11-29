"""보행 노드(walk_node·rl_node)와 fall_recovery 연동 규칙(ROS 없음).

- fall_resume: hold 뒤 fallen·recovering·failed를 본 다음의 recovered만 재개(fall_mode 무관).
- yields: fall_mode:=joint에서 fall_recovery가 /walk/joint_cmd를 맡는 상태면 보행 노드는 발행을 멈춘다.
- SelfRelease: fall_mode:=joint, 기울기 hold인데 fall_recovery가 전도로 보지 않았을 때 스스로 돌아왔는지.
"""

FALL_STATES = ("fallen", "recovering", "failed")


def fall_resume(status: str, fall_seen: bool) -> tuple:
    """hold 중 fall_recovery 상태 → (지금 재개, fall_seen). 센서 끊김 hold는 fall_recovery가 안 움직이므로 계속 hold."""
    if status in FALL_STATES:
        return False, True
    return status == "recovered" and fall_seen, fall_seen


def yields(fall_mode: str, status: str) -> bool:
    return fall_mode == "joint" and status in FALL_STATES


class SelfRelease:
    """기울기 < upright_deg·센서 신선이 hold_s 동안 끊김 없이 이어지면 True."""

    def __init__(self, upright_deg: float = 20.0, hold_s: float = 0.5) -> None:
        self.upright_deg = upright_deg
        self.hold_s = hold_s
        self._since = None

    def reset(self) -> None:
        self._since = None

    def update(self, t: float, tilt_deg: float, fresh: bool) -> bool:
        if not fresh or tilt_deg >= self.upright_deg:
            self._since = None
            return False
        if self._since is None:
            self._since = t
        return t - self._since >= self.hold_s
