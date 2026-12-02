import json
import time
from types import SimpleNamespace

from rclpy.time import Time
import patrol_path.patrol_path_node as module
from patrol_path.route import PatrolRoute


def robot(tmp_path, monkeypatch):
    output = tmp_path / 'timing.json'
    monkeypatch.setattr(module, 'Path', lambda _: output)
    route = PatrolRoute([dict(name='Home', x=0, y=0, yaw=0)], repeat=False)
    bot = SimpleNamespace(_route=route, _pose=(.1, 0), _odom_time=Time(), _moving=False,
                          _started_at=time.monotonic()-160, _home_since=None, _elapsed=None,
                          _last_phase=None, now=Time(), messages=[])
    bot.get_clock = lambda: SimpleNamespace(now=lambda: bot.now)
    bot.get_parameter = lambda key: SimpleNamespace(value={'odom_timeout': 1., 'target_wall_seconds': 150.}[key])
    bot.get_logger = lambda: SimpleNamespace(info=lambda _: None)
    bot._goal_pub = SimpleNamespace(publish=lambda _: None)
    bot._status_pub = SimpleNamespace(publish=lambda msg: bot.messages.append(msg.data))
    return bot, output


def tick(bot, seconds, fresh=True):
    bot.now = Time(seconds=seconds)
    if fresh:
        bot._odom_time = bot.now
    module.PatrolPathNode._tick(bot)


def test_pass_through_home_is_not_completion(tmp_path, monkeypatch):
    bot, output = robot(tmp_path, monkeypatch)
    bot._moving = True
    tick(bot, 0)
    assert bot.messages[-1] == 'settling:Home'
    assert not json.loads(output.read_text())['completed']


def test_completion_needs_two_stationary_seconds_and_reports_missed_deadline(tmp_path, monkeypatch):
    bot, output = robot(tmp_path, monkeypatch)
    tick(bot, 0)
    tick(bot, 1.9)
    assert bot.messages[-1] == 'settling:Home'
    tick(bot, 2)
    report = json.loads(output.read_text())
    assert bot.messages[-1] == 'complete:Home'
    assert report['completed'] and not report['target_met']
    assert report['elapsed_wall_seconds'] >= 160


def test_sensor_gap_and_drift_require_settling_again(tmp_path, monkeypatch):
    bot, _ = robot(tmp_path, monkeypatch)
    tick(bot, 0)
    tick(bot, 2, fresh=False)
    assert bot.messages[-1] == 'waiting:odom' and bot._home_since is None
    tick(bot, 3)
    tick(bot, 5)
    assert bot.messages[-1] == 'complete:Home'
    bot._pose = (.8, 0)
    tick(bot, 5.5)
    assert bot.messages[-1] == 'settling:Home' and bot._elapsed is None
