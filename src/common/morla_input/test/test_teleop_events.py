import json
import sys
from types import ModuleType, SimpleNamespace

from morla_input.quest_snapshot import QuestSnapshotPublisher


def _import_quest3_udp_mocap():
    try:
        from morla_input.quest3_udp_mocap import Quest3UDPMocap
        return Quest3UDPMocap
    except ModuleNotFoundError as exc:
        if exc.name not in {
            "rclpy", "geometry_msgs", "sensor_msgs",
            "visualization_msgs", "builtin_interfaces", "std_msgs",
        }:
            raise

    class _Msg:
        def __init__(self, **kwargs):
            for key, value in kwargs.items():
                setattr(self, key, value)

    class _Joy(_Msg):
        def __init__(self, **kwargs):
            self.header = SimpleNamespace(stamp=None, frame_id="")
            self.axes = []
            self.buttons = []
            super().__init__(**kwargs)

    class _EnumProxy:
        def __getattr__(self, name):
            return name

    def _pkg(name, **attrs):
        mod = ModuleType(name)
        for key, value in attrs.items():
            setattr(mod, key, value)
        return mod

    stubs = {
        "rclpy": _pkg("rclpy", ok=lambda: False, init=lambda **_: None, spin=lambda *_: None, try_shutdown=lambda: None),
        "rclpy.node": _pkg("rclpy.node", Node=type("Node", (), {})),
        "rclpy.qos": _pkg(
            "rclpy.qos",
            DurabilityPolicy=_EnumProxy(),
            HistoryPolicy=_EnumProxy(),
            ReliabilityPolicy=_EnumProxy(),
            QoSProfile=_Msg,
        ),
        "geometry_msgs": _pkg("geometry_msgs"),
        "geometry_msgs.msg": _pkg("geometry_msgs.msg", Pose=_Msg, Point=_Msg, Quaternion=_Msg, PoseStamped=_Msg, PoseArray=_Msg),
        "sensor_msgs": _pkg("sensor_msgs"),
        "sensor_msgs.msg": _pkg("sensor_msgs.msg", Joy=_Joy),
        "visualization_msgs": _pkg("visualization_msgs"),
        "visualization_msgs.msg": _pkg("visualization_msgs.msg", Marker=_Msg, MarkerArray=_Msg),
        "builtin_interfaces": _pkg("builtin_interfaces"),
        "builtin_interfaces.msg": _pkg("builtin_interfaces.msg", Time=lambda: SimpleNamespace(sec=0, nanosec=0)),
        "std_msgs": _pkg("std_msgs"),
        "std_msgs.msg": _pkg("std_msgs.msg", Bool=_Msg, String=lambda data="": SimpleNamespace(data=data)),
    }
    previous = {name: sys.modules.get(name) for name in stubs}
    try:
        sys.modules.update(stubs)
        from morla_input.quest3_udp_mocap import Quest3UDPMocap
        return Quest3UDPMocap
    finally:
        for name, old in previous.items():
            if old is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = old


Quest3UDPMocap = _import_quest3_udp_mocap()


class Pub(list):
    def publish(self, message):
        self.append(json.loads(message.data))


def test_events_are_published_per_side_with_their_own_sequence():
    node = SimpleNamespace(
        _teleop_events_enabled=True, _teleop_epoch='epoch-1',
        _teleop_snapshots=QuestSnapshotPublisher(),
        coordinate_basis_id='unity_left_handed_v1',
        _teleop_events_pub={'left': Pub(), 'right': Pub()})
    pose=[0.,0.,0.,0.,0.,0.,1.]
    Quest3UDPMocap._publish_teleop_event(node, 'left', 'pose', 'controller', 'f', pose, 1.0)
    Quest3UDPMocap._publish_teleop_event(node, 'right', 'pose', 'controller', 'f', pose, 1.0)
    Quest3UDPMocap._publish_teleop_event(node, 'left', 'controller_state', 'controller', 'f',
        {'trigger':0.,'grip':.8,'axes':[0.,0.],'buttons':[0]*6}, 1.0)
    left = node._teleop_events_pub['left']
    right = node._teleop_events_pub['right']
    assert [row['sequence'] for row in left] == [1, 2]
    assert [row['sequence'] for row in right] == [1]
    assert [row['side'] for row in left] == ['left', 'left'] and right[0]['side'] == 'right'
    assert left[0]['epoch'] == right[0]['epoch'] == 'epoch-1'
    assert {row['version'] for row in left + right} == {3}
    assert 'pose' in left[-1]['fields'] and 'controller_state' in left[-1]['fields']
    assert {row['basis'] for row in left + right} == {'unity_left_handed_v1'}


def test_events_stay_off_unless_enabled_and_side_is_known():
    node = SimpleNamespace(
        _teleop_events_enabled=True, _teleop_epoch='epoch-1',
        _teleop_snapshots=QuestSnapshotPublisher(),
        coordinate_basis_id='unity_left_handed_v1',
        _teleop_events_pub={'left': Pub(), 'right': Pub()})
    Quest3UDPMocap._publish_teleop_event(node, 'middle', 'pose', 'hand', 'f', [0]*7, 1.0)
    assert not node._teleop_events_pub['left'] and not node._teleop_events_pub['right']
    node._teleop_events_enabled = False
    Quest3UDPMocap._publish_teleop_event(node, 'left', 'pose', 'hand', 'f', [0]*7, 1.0)
    assert not node._teleop_events_pub['left']


def controller_node():
    """A node stub whose publishers record raw ROS messages."""
    joy = {'left': [], 'right': []}
    node = SimpleNamespace(
        _teleop_events_enabled=True, _teleop_epoch='epoch-1',
        _teleop_snapshots=QuestSnapshotPublisher(),
        coordinate_basis_id='unity_left_handed_v1',
        _teleop_events_pub={'left': Pub(), 'right': Pub()},
        joy_pub_left=SimpleNamespace(publish=joy['left'].append),
        joy_pub_right=SimpleNamespace(publish=joy['right'].append),
        _pose_frame_id=lambda: 'quest_world')
    node._float_to_ros_time = lambda t: Quest3UDPMocap._float_to_ros_time(node, t)
    node._publish_teleop_event = (
        lambda *args: Quest3UDPMocap._publish_teleop_event(node, *args))
    return node, joy


def test_controller_state_event_is_json_serializable():
    """rclpy returns int32[] as array.array; it must not reach json.dumps.

    A non-serializable row raises inside the TCP read loop, which closes the
    whole socket — the headset then reports that the host is not listening.
    """
    node, joy = controller_node()
    node._publish_teleop_event('right','pose','controller','quest_world',[0.,0.,0.,0.,0.,0.,1.],100.)
    Quest3UDPMocap._process_buttons_line(
        node, 'Right buttons:, 0.5, 0.8, 0.1, -0.2, 5', 100.0)
    assert list(joy['right'][0].buttons) == [1, 0, 1, 0, 0, 0]
    rows = node._teleop_events_pub['right']
    assert len(rows) == 2 and rows[-1]['kind'] == 'snapshot'
    values = rows[-1]['fields']['controller_state']['values']
    assert values['buttons'] == [1, 0, 1, 0, 0, 0]
    assert (values['trigger'], values['grip']) == (0.5, 0.8)
    assert values['axes'] == [0.1, -0.2]
    assert type(values['buttons'][0]) is int


def test_other_controller_pose_identity_is_available_for_operator_keys_only():
    calls=[]
    node=SimpleNamespace(both=False,arm_side='right',_teleop_events_enabled=True,
        _fps=SimpleNamespace(tick=lambda:90.,should_print=lambda:False),
        _parse_pose7=lambda line:([0.,0.,0.],[0.,0.,0.,1.]),
        _unity_to_out=lambda *args:args,
        _publish_side_pose=lambda *args,**kwargs:calls.append((args,kwargs)))
    Quest3UDPMocap.process_line(node,'Left controller: 0,0,0,0,0,0,1',1.)
    assert len(calls)==1 and calls[0][0][0]=='left' and calls[0][1]=={'operator_only':True}
