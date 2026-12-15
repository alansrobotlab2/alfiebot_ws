"""VR targets follow the limp arms during an e-stop, so a reset doesn't snap them."""
import threading
from unittest.mock import MagicMock

from alfie_vr.alfie_teleop_vr import AlfieTeleopVRNode as Teleop


def _tick(estop):
    node = MagicMock()
    node.cmd_lock = threading.RLock()
    node.last_tick = None
    node.estop_active = estop
    node.mode = 'TELEOP'
    node.vr_monitor.get_latest_goals.return_value = {
        'left': None, 'right': None, 'headset': None}
    Teleop.control_tick(node)
    return node


def test_targets_follow_the_measured_pose_while_stopped():
    node = _tick(estop=True)
    node._hold_current_pose.assert_called_once_with(node.get_robot_state.return_value)
    node._apply_vr_input.assert_not_called()


def test_vr_input_drives_when_not_stopped():
    node = _tick(estop=False)
    node._hold_current_pose.assert_not_called()
    node._apply_vr_input.assert_called_once()
