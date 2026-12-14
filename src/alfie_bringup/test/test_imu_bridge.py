"""Which back-board IMU samples imu_bridge republishes (no ROS graph needed)."""
from alfie_msgs.msg import ImuState

from alfie_bringup.imu_bridge import imu_valid


def _imu(q=(0.0, 0.0, 0.0, 1.0), accel=(0.1, -0.2, 9.8)):
    g = ImuState()
    g.orientation_x, g.orientation_y, g.orientation_z, g.orientation_w = q
    (g.linear_acceleration_x, g.linear_acceleration_y,
     g.linear_acceleration_z) = accel
    return g


def test_real_sample_is_valid():
    assert imu_valid(_imu())
    assert imu_valid(_imu(q=(0.5, -0.5, 0.5, 0.5)))


def test_all_zero_block_is_dropped():
    # What the back board sends with no BNO085 data (2026-12-09 after a reboot).
    assert not imu_valid(_imu(q=(0.0, 0.0, 0.0, 0.0), accel=(0.0, 0.0, 0.0)))


def test_identity_quaternion_without_acceleration_is_dropped():
    # Older firmware: identity quaternion from the constructor, sensor dead.
    assert not imu_valid(_imu(accel=(0.0, 0.0, 0.0)))


def test_zero_quaternion_is_dropped_even_with_acceleration():
    assert not imu_valid(_imu(q=(0.0, 0.0, 0.0, 0.0)))
