"""Stereo baseline from the URDF."""
import os
import textwrap

import pytest

from alfie_depth import urdf_geometry as ug

REPO_URDF = os.path.join(os.path.dirname(__file__), '..', '..', 'alfie_urdf', 'urdf',
                         'alfiebot.urdf')


def test_alfiebot_urdf_baseline():
    # alfiebot-sim CAD: optical frames +/- 29.6 mm on stereo_camera_link
    assert ug.stereo_baseline_m(REPO_URDF) == pytest.approx(0.0592, abs=1e-6)


def test_baseline_through_a_chain_of_fixed_joints(tmp_path):
    urdf = tmp_path / 'r.urdf'
    urdf.write_text(textwrap.dedent("""\
        <robot name="r">
          <link name="head"/><link name="cam"/><link name="mid"/>
          <link name="left_camera_optical_frame"/><link name="right_camera_optical_frame"/>
          <joint name="a" type="fixed"><parent link="head"/><child link="cam"/>
            <origin xyz="1 2 3" rpy="0.3 -0.2 1.1"/></joint>
          <joint name="b" type="fixed"><parent link="cam"/><child link="mid"/>
            <origin xyz="0 0.01 0" rpy="0 0 1.5707963"/></joint>
          <joint name="l" type="fixed"><parent link="cam"/>
            <child link="left_camera_optical_frame"/><origin xyz="0 0.03 0"/></joint>
          <joint name="r" type="fixed"><parent link="mid"/>
            <child link="right_camera_optical_frame"/><origin xyz="0.04 0 0"/></joint>
        </robot>"""))
    # right = (0, 0.01, 0) + Rz(90)(0.04, 0, 0) = (0, 0.05, 0) in cam; left (0, 0.03, 0)
    assert ug.stereo_baseline_m(str(urdf)) == pytest.approx(0.02, abs=1e-6)


def test_frames_on_different_bodies_give_none(tmp_path):
    urdf = tmp_path / 'r.urdf'
    urdf.write_text("""<robot name="r"><link name="a"/><link name="b"/>
        <link name="left_camera_optical_frame"/><link name="right_camera_optical_frame"/>
        <joint name="l" type="fixed"><parent link="a"/><child link="left_camera_optical_frame"/></joint>
        <joint name="r" type="fixed"><parent link="b"/><child link="right_camera_optical_frame"/></joint>
        </robot>""")
    assert ug.stereo_baseline_m(str(urdf)) is None
