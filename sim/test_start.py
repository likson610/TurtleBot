import os
import sys
from pathlib import Path

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from start import frontier_standoff, lidar_model_sdf, parse_args, slam_params

SNIPPET = '''<sensor name="hls_lfcd_lds" type="gpu_lidar">
  <lidar>
    <scan><horizontal><samples>360</samples></horizontal></scan>
    <range>
      <min>0.120000</min>
      <max>3.5</max>
      <resolution>0.015000</resolution>
    </range>
  </lidar>
</sensor>'''

TB3_MODEL = Path('/opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf')


def test_lidar_model_sdf_sets_max_range_only():
    out = lidar_model_sdf(SNIPPET, 1.0)
    assert '<max>1.0</max>' in out
    assert '<max>3.5</max>' not in out
    assert '<min>0.120000</min>' in out


def test_lidar_model_sdf_rejects_unknown_model():
    with pytest.raises(RuntimeError):
        lidar_model_sdf('<sdf><model/></sdf>', 1.0)


@pytest.mark.skipif(not TB3_MODEL.is_file(), reason='turtlebot3_gazebo not installed')
def test_lidar_model_sdf_on_installed_burger():
    out = lidar_model_sdf(TB3_MODEL.read_text(encoding='utf-8'), 1.0)
    assert out.count('<max>1.0</max>') == 1


def test_default_lidar_range_is_2m():
    assert parse_args([]).lidar_range == 2.0
    assert parse_args(['--lidar-range', '3.5']).lidar_range == 3.5


def test_slam_uses_raw_scan_and_lidar_range():
    # fake finite readings for no-return rays break Karto scan matching (it matches unfiltered
    # points), so SLAM reads the raw /scan; free space comes from free_space_map instead
    params = slam_params(parse_args([]))
    assert params['scan_topic'] == '/scan'
    assert params['max_laser_range'] == pytest.approx(2.0)
    assert slam_params(parse_args(['--lidar-range', '3.5']))['max_laser_range'] == pytest.approx(3.5)


def test_frontier_standoff_fits_inside_lidar_range():
    assert frontier_standoff(1.0) == pytest.approx(0.5)
    assert frontier_standoff(3.5) == pytest.approx(1.0)
