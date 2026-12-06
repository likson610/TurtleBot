import glob
import os
import sys
import xml.etree.ElementTree as ET

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from wifi_model import load_walls, obstacle_losses

WORLDS = sorted(glob.glob(os.path.join(HERE, '*.sdf')))


def test_worlds_exist():
    names = {os.path.basename(path) for path in WORLDS}
    assert {'room.sdf', 'room2.sdf'} <= names


@pytest.mark.parametrize('path', WORLDS, ids=os.path.basename)
def test_world_is_valid_sdf(path):
    root = ET.parse(path).getroot()
    assert root.tag == 'sdf'
    assert root.find('world') is not None


@pytest.mark.parametrize('path', WORLDS, ids=os.path.basename)
def test_world_has_walls(path):
    walls, heights = load_walls(path, with_heights=True)

    assert len(walls) > 0
    assert len(walls) == len(heights)
    for _, _, _, half_x, half_y in walls:
        assert half_x > 0 and half_y > 0
    assert all(h > 0 for h in heights)
    assert any(loss == 5.0 for loss in obstacle_losses(heights))
