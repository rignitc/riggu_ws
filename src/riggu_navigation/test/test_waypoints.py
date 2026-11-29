# Copyright 2026 Tarun Tom
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""scripts/waypoints.py: YAML parsing, poses, command line; the sim tour is on free space."""

import importlib.util
import math
from pathlib import Path

import pytest
import yaml

PKG = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('waypoints', PKG / 'scripts' / 'waypoints.py')
waypoints = importlib.util.module_from_spec(spec)
spec.loader.exec_module(waypoints)


def write(tmp_path, doc):
    path = tmp_path / 'w.yaml'
    path.write_text(yaml.safe_dump(doc))
    return path


def test_load_defaults(tmp_path):
    frame, loop, poses = waypoints.load_waypoints(write(tmp_path, {'poses': [[1, 2, 0.5]]}))
    assert (frame, loop, poses) == ('map', False, [(1.0, 2.0, 0.5)])


def test_load_loop_and_frame(tmp_path):
    path = write(tmp_path, {'frame_id': 'odom', 'loop': True, 'poses': [[0, 0, 0], [1, 0, 3]]})
    assert waypoints.load_waypoints(path)[:2] == ('odom', True)


@pytest.mark.parametrize('doc', [{}, {'poses': []}, {'poses': [[1, 2]]}, {'poses': [5]}])
def test_load_rejects_bad_files(tmp_path, doc):
    with pytest.raises(ValueError):
        waypoints.load_waypoints(write(tmp_path, doc))


def test_quaternion():
    z, w = waypoints.quaternion_z_w(math.pi / 2)
    assert (z, w) == pytest.approx((math.sqrt(0.5), math.sqrt(0.5)))
    assert waypoints.quaternion_z_w(0.0) == (0.0, 1.0)


def test_args():
    args = waypoints.parse_args(['tour.yaml', '--loop', '--localizer', 'slam_toolbox'])
    assert (args.file, args.loop, args.localizer) == ('tour.yaml', True, 'slam_toolbox')
    assert waypoints.parse_args(['t.yaml']).localizer == 'amcl'


def test_house_tour_is_on_free_space():
    """Every pose of config/waypoints_house.yaml has >= 0.3 m clearance on maps/house."""
    meta = yaml.safe_load((PKG / 'maps' / 'house.yaml').read_text())
    with open(PKG / 'maps' / meta['image'], 'rb') as f:
        assert f.readline().strip() == b'P5'
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        width, height = (int(v) for v in line.split())
        f.readline()
        pixels = f.read()
    res, (ox, oy, _) = meta['resolution'], meta['origin']
    below = (1.0 - meta['occupied_thresh']) * 255
    reach = int(0.3 / res)
    frame, _, poses = waypoints.load_waypoints(PKG / 'config' / 'waypoints_house.yaml')
    assert frame == 'map' and len(poses) >= 3
    for x, y, _ in poses:
        i0, j0 = int((x - ox) / res), int((y - oy) / res)
        assert 0 <= i0 < width and 0 <= j0 < height
        for di in range(-reach, reach + 1):
            for dj in range(-reach, reach + 1):
                if math.hypot(di, dj) > reach:
                    continue
                i, j = i0 + di, j0 + dj
                assert pixels[(height - 1 - j) * width + i] >= below, (x, y)
