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

"""riggu_description.robot: footprint from robot.yaml."""

from pathlib import Path

import pytest
from riggu_description import robot as robot_yaml
import yaml

PKG = Path(__file__).resolve().parents[1]

ROBOT = yaml.safe_load((PKG / 'config' / 'robot.yaml').read_text())


def extent(poly):
    xs, ys = [p[0] for p in poly], [p[1] for p in poly]
    return max(xs), min(xs), max(ys), min(ys)


def test_footprint_encloses_chassis_and_wheels():
    front, rear, left, right = extent(robot_yaml.footprint(ROBOT))
    wheel_y = ROBOT['wheel']['separation']['value'] / 2 + ROBOT['wheel']['width']['value'] / 2
    assert left == pytest.approx(-right)
    assert left >= wheel_y and left >= ROBOT['chassis']['width']['value'] / 2
    assert front >= ROBOT['wheel']['radius']['value']  # axle at x = 0, near the front
    assert front - rear == pytest.approx(ROBOT['chassis']['length']['value'])


def test_footprint_grows():
    base = extent(robot_yaml.footprint(ROBOT))
    grown = extent(robot_yaml.footprint(ROBOT, 0.05, ahead=0.1, behind=0.2, side=0.3))
    assert grown[0] == pytest.approx(base[0] + 0.15)
    assert grown[1] == pytest.approx(base[1] - 0.25)
    assert grown[2] == pytest.approx(base[2] + 0.35)
    assert grown[3] == pytest.approx(base[3] - 0.35)


def test_polygon_string_is_yaml():
    poly = robot_yaml.footprint(ROBOT)
    flat = [v for point in yaml.safe_load(robot_yaml.polygon_string(poly)) for v in point]
    assert flat == pytest.approx([v for point in poly for v in point], abs=1e-4)
