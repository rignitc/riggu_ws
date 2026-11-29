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

"""Read config/robot.yaml and derive shapes that launch files share (footprint)."""

import yaml


def load(path):
    """Return robot.yaml as a dict of {group: {key: {value, source, ...}}}."""
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f)


def value(robot, group, key):
    """Return robot[group][key]['value']."""
    return robot[group][key]['value']


def footprint(robot, margin=0.0, ahead=0.0, behind=0.0, side=0.0):
    """
    Return the polygon around chassis and wheels in the base_footprint frame, axle at x = 0.

    margin grows it on every side; ahead/behind/side grow it further at the front,
    the rear and both sides. Points are [x, y], counter-clockwise from front left.
    """
    front = max(value(robot, 'chassis', 'axle_from_front'), value(robot, 'wheel', 'radius'))
    rear = value(robot, 'chassis', 'axle_from_front') - value(robot, 'chassis', 'length')
    half = max(value(robot, 'chassis', 'width') / 2.0,
               value(robot, 'wheel', 'separation') / 2.0 + value(robot, 'wheel', 'width') / 2.0)
    front += margin + ahead
    rear -= margin + behind
    half += margin + side
    return [[front, half], [rear, half], [rear, -half], [front, -half]]


def polygon_string(points):
    """Format points as the '[[x, y], ...]' string Nav2 footprint params take."""
    return '[' + ', '.join(f'[{x:.4f}, {y:.4f}]' for x, y in points) + ']'
