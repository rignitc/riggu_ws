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

"""Static checks: explorer.yaml, the pad section, explore.launch.py wiring."""

import importlib.util
from pathlib import Path
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
import pytest
import yaml

PKG = Path(__file__).resolve().parents[1]
JOY_YAML = Path(get_package_share_directory('riggu_teleop')) / 'config' / 'joy_generic.yaml'
NAV2_YAML = Path(get_package_share_directory('riggu_navigation')) / 'config' / 'nav2_params.yaml'


def load(path):
    """Read a yaml file."""
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f)


def launch_module():
    """Import explore.launch.py from the source tree."""
    spec = importlib.util.spec_from_file_location('explore', PKG / 'launch' / 'explore.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def explorer():
    """Return the explorer ros__parameters."""
    return load(PKG / 'config' / 'explorer.yaml')['explorer']['ros__parameters']


def declared_params():
    """Parameter names the node declares (explorer_node.cpp)."""
    text = (PKG / 'src' / 'explorer_node.cpp').read_text()
    return set(re.findall(r'declare_parameter\(\s*"(\w+)"', text))


def test_yaml_matches_the_node(explorer):
    """Every yaml key is declared by the node, and every node parameter is in a yaml."""
    pad = load(JOY_YAML)['explorer']['ros__parameters']
    assert set(explorer) | set(pad) == declared_params()
    assert not set(explorer) & set(pad), 'pad keys belong in joy_generic.yaml only'


def test_frames_and_topics(explorer):
    assert (explorer['global_frame'], explorer['robot_frame']) == ('map', 'base_footprint')
    assert explorer['map_topic'] == '/map'
    assert explorer['costmap_topic'] == '/global_costmap/costmap_raw'
    assert explorer['controller'] == 'diff_drive_controller'


def test_safety_defaults(explorer):
    """Unbounded by default, but always time-limited, armed-only, returning and saving."""
    assert explorer['require_armed'] is True
    assert 0 < explorer['time_limit'] <= 3600
    assert explorer['max_radius'] == 0.0 and explorer['bounds_file'] == ''
    assert explorer['return_to_start'] is True
    assert explorer['map_dir'] == '' and explorer['map_name'] == ''


def test_search_sizes(explorer):
    """Sizes fit the 5 cm grid and the global costmap's inflation."""
    nav2 = load(NAV2_YAML)['global_costmap']['global_costmap']['ros__parameters']
    res = nav2['resolution']
    assert nav2['track_unknown_space'] is True  # unknown must not look free to the wavefront
    assert explorer['min_frontier_size'] >= 2 * res
    assert res <= explorer['goal_search_radius'] < nav2['inflation_layer']['inflation_radius']
    assert explorer['blacklist_radius'] > explorer['goal_search_radius']
    assert explorer['max_cost'] == 253  # nav2 INSCRIBED_INFLATED_OBSTACLE
    assert explorer['replan_period'] < explorer['progress_timeout']
    assert explorer['no_frontier_confirmations'] >= 2


def test_save_thresholds_match_save_map_sh(explorer):
    script = (PKG.parents[1] / 'scripts' / 'save_map.sh')
    if not script.exists():
        pytest.skip('not in the source tree')
    text = script.read_text()
    assert f"free_thresh_default:={explorer['save_free_thresh']}" in text
    assert f"occupied_thresh_default:={explorer['save_occupied_thresh']}" in text


def test_launch_wiring():
    """Nav2 with SLAM, a bond-less map_saver, the pad file for the explorer."""
    text = (PKG / 'launch' / 'explore.launch.py').read_text()
    assert "'slam': 'true'" in text
    assert "name='map_saver'" in text and "'node_names': ['map_saver']" in text
    assert text.count("'autostart': True") == text.count("'bond_timeout': 0.0") == 1
    assert "'bond_heartbeat_period': 0.0" in text
    assert "LaunchConfiguration('joy_config')" in text


def test_launch_overrides_only_when_set():
    context = LaunchContext()
    context.launch_configurations.update({
        'max_radius': '3', 'bounds_file': '', 'map_name': 'room', 'map_dir': '',
        'time_limit': ''})
    assert launch_module().overrides(context) == {'max_radius': 3.0, 'map_name': 'room'}
