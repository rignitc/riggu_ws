"""Files `riggu new` writes. Placeholders: {pkg}, {year}, {author}, {email}, {description}."""

LICENSE = """\
# Copyright {year} {author}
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
"""

PACKAGE_XML = """\
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>{pkg}</name>
  <version>0.1.0</version>
  <description>{description}</description>
  <maintainer email="{email}">{author}</maintainer>
  <license>Apache-2.0</license>

  <buildtool_depend>ament_cmake</buildtool_depend>

  <exec_depend>launch</exec_depend>
  <exec_depend>launch_ros</exec_depend>
{python_deps}
  <test_depend>ament_lint_auto</test_depend>
  <test_depend>ament_lint_common</test_depend>
{python_test_deps}
  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
"""

PYTHON_DEPS = """\
  <exec_depend>rclpy</exec_depend>
  <exec_depend>std_msgs</exec_depend>
"""

PYTHON_TEST_DEPS = """\
  <test_depend>ament_cmake_pytest</test_depend>
"""

CMAKE = """\
cmake_minimum_required(VERSION 3.8)
project({pkg} NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${{PROJECT_NAME}})
{python_install}
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
{python_tests}endif()

ament_package()
"""

PYTHON_INSTALL = """\
install(PROGRAMS {pkg}/{pkg}_node.py
  DESTINATION lib/${{PROJECT_NAME}}
  RENAME {pkg}_node)
"""

PYTHON_TESTS = """
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_{pkg} test/test_{pkg}.py)
"""

CONFIG = """\
# {pkg} parameters. Launch files hold only arguments and wiring (src/CLAUDE.md).
{node}:
  ros__parameters:
{params}"""

LAUNCH = '''\
{license}
"""{description} Launch: ros2 launch {pkg} {pkg}.launch.py."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
{node_import}from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Build the launch description."""
    config = PathJoinSubstitution([FindPackageShare('{pkg}'), 'config', '{pkg}.yaml'])
    use_sim_time = {{'use_sim_time': LaunchConfiguration('use_sim_time')}}

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('config', default_value=config),
{nodes}    ])
'''

LAUNCH_NODE = """\
        Node(package='{pkg}', executable='{pkg}_node', name='{pkg}',
             parameters=[LaunchConfiguration('config'), use_sim_time], output='screen'),
"""

LAUNCH_NO_NODE = """\
        # Add Node(...) actions here, with parameters=[LaunchConfiguration('config'),
        # use_sim_time]. Pass use_sim_time to every node and included launch.
"""

NODE = '''\
#!/usr/bin/env python3
{license}
"""
{description}

Publishes `~/hello` (std_msgs/String) at `rate` Hz. The message logic is the plain class
Greeter, tested without ROS in test/test_{pkg}.py.
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class Greeter:
    """Numbered greetings."""

    def __init__(self, prefix):
        self.prefix = prefix
        self.count = 0

    def next(self):
        """Return the next message text."""
        self.count += 1
        return f'{{self.prefix}} {{self.count}}'


class {cls}(Node):
    """Timer -> ~/hello."""

    def __init__(self):
        super().__init__('{pkg}')
        rate = self.declare_parameter('rate', 1.0).value
        self.greeter = Greeter(self.declare_parameter('prefix', 'hello').value)
        self.pub = self.create_publisher(String, '~/hello', 10)
        self.create_timer(1.0 / rate, self.tick)

    def tick(self):
        """Publish one greeting."""
        self.pub.publish(String(data=self.greeter.next()))


def main():
    """Run the node."""
    rclpy.init()
    node = {cls}()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
'''

TEST = '''\
{license}
"""Greeter logic of {pkg}_node, without ROS."""

import importlib.util
from pathlib import Path

PKG = Path(__file__).resolve().parents[1] / '{pkg}'


def load(name):
    """Import {pkg}/<name>.py from the source tree."""
    spec = importlib.util.spec_from_file_location(name, PKG / f'{{name}}.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_greeter_counts():
    greeter = load('{pkg}_node').Greeter('hi')
    assert greeter.next() == 'hi 1'
    assert greeter.next() == 'hi 2'
'''

README = """\
# {pkg}

{description}

| File | Purpose |
|---|---|
| `launch/{pkg}.launch.py` | Entry point. Args: `use_sim_time`, `config` |
| `config/{pkg}.yaml` | Parameters |
{python_rows}| `test/` | ament linters{python_test_note} |

```bash
riggu build {pkg} && riggu test {pkg}
ros2 launch {pkg} {pkg}.launch.py
```
"""

PYTHON_ROWS = """\
| `{pkg}/{pkg}_node.py` | Node `{pkg}_node`: publishes `~/hello` (`std_msgs/String`) at `rate` Hz |
"""

CLAUDE = """\
# {pkg}

- Follow `src/CLAUDE.md`: parameters in `config/*.yaml`, launch files only wire, every launch
  declares `use_sim_time` and passes it down, runtime deps in `package.xml`.
- Keep `colcon test` green (`riggu test {pkg}`).
"""
