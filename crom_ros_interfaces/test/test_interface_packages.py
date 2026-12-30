# Copyright 2026 Intelligent Robotics Lab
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

"""D-194: the types of the ROS 2 interfaces from one package, and crom_interface_package()."""

import os
import pathlib
import subprocess
import textwrap

import pytest

COVERED = [
    'action_msgs', 'builtin_interfaces', 'composition_interfaces', 'diagnostic_msgs',
    'example_interfaces', 'geometry_msgs', 'lifecycle_msgs', 'nav_msgs', 'rcl_interfaces',
    'rosgraph_msgs', 'sensor_msgs', 'service_msgs', 'shape_msgs', 'statistics_msgs', 'std_msgs',
    'std_srvs', 'stereo_msgs', 'tf2_msgs', 'trajectory_msgs', 'type_description_interfaces',
    'unique_identifier_msgs', 'visualization_msgs',
]


def cmake(source, build, *args, prefix_path=()):
    """Configures (and with args, builds or installs) a project; its result and its output."""
    paths = [*prefix_path, *os.environ.get('CMAKE_PREFIX_PATH', '').split(os.pathsep)]
    env = dict(os.environ, CMAKE_PREFIX_PATH=os.pathsep.join(p for p in paths if p))
    ament = [*prefix_path, *os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep)]
    env['AMENT_PREFIX_PATH'] = os.pathsep.join(p for p in ament if p)
    command = args or ('cmake', '-S', str(source), '-B', str(build))
    done = subprocess.run(command, env=env, capture_output=True, text=True, timeout=600)
    return done.returncode, done.stdout + done.stderr


def project(dir, cmakelists, files=None):
    dir.mkdir(parents=True, exist_ok=True)
    (dir / 'CMakeLists.txt').write_text(textwrap.dedent(cmakelists))
    for name, text in (files or {}).items():
        (dir / name).parent.mkdir(parents=True, exist_ok=True)
        (dir / name).write_text(textwrap.dedent(text).lstrip())
    return dir


def test_one_package_gives_every_target_and_crate(tmp_path):
    report = tmp_path / 'found.txt'
    source = project(tmp_path / 'user', f"""
        cmake_minimum_required(VERSION 3.16)
        project(user NONE)
        find_package(crom_ros_interfaces REQUIRED)
        set(out "")
        foreach(p {' '.join(COVERED)})
          if(TARGET crom::${{p}})
            string(APPEND out "target ${{p}}\\n")
          endif()
        endforeach()
        get_property(crates GLOBAL PROPERTY CROM_INTERFACE_CRATES)
        foreach(c ${{crates}})
          string(APPEND out "crate ${{c}}\\n")
        endforeach()
        file(WRITE "{report}" "${{out}}")
        """)
    code, output = cmake(source, tmp_path / 'build')
    assert code == 0, output
    lines = report.read_text().splitlines()
    assert sorted(line.split()[1] for line in lines if line.startswith('target')) == sorted(COVERED)
    crates = dict(line.split()[1].split('=', 1) for line in lines if line.startswith('crate'))
    assert sorted(crates) == sorted(f'crom_{p}' for p in COVERED)
    for name, path in crates.items():
        manifest = pathlib.Path(path) / 'Cargo.toml'
        assert f'name = "{name}"' in manifest.read_text(), manifest


def own_package(dir, name, message, depends, find=''):
    return project(dir, f"""
        cmake_minimum_required(VERSION 3.16)
        project({name} NONE)
        find_package(ament_cmake REQUIRED)
        find_package(crom_idl REQUIRED)
        {find}
        crom_interface_package(${{PROJECT_NAME}} DEPENDS {depends})
        install(DIRECTORY msg DESTINATION share/${{PROJECT_NAME}})
        ament_package()
        """, {'msg/' + message[0]: message[1], 'package.xml': f"""
        <?xml version="1.0"?>
        <package format="3">
          <name>{name}</name>
          <version>0.0.1</version>
          <description>test</description>
          <maintainer email="t@example.com">t</maintainer>
          <license>Apache-2.0</license>
          <buildtool_depend>ament_cmake</buildtool_depend>
          <export><build_type>ament_cmake</build_type></export>
        </package>
        """})


def test_an_own_package_contains_the_types_of_another_own_package(tmp_path):
    prefix = tmp_path / 'install'
    first = own_package(tmp_path / 'my_first_msgs', 'my_first_msgs',
                        ('Reading.msg', 'std_msgs/Header header\nint32 value\n'),
                        # Every package whose types it contains, also within others.
                        'std_msgs builtin_interfaces')
    build = tmp_path / 'build_first'
    for step in ((), ('cmake', '--build', str(build)), ('cmake', '--install', str(build), '--prefix', str(prefix))):
        code, output = cmake(first, build, *step) if step else cmake(first, build)
        assert code == 0, output
    second = own_package(tmp_path / 'my_second_msgs', 'my_second_msgs',
                         ('Pair.msg', 'my_first_msgs/Reading a\nmy_first_msgs/Reading b\n'),
                         'my_first_msgs std_msgs builtin_interfaces',
                         find='find_package(my_first_msgs REQUIRED)')
    code, output = cmake(second, tmp_path / 'build_second', prefix_path=[str(prefix)])
    assert code == 0, output
    code, output = cmake(second, tmp_path / 'build_second', 'cmake', '--build', str(tmp_path / 'build_second'),
                         prefix_path=[str(prefix)])
    assert code == 0, output
    header = tmp_path / 'build_second' / 'crom_interfaces' / 'cpp' / 'crom' / 'my_second_msgs' / 'msg' / 'pair.hpp'
    assert header.exists(), output


@pytest.mark.parametrize('calls,said', [
    # Several calls in one project, the second missing what its types contain.
    ('crom_interface_package(builtin_interfaces)\ncrom_interface_package(std_msgs)',
     "its types contain types of 'builtin_interfaces'"),
    # One that names a package its types do not contain.
    ('crom_interface_package(builtin_interfaces)\n'
     'crom_interface_package(std_msgs DEPENDS builtin_interfaces unique_identifier_msgs)',
     "no type of it contains a type of 'unique_identifier_msgs'"),
])
def test_depends_is_exact_with_several_calls(tmp_path, calls, said):
    source = project(tmp_path / 'p', """
        cmake_minimum_required(VERSION 3.16)
        project(several_calls NONE)
        find_package(ament_cmake REQUIRED)
        find_package(crom_idl REQUIRED)
        """ + calls + '\n')
    code, output = cmake(source, tmp_path / 'build')
    # CMake wraps a message over lines.
    assert code != 0 and said in ' '.join(output.split()), output


def test_several_calls_in_one_project_find_each_other(tmp_path):
    source = project(tmp_path / 'p', """
        cmake_minimum_required(VERSION 3.16)
        project(several_calls NONE)
        find_package(ament_cmake REQUIRED)
        find_package(crom_idl REQUIRED)
        crom_interface_package(builtin_interfaces)
        crom_interface_package(std_msgs DEPENDS builtin_interfaces)
        crom_interface_package(geometry_msgs DEPENDS builtin_interfaces std_msgs)
        """)
    code, output = cmake(source, tmp_path / 'build')
    assert code == 0, output
    code, output = cmake(source, tmp_path / 'build', 'cmake', '--build', str(tmp_path / 'build'))
    assert code == 0, output
    crates = tmp_path / 'build' / 'crom_interfaces' / 'rust'
    assert sorted(p.name for p in crates.iterdir()) == ['crom_builtin_interfaces', 'crom_geometry_msgs',
                                                        'crom_std_msgs']
