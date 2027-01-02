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

"""D-198: the types of an interface package are made where they are used (crom_interfaces)."""

import os
import pathlib
import shutil
import subprocess
import textwrap

import pytest

MANIFEST = """
    <?xml version="1.0"?>
    <package format="3">
      <name>{name}</name>
      <version>0.0.1</version>
      <description>test</description>
      <maintainer email="t@example.com">t</maintainer>
      <license>Apache-2.0</license>
      <buildtool_depend>ament_cmake</buildtool_depend>
      {depends}
      <export><build_type>ament_cmake</build_type></export>
    </package>
    """

# A program that uses a type: what it writes is what it reads.
MAIN = """
    #include <iostream>
    #include "crom/{package}/msg/{header}.hpp"
    int main()
    {{
      crom::{package}::msg::{type} a, b;
      {set}
      std::uint8_t buffer[1024];
      crom::cdr::Writer writer(buffer, sizeof(buffer));
      a.encode(writer);
      crom::cdr::Reader reader(buffer, writer.size());
      b.decode(reader);
      std::cout << (a == b ? "same" : "different") << std::endl;
      return a == b ? 0 : 1;
    }}
    """


def run(*command, prefix_path=()):
    """Runs a command with `prefix_path` ahead in the environment; its result and its output."""
    env = dict(os.environ)
    for variable in ('CMAKE_PREFIX_PATH', 'AMENT_PREFIX_PATH'):
        paths = [*map(str, prefix_path), *os.environ.get(variable, '').split(os.pathsep)]
        env[variable] = os.pathsep.join(p for p in paths if p)
    done = subprocess.run(list(map(str, command)), env=env, capture_output=True, text=True, timeout=600)
    # CMake wraps a message over lines.
    return done.returncode, done.stdout + done.stderr


def project(dir, name, cmakelists, files=None, depends=()):
    """A package `name` in `dir`: its CMakeLists.txt after the usual head, and its files."""
    head = f"""
        cmake_minimum_required(VERSION 3.16)
        project({name} CXX)
        find_package(ament_cmake REQUIRED)
        find_package(crom_cpp REQUIRED)
        """
    files = dict(files or {})
    files['package.xml'] = MANIFEST.format(
        name=name, depends='\n      '.join(f'<depend>{d}</depend>' for d in ('crom_cpp', *depends)))
    dir.mkdir(parents=True, exist_ok=True)
    (dir / 'CMakeLists.txt').write_text(textwrap.dedent(head) + textwrap.dedent(cmakelists))
    for path, text in files.items():
        (dir / path).parent.mkdir(parents=True, exist_ok=True)
        (dir / path).write_text(textwrap.dedent(text).lstrip())
    return dir


def build(source, build_dir, prefix_path=(), install=None):
    """Configures, builds and (with `install`) installs; stops at the first that fails."""
    steps = [('cmake', '-S', source, '-B', build_dir, '-DBUILD_TESTING=OFF'), ('cmake', '--build', build_dir)]
    if install:
        steps.append(('cmake', '--install', build_dir, '--prefix', install))
    output = ''
    for step in steps:
        code, said = run(*step, prefix_path=prefix_path)
        output += said
        if code != 0:
            return code, output
    return 0, output


def scan(package='sensor_msgs', header='laser_scan', type='LaserScan', set='a.ranges = {1.0F, 2.0F};'):
    return MAIN.format(package=package, header=header, type=type, set=set)


def test_a_package_that_depends_on_the_ros_2_package_has_its_types(tmp_path):
    source = project(tmp_path / 'user', 'user', """
        add_executable(app main.cpp)
        target_link_libraries(app crom::crom)
        crom_interfaces(app sensor_msgs)
        ament_package()
        """, {'main.cpp': scan()}, depends=['sensor_msgs'])
    code, output = build(source, tmp_path / 'build', install=tmp_path / 'install')
    assert code == 0, output
    code, output = run(tmp_path / 'build' / 'app')
    assert (code, output.strip()) == (0, 'same')
    made = sorted(p.name for p in (tmp_path / 'build' / 'crom_interfaces' / 'cpp' / 'crom').iterdir())
    # What it named and what its types contain, nothing else; the conversions to ROS 2 with them.
    assert made == ['builtin_interfaces', 'geometry_msgs', 'ros', 'sensor_msgs', 'service_msgs', 'std_msgs']
    # PRIVATE, the default: its headers are its own, nothing of them is installed.
    assert not (tmp_path / 'install' / 'include').exists()


def test_the_types_carry_the_layout_in_the_name_the_linker_sees(tmp_path):
    source = project(tmp_path / 'user', 'user', """
        add_library(taker OBJECT taker.cpp)
        target_link_libraries(taker crom::crom)
        crom_interfaces(taker std_msgs)
        ament_package()
        """, {'taker.cpp': """
        #include "crom/std_msgs/msg/string.hpp"
        void take(const crom::std_msgs::msg::String &) {}
        """}, depends=['std_msgs'])
    code, output = build(source, tmp_path / 'build')
    assert code == 0, output
    objects = list((tmp_path / 'build').rglob('taker.cpp.o'))
    code, symbols = run('nm', '-C', objects[0])
    assert code == 0 and 'take(crom::std_msgs::msg::v1::String const&)' in symbols, symbols


def test_two_layouts_of_one_type_do_not_link(tmp_path):
    # A library built with the types as they are, and a program with those of another layout:
    # the headers of the library, their number changed.
    lib = project(tmp_path / 'lib', 'lib', """
        add_library(taker STATIC taker.cpp)
        target_link_libraries(taker crom::crom)
        crom_interfaces(taker std_msgs)
        ament_package()
        """, {'taker.cpp': """
        #include "crom/std_msgs/msg/string.hpp"
        void take(const crom::std_msgs::msg::String &) {}
        """}, depends=['std_msgs'])
    code, output = build(lib, tmp_path / 'build_lib')
    assert code == 0, output
    other = tmp_path / 'other_layout'
    shutil.copytree(tmp_path / 'build_lib' / 'crom_interfaces' / 'cpp', other)
    for header in other.rglob('*.hpp'):
        header.write_text(header.read_text().replace('namespace v1', 'namespace v2'))
    archive = next((tmp_path / 'build_lib').rglob('libtaker.a'))
    main = """
        #include "crom/std_msgs/msg/string.hpp"
        void take(const crom::std_msgs::msg::String &);
        int main() {take(crom::std_msgs::msg::String{}); return 0;}
        """
    for name, include, links in (('same', tmp_path / 'build_lib' / 'crom_interfaces' / 'cpp', True),
                                 ('other', other, False)):
        app = project(tmp_path / name, name, f"""
            add_executable(app main.cpp)
            target_include_directories(app PRIVATE "{include}")
            target_link_libraries(app crom::crom "{archive}")
            ament_package()
            """, {'main.cpp': main})
        code, output = build(app, tmp_path / f'build_{name}')
        assert (code == 0) == links, output
        if not links:
            assert 'v2::String' in output, output


def test_a_library_with_public_types_gives_them_to_whoever_links_it(tmp_path):
    prefix = tmp_path / 'install'
    lib = project(tmp_path / 'scans', 'scans', """
        add_library(scans SHARED src/scans.cpp)
        target_include_directories(scans PUBLIC
          "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>" "$<INSTALL_INTERFACE:include/scans>")
        target_link_libraries(scans PUBLIC crom::crom)
        crom_interfaces(scans PUBLIC sensor_msgs)
        install(DIRECTORY include/ DESTINATION include/scans)
        install(TARGETS scans EXPORT scansTargets LIBRARY DESTINATION lib)
        ament_export_targets(scansTargets HAS_LIBRARY_TARGET)
        ament_export_dependencies(crom_cpp)
        ament_package()
        """, {'include/scans/scans.hpp': """
        #include "crom/sensor_msgs/msg/laser_scan.hpp"
        std::size_t count(const crom::sensor_msgs::msg::LaserScan & scan);
        """, 'src/scans.cpp': """
        #include "scans/scans.hpp"
        std::size_t count(const crom::sensor_msgs::msg::LaserScan & scan) {return scan.ranges.size();}
        """}, depends=['sensor_msgs'])
    code, output = build(lib, tmp_path / 'build_scans', install=prefix)
    assert code == 0, output
    assert (prefix / 'include/scans/crom_interfaces/crom/sensor_msgs/msg/laser_scan.hpp').exists()
    assert (prefix / 'include/scans/crom_interfaces/crom/std_msgs/msg/header.hpp').exists()
    main = """
        #include <iostream>
        #include "scans/scans.hpp"
        #include "crom/sensor_msgs/msg/laser_scan.hpp"
        int main()
        {
          crom::sensor_msgs::msg::LaserScan scan;
          scan.ranges = {1.0F, 2.0F, 3.0F};
          std::cout << count(scan) << std::endl;
          return 0;
        }
        """
    # With no call of its own, and with one for the same package: one type either way.
    for name, own in (('plain', ''), ('both', 'crom_interfaces(app sensor_msgs)')):
        app = project(tmp_path / name, name, f"""
            find_package(scans REQUIRED)
            add_executable(app main.cpp)
            target_link_libraries(app scans::scans)
            {own}
            ament_package()
            """, {'main.cpp': main}, depends=['scans', 'sensor_msgs'])
        code, output = build(app, tmp_path / f'build_{name}', prefix_path=[prefix])
        assert code == 0, output
        code, output = run(tmp_path / f'build_{name}' / 'app', prefix_path=[prefix])
        assert (code, output.strip()) == (0, '3'), output


def definitions(dir, name, messages):
    """An interface package CROM never heard of, installed: its definitions, as ROS 2 leaves them."""
    share = dir / 'share' / name
    for file, text in messages.items():
        (share / 'msg' / file).parent.mkdir(parents=True, exist_ok=True)
        (share / 'msg' / file).write_text(text)
    (share / 'package.xml').write_text(textwrap.dedent(MANIFEST.format(name=name, depends='')).lstrip())
    index = dir / 'share' / 'ament_index' / 'resource_index' / 'packages'
    index.mkdir(parents=True, exist_ok=True)
    (index / name).write_text('')


def test_an_interface_package_of_ones_own_needs_no_package_in_between(tmp_path):
    prefix = tmp_path / 'install'
    definitions(prefix, 'my_first_msgs', {'Reading.msg': 'std_msgs/Header header\nint32 value\n'})
    definitions(prefix, 'my_second_msgs', {'Pair.msg': 'my_first_msgs/Reading a\nmy_first_msgs/Reading b\n'})
    source = project(tmp_path / 'user', 'user', """
        add_executable(app main.cpp)
        target_link_libraries(app crom::crom)
        crom_interfaces(app my_second_msgs)
        ament_package()
        """, {'main.cpp': scan('my_second_msgs', 'pair', 'Pair', 'a.a.value = 7; a.b.header.frame_id = "b";')},
        depends=['my_second_msgs'])
    code, output = build(source, tmp_path / 'build', prefix_path=[prefix])
    assert code == 0, output
    code, output = run(tmp_path / 'build' / 'app')
    assert (code, output.strip()) == (0, 'same')
    made = sorted(p.name for p in (tmp_path / 'build' / 'crom_interfaces' / 'cpp' / 'crom').iterdir())
    assert made == ['builtin_interfaces', 'my_first_msgs', 'my_second_msgs', 'ros', 'std_msgs']


def test_a_package_uses_its_own_definitions_from_its_sources(tmp_path):
    source = project(tmp_path / 'both', 'both', """
        add_executable(app main.cpp)
        target_link_libraries(app crom::crom)
        crom_interfaces(app ${PROJECT_NAME})
        ament_package()
        """, {'main.cpp': scan('both', 'reading', 'Reading', 'a.value = 7;'),
              'msg/Reading.msg': 'std_msgs/Header header\nint32 value\n'})
    code, output = build(source, tmp_path / 'build')
    assert code == 0, output
    code, output = run(tmp_path / 'build' / 'app')
    assert (code, output.strip()) == (0, 'same')


def test_a_changed_definition_is_picked_up_by_the_next_build(tmp_path):
    source = project(tmp_path / 'both', 'both', """
        add_executable(app main.cpp)
        target_link_libraries(app crom::crom)
        crom_interfaces(app ${PROJECT_NAME})
        ament_package()
        """, {'main.cpp': scan('both', 'reading', 'Reading', 'a.value = 7;'), 'msg/Reading.msg': 'int32 value\n'})
    code, output = build(source, tmp_path / 'build')
    assert code == 0, output
    (source / 'msg' / 'Reading.msg').write_text('int32 value\nfloat32 more\n')
    code, output = run('cmake', '--build', tmp_path / 'build')
    assert code == 0, output
    header = tmp_path / 'build' / 'crom_interfaces' / 'cpp' / 'crom' / 'both' / 'msg' / 'reading.hpp'
    assert 'float more' in header.read_text()


@pytest.mark.parametrize('call,depends,said', [
    # Not in package.xml: it builds here and not from a clean environment.
    ('crom_interfaces(app sensor_msgs)', [], "'sensor_msgs' is not in package.xml: add <depend>sensor_msgs</depend>"),
    # Not installed.
    ('crom_interfaces(app no_such_msgs)', ['no_such_msgs'], 'crom_interfaces(app): no_such_msgs:'),
    ('crom_interfaces(app)', [], 'crom_interfaces(app): no interface package given'),
    ('crom_interfaces(nothing std_msgs)', ['std_msgs'], "crom_interfaces: 'nothing' is not a target"),
])
def test_what_is_wrong_stops_the_configuration_and_says_what_to_do(tmp_path, call, depends, said):
    source = project(tmp_path / 'user', 'user', f"""
        add_executable(app main.cpp)
        {call}
        ament_package()
        """, {'main.cpp': 'int main() {return 0;}\n'}, depends=depends)
    code, output = run('cmake', '-S', source, '-B', tmp_path / 'build')
    assert code != 0 and said in ' '.join(output.split()), output


def test_the_crates_a_cargo_toml_names_are_made_with_those_they_contain(tmp_path):
    report = tmp_path / 'args.txt'
    source = project(tmp_path / 'user', 'user', f"""
        find_package(crom REQUIRED)
        crom_cargo_args(ARGS)
        string(REPLACE ";" "\\n" lines "${{ARGS}}")
        file(WRITE "{report}" "${{lines}}")
        ament_package()
        """, {'Cargo.toml': """
        [package]
        name = "user"
        version = "0.0.1"
        edition = "2021"

        [dependencies]
        crom = "0.0.1"
        sensor_msgs = { package = "crom_sensor_msgs", version = "0.0.1" }
        """}, depends=['sensor_msgs'])
    if shutil.which('cargo') is None:
        pytest.skip('no cargo here')
    code, output = run('cmake', '-S', source, '-B', tmp_path / 'build')
    assert code == 0, output
    crates = tmp_path / 'build' / 'crom_interfaces' / 'rust'
    names = ['crom_builtin_interfaces', 'crom_geometry_msgs', 'crom_sensor_msgs', 'crom_std_msgs']
    assert sorted(p.name for p in crates.iterdir()) == names
    args = report.read_text()
    for name in names:
        assert f'patch.crates-io.{name}.path="{crates / name}"' in args, args
        assert f'name = "{name}"' in (crates / name / 'Cargo.toml').read_text()


def test_a_crate_of_a_package_that_is_not_in_package_xml_is_refused(tmp_path):
    source = project(tmp_path / 'user', 'user', """
        find_package(crom REQUIRED)
        crom_cargo_args(ARGS)
        ament_package()
        """, {'Cargo.toml': '[dependencies]\ncrom_sensor_msgs = "0.0.1"\n'})
    if shutil.which('cargo') is None:
        pytest.skip('no cargo here')
    code, output = run('cmake', '-S', source, '-B', tmp_path / 'build')
    assert code != 0, output
    assert "'sensor_msgs' is not in package.xml: add <depend>sensor_msgs</depend>" in ' '.join(output.split())
