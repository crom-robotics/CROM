// Copyright 2026 Intelligent Robotics Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

//! `crom deploy init`: a first `crom.system.yaml` (and `pixi.toml`) for a robot, to
//! start from. Every profile says what it assumes and what to check; `custom` is for
//! any other robot.

use super::system::{System, FILE};
use std::path::Path;

/// A robot to start from.
pub struct Profile {
    /// Its name for `--robot`.
    pub name: &'static str,
    /// What it is, in one line.
    pub about: &'static str,
    /// Its platform when nothing is said.
    pub platform: &'static str,
    /// The description, with `{SSH}`, `{PLATFORM}`, `{SYSTEM}` and `{DOMAIN}` to fill.
    pub template: &'static str,
}

// Raw: the spaces that start its first line are part of it.
const ROUTER: &str = r"      # The router of the ROS 2 nodes of the robot (rmw_zenoh), which cromd joins.
      router:
        run: ros2 run rmw_zenoh_cpp rmw_zenohd
        describe: no        # not CROM: crom check does not run it
";

const KOBUKI: &str = "\
# Kobuki base, a 2D lidar and EasyNav on CROM, on the computer the robot carries.
# Check the lines marked CHECK. Then: pixi lock, crom doctor, crom deploy.
system: {SYSTEM}
domain: {DOMAIN}
leader: /system_node        # EasyNav is up when its system node is Active
start_timeout: 90
environment: robot
# What is built here for the robot, with what it needs: EasyNav and the plugins its
# parameters name (CHECK: those of the playground: costmaps, MPC and recovery).
build: [easynav_system, easynav_costmap_localizer, easynav_costmap_maps_manager, easynav_costmap_planner,
        easynav_mpc_controller, easynav_recovery]
# What ROS 2 programs of the robot write (its driver, its lidar, RViz), outside what crom check
# asks: CHECK the names of yours. And the topics with several writers on purpose.
external: [/odom, /scan, /tf, /tf_static, /goal_pose, /initialpose, /maps_manager_node/costmap/incoming_map]
multi: [/diagnostics]       # each node of EasyNav says its own
machines:
  robot:
    ssh: {SSH}
    platform: {PLATFORM}
    clock: system
    processes:
{ROUTER}      # CHECK: the driver of the base. Put its sources in src/ if it is not in the
      # environment (RoboStack); it is built here for the robot.
      base:
        run: ros2 launch kobuki_node kobuki_node-launch.py
        describe: no        # not CROM: crom check does not run it
        after: router
        env:
          RMW_IMPLEMENTATION: rmw_zenoh_cpp
      # CHECK: the driver of your lidar and its port.
      lidar:
        run: ros2 launch sllidar_ros2 sllidar_s2_launch.py serial_port:=/dev/ttyUSB0
        describe: no        # not CROM: crom check does not run it
        after: router
        env:
          RMW_IMPLEMENTATION: rmw_zenoh_cpp
      # CHECK: start from the parameters of the Kobuki playground of EasyNav.
      easynav:
        run: ros2 run easynav_system system_main --ros-args --params-file config/easynav.params.yaml
        after: [base, lidar]
";

const CREATE3: &str = "\
# {ABOUT}
# The Create 3 base speaks ROS 2 over DDS (Fast DDS by default), and CROM meets ROS 2
# over Zenoh: crom_dds_bridge (a package of CROM, in src/) passes its topics both ways.
# Check the lines marked CHECK. Then: pixi lock, crom doctor, crom deploy.
system: {SYSTEM}
domain: {DOMAIN}            # CHECK: the domain of the base (its web panel says it)
leader: /system_node
start_timeout: 90
environment: robot
build: [easynav_system, easynav_costmap_localizer, easynav_costmap_maps_manager, easynav_costmap_planner,
        easynav_mpc_controller, easynav_recovery, crom_dds_bridge]
# What ROS 2 programs of the robot write (its driver, its lidar, RViz), outside what crom check
# asks: CHECK the names of yours. And the topics with several writers on purpose.
external: [/odom, /scan, /tf, /tf_static, /goal_pose, /initialpose, /maps_manager_node/costmap/incoming_map]
multi: [/diagnostics]       # each node of EasyNav says its own
machines:
  robot:
    ssh: {SSH}
    platform: {PLATFORM}
    clock: system           # CHECK: the computer needs NTP, or scans meet stale TF
    processes:
{ROUTER}      # The topics of the base, between its DDS and CROM: what it tells, to CROM;
      # what moves it, to the base. CHECK: the RMW of the base (its web panel says it).
      base:
        run: ros2 run crom_dds_bridge crom_dds_bridge --to-crom /odom /tf /tf_static /imu /battery_state /hazard_detection --to-dds /cmd_vel
        describe: no        # its topics come and go with the base: crom check does not run it
        after: router
        env:
          RMW_IMPLEMENTATION: rmw_fastrtps_cpp
{LIDAR}      # CHECK: start from the parameters of the iCreate playground of EasyNav.
      easynav:
        run: ros2 run easynav_system system_main --ros-args --params-file config/easynav.params.yaml
        after: [base, lidar]
";

// Raw: the spaces that start its first line are part of it.
const ICREATE3_LIDAR: &str = r"      # CHECK: the lidar on the Raspberry Pi (here an RPLIDAR S2) and where it is on the
      # robot (x 0.02, z 0.22, turned half a turn).
      lidar:
        run: ros2 launch sllidar_ros2 sllidar_s2_launch.py serial_port:=/dev/ttyUSB0
        describe: no        # not CROM: crom check does not run it
        after: router
        env:
          RMW_IMPLEMENTATION: rmw_zenoh_cpp
      laser_tf:
        run: ros2 run tf2_ros static_transform_publisher --x 0.02 --z 0.22 --yaw 3.14159 --frame-id base_link --child-frame-id laser
        describe: no        # not CROM: crom check does not run it
        after: router
        env:
          RMW_IMPLEMENTATION: rmw_zenoh_cpp
";

// Raw: the spaces that start its first line are part of it.
const TURTLEBOT4_LIDAR: &str = r"      # CHECK: the RPLIDAR of the TurtleBot 4 and its port; its description comes from the
      # turtlebot4 packages (robot_state_publisher).
      lidar:
        run: ros2 launch rplidar_ros rplidar.launch.py serial_port:=/dev/RPLIDAR
        describe: no        # not CROM: crom check does not run it
        after: router
        env:
          RMW_IMPLEMENTATION: rmw_zenoh_cpp
      description:
        run: ros2 launch turtlebot4_description robot_description.launch.py
        describe: no        # not CROM: crom check does not run it
        after: router
        env:
          RMW_IMPLEMENTATION: rmw_zenoh_cpp
";

const CUSTOM: &str = "\
# A robot of your own: what runs on it, in the order it needs.
# Each process is a command line, run from the root of the workspace in the environment
# packed from pixi.lock; `after` waits for others; realtime, nice, cpus and memory limit
# it. Then: pixi lock, crom doctor, crom deploy.
system: {SYSTEM}
domain: {DOMAIN}
# leader: /my_component     # the release is good when it is Active
start_timeout: 60
environment: robot
# build: [my_package]       # only these and what they need; everything by default
machines:
  robot:
    ssh: {SSH}
    platform: {PLATFORM}
    clock: system
    processes:
{ROUTER}      # CHECK: your processes.
      my_component:
        run: ros2 run my_package my_component
        after: router
";

/// The robots there are profiles for.
pub const PROFILES: &[Profile] = &[
    Profile {
        name: "kobuki",
        about: "Kobuki base, a 2D lidar and EasyNav",
        platform: "linux-aarch64",
        template: KOBUKI,
    },
    Profile {
        name: "icreate3",
        about: "iRobot Create 3 base with a Raspberry Pi, an RPLIDAR S2 and EasyNav",
        platform: "linux-aarch64",
        template: CREATE3,
    },
    Profile {
        name: "turtlebot4",
        about: "TurtleBot 4 (Create 3 base, Raspberry Pi 4, RPLIDAR) and EasyNav",
        platform: "linux-aarch64",
        template: CREATE3,
    },
    Profile {
        name: "custom",
        about: "any other robot: what runs on it is yours to write",
        platform: "linux-64",
        template: CUSTOM,
    },
];

/// The description of a profile, filled in.
pub fn description(profile: &Profile, system: &str, ssh: &str, platform: Option<&str>, domain: u32) -> String {
    let lidar = match profile.name {
        "icreate3" => ICREATE3_LIDAR,
        "turtlebot4" => TURTLEBOT4_LIDAR,
        _ => "",
    };
    profile
        .template
        .replace("{ABOUT}", profile.about)
        .replace("{ROUTER}", ROUTER)
        .replace("{LIDAR}", lidar)
        .replace("{SYSTEM}", system)
        .replace("{SSH}", ssh)
        .replace("{PLATFORM}", platform.unwrap_or(profile.platform))
        .replace("{DOMAIN}", &domain.to_string())
}

/// A pixi manifest with what a robot needs to run ROS 2 nodes and build the workspace.
pub fn pixi_manifest(name: &str, distro: &str, robot: &str) -> String {
    // The messages of the Create 3 base, which its bridge passes.
    let extra = match robot {
        "icreate3" | "turtlebot4" => format!("ros-{distro}-irobot-create-msgs = \"*\"\n"),
        _ => String::new(),
    };
    format!(
        r#"# The environment the robot runs in, packed by `crom deploy` from pixi.lock.
[workspace]
name = "{name}"
channels = ["https://prefix.dev/robostack-{distro}", "conda-forge"]
platforms = ["linux-64", "linux-aarch64"]

[dependencies]
ros-{distro}-ros-base = "*"
ros-{distro}-rmw-zenoh-cpp = "*"
# The drivers and tools your processes run, when RoboStack has them; the others go in src/.
{extra}
# What it takes to build the workspace on the robot: only needed with build_on: robot;
# with here (the default) it can leave `robot` below, and the robot gets lighter.
[feature.build.dependencies]
rust = "*"
colcon-common-extensions = "*"
cmake = "*"
ninja = "*"
make = "*"
pkg-config = "*"
c-compiler = "*"
cxx-compiler = "*"

[environments]
robot = ["build"]
"#
    )
}

/// The distributions of RoboStack a manifest can be written for.
pub const DISTROS: &[&str] = &["humble", "jazzy", "kilted", "rolling"];

/// Writes `crom.system.yaml` (and `pixi.toml` if there is none) in `dir`; says what it did.
pub fn init(
    dir: &Path,
    robot: &str,
    ssh: &str,
    system: Option<&str>,
    platform: Option<&str>,
    distro: &str,
    force: bool,
) -> Result<String, String> {
    let profile = PROFILES.iter().find(|p| p.name == robot).ok_or_else(|| {
        let names: Vec<&str> = PROFILES.iter().map(|p| p.name).collect();
        format!("no profile '{robot}' (there are: {})", names.join(", "))
    })?;
    if !DISTROS.contains(&distro) {
        return Err(format!("--distro: '{distro}' is not one of {}", DISTROS.join(", ")));
    }
    let name = system.map(str::to_string).unwrap_or_else(|| format!("{}_system", profile.name));
    let text = description(profile, &name, ssh, platform, 0);
    // What is written must be a description that reads.
    System::parse(&text).map_err(|e| format!("the description would not be valid: {}", e.join("; ")))?;
    let file = dir.join(FILE);
    if file.exists() && !force {
        return Err(format!("{} is there already: --force writes over it", file.display()));
    }
    std::fs::write(&file, &text).map_err(|e| format!("cannot write {}: {e}", file.display()))?;
    let mut said = format!("wrote {} for {} ({})\n", file.display(), profile.name, profile.about);
    let manifest = dir.join("pixi.toml");
    if manifest.exists() {
        said.push_str(&format!(
            "{} is there: its environment 'robot' needs ROS 2 and rmw_zenoh_cpp (and colcon, cmake and the \
             compilers with build_on: robot)\n",
            manifest.display()
        ));
    } else {
        std::fs::write(&manifest, pixi_manifest(&name, distro, robot))
            .map_err(|e| format!("cannot write {}: {e}", manifest.display()))?;
        said.push_str(&format!("wrote {} (ROS 2 {distro} from RoboStack)\n", manifest.display()));
    }
    said.push_str("next: check the lines marked CHECK, then `pixi lock`, `crom doctor` and `crom deploy`\n");
    Ok(said)
}
