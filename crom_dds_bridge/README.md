# crom_dds_bridge

Topics between ROS 2 over DDS and CROM, in one process: for hardware whose driver speaks
only DDS, such as the iRobot Create 3 base.

```
RMW_IMPLEMENTATION=rmw_fastrtps_cpp crom_dds_bridge [--name N] --to-crom /odom /tf /tf_static --to-dds /cmd_vel
```

Its publishers may go by another clock (a base whose clock is not set): the stamps of their
headers are moved to this machine's, as the gateway of `cromd` does with ROS 2 nodes over
Zenoh, and it says so in its log (D-28, D-197). Topics only: services and actions of DDS do
not pass. `--name` names its CROM component
(`dds_bridge`). How it works and how `crom deploy` uses it: [docs/deploy.md](../docs/deploy.md#hardware-that-speaks-only-dds-crom_dds_bridge).
