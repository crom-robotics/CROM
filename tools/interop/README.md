# Interoperability probes (F0)

Throwaway C programs that talk to `rmw_zenoh` with nothing but `libzenohc`
(from `zenoh_cpp_vendor`), used to pin down the wire protocol.

Build (inside `pixi shell`):

    gcc -I$CONDA_PREFIX/include zsniff.c -L$CONDA_PREFIX/lib -lzenohc -Wl,-rpath,$CONDA_PREFIX/lib -o zsniff
    gcc -I$CONDA_PREFIX/include zpub.c   -L$CONDA_PREFIX/lib -lzenohc -Wl,-rpath,$CONDA_PREFIX/lib -o zpub

- `zsniff`: prints every sample and liveliness token on the router.
- `zpub`: publishes `example_interfaces/msg/String` on `/chatter` as a ROS 2 node would.
- `*.sh`: bounded runs (router + ROS node + probe) that clean up after themselves.
  They expect the binaries next to them.

Captured output: `docs/f0/rmw_zenoh_rolling_capture.txt`.
