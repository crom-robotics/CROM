# Templates

Packages to start from (D-125, `docs/extending.md`). Copy one out of here, rename `example`
everywhere, and build it with colcon. This directory is ignored by colcon (`COLCON_IGNORE`),
so that the templates are not built as part of CROM; the tests of `crom_py` run the test of
each one, so that they never go stale.

- `crom_ext_python`: a command of your own, `crom example`, in Python, with its test.
