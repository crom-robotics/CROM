# crom_py

The Python API of CROM: pure Python with `ctypes` on the C interface of the core. Message
classes are built at run time from the installed ROS 2 definitions: there is nothing to
generate.

```python
import crom
crom.init()
String = crom.message('std_msgs/msg/String')
```

A package depends on `crom_py` in its `package.xml`. The reference is
[docs/api-python.md](../docs/api-python.md).
