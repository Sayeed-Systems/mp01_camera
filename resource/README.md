# resource/

Standard `ament_index` marker directory, required by every
`ament_python` ROS 2 package.

Contains a single empty file, `mp01_camera` (matching the package
name), which `setup.py` installs to
`share/ament_index/resource_index/packages/`. This is how
`ros2 pkg list`, `get_package_share_directory()`, and colcon's package
discovery find this package at all — it has no runtime content of its
own and should not be edited.
