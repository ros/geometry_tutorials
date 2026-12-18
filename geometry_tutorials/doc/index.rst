geometry_tutorials
==================

``geometry_tutorials`` is the metapackage of the code of the `tf2 tutorials <https://docs.ros.org/en/rolling/ROS-Framework/client-libraries/Working-with-Client-Libraries/Tf2/Tf2-Main.html>`_.
It has no code: the tutorials are in the packages below.

.. toctree::
   :maxdepth: 2

   self
   Package information </standards>

1. Packages
-----------

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Package
     - Description
   * - `turtle_tf2_cpp <https://docs.ros.org/en/rolling/p/turtle_tf2_cpp/>`_
     - The tf2 tutorials in C++.
   * - `turtle_tf2_py <https://docs.ros.org/en/rolling/p/turtle_tf2_py/>`_
     - The tf2 tutorials in Python.

Both use `turtlesim <https://docs.ros.org/en/rolling/p/turtlesim/>`_ to show how to broadcast and listen to transforms with `tf2_ros <https://docs.ros.org/en/rolling/p/tf2_ros/>`_:
each turtle broadcasts its pose as a frame, and a second turtle uses these frames to follow the first one, or a frame attached to it.

2. Quick start
--------------

``geometry_tutorials`` does not depend on the packages above: install them by name.

.. code-block:: console

   $ sudo apt install ros-rolling-turtle-tf2-cpp ros-rolling-turtle-tf2-py
   $ ros2 launch turtle_tf2_py turtle_tf2_demo.launch.py

In a second terminal, drive the first turtle with the arrow keys, and the second turtle follows it:

.. code-block:: console

   $ ros2 run turtlesim turtle_teleop_key

Each package has a step by step tutorial for all its demos.
