Tutorials
=========

These steps run all the demos of ``turtle_tf2_py``.
They explain how to run the code and what to expect: the `tf2 tutorials <https://docs.ros.org/en/rolling/ROS-Framework/client-libraries/Working-with-Client-Libraries/Tf2/Tf2-Main.html>`_ explain how the code is written.

Each step uses several terminals: source ROS 2 in each of them.

1. Installation
---------------

Install the package, ``turtlesim`` and the ``tf2`` tools:

.. code-block:: console

   $ sudo apt install ros-rolling-turtle-tf2-py ros-rolling-turtle-tf2-cpp ros-rolling-turtlesim ros-rolling-tf2-tools

``turtle_tf2_cpp`` is only needed for :ref:`message_filter_tutorial`.

Or build it from source, in a workspace:

.. code-block:: console

   $ mkdir -p ~/tf2_ws/src && cd ~/tf2_ws/src
   $ git clone https://github.com/ros/geometry_tutorials.git -b rolling
   $ cd ~/tf2_ws
   $ rosdep install --from-paths src --ignore-src -y
   $ colcon build --packages-select turtle_tf2_py turtle_tf2_cpp
   $ source install/setup.bash

2. A turtle that follows another
--------------------------------

Start the demo:

.. code-block:: console

   $ ros2 launch turtle_tf2_py turtle_tf2_demo.launch.py

``turtle_tf2_listener`` spawns ``turtle2`` and logs:

.. code-block:: text

   [turtle_tf2_listener-4] [INFO] [...] [listener]: Successfully spawned turtle2

``turtle2`` goes to ``turtle1``.
In a second terminal, drive ``turtle1`` with the arrow keys; the terminal must have the focus:

.. code-block:: console

   $ ros2 run turtlesim turtle_teleop_key

``turtle2`` follows ``turtle1``:

.. image:: images/turtle_tf2_demo.png
   :alt: turtlesim with turtle2 following turtle1
   :width: 300

Each turtle has a ``turtle_tf2_broadcaster``, which broadcasts the pose of the turtle as the transform from ``world`` to ``turtle1`` or ``turtle2``.
``turtle_tf2_listener`` looks up the transform from ``turtle2`` to ``turtle1``: the position of ``turtle1`` seen from ``turtle2``, and drives ``turtle2`` towards it.

.. _inspecting_frames:

3. Inspecting the frames
------------------------

With the demo running, print the transform that the listener uses:

.. code-block:: console

   $ ros2 run tf2_ros tf2_echo turtle2 turtle1
   At time 1796338691.251438668
   - Translation: [0.003, 0.000, 0.000]
   - Rotation: in Quaternion (xyzw) [0.000, 0.000, 0.084, 0.996]
   - Rotation: in RPY (radian) [0.000, -0.000, 0.169]
   - Rotation: in RPY (degree) [0.000, -0.000, 9.673]
   ...

The translation is the position of ``turtle1`` in the frame of ``turtle2``: when ``turtle2`` reaches ``turtle1``, it is close to zero.
Drive ``turtle1`` and the translation grows, then goes back to zero.

Save the tree of frames to a PDF file:

.. code-block:: console

   $ ros2 run tf2_tools view_frames
   [INFO] [...] [view_frames]: Listening to tf data for 5.0 seconds...
   [INFO] [...] [view_frames]: Generating graph...
   [INFO] [...] [view_frames]: Exporting graph in frames_2026-12-03_23.59.33.pdf file...

The file, in the current directory, shows ``world`` with its two children ``turtle1`` and ``turtle2``, and the rate of each transform.

To see the frames in ``rviz2``, use the configuration installed with the package:

.. code-block:: console

   $ rviz2 -d $(ros2 pkg prefix --share turtle_tf2_py)/rviz/turtle_rviz.rviz

It sets the fixed frame to ``world`` and shows the ``TF`` display, with the axes of ``world``, ``turtle1`` and ``turtle2``.

Stop the demo with ``Ctrl+C``.

4. A static frame
-----------------

``static_turtle_tf2_broadcaster`` broadcasts a static frame ``mystaticturtle``, 1 m above ``world``:

.. code-block:: console

   $ ros2 run turtle_tf2_py static_turtle_tf2_broadcaster mystaticturtle 0 0 1 0 0 0

The transform is published once, on ``/tf_static``, which keeps it for the late subscribers:

.. code-block:: console

   $ ros2 topic echo /tf_static
   transforms:
   - header:
       stamp:
         sec: 1796338741
         nanosec: 913156870
       frame_id: world
     child_frame_id: mystaticturtle
     transform:
       translation:
         x: 0.0
         y: 0.0
         z: 1.0
       rotation:
         x: 0.0
         y: 0.0
         z: 0.0
         w: 1.0
   ---

The executable checks its arguments: with a wrong number of arguments it prints its usage and exits with ``1``, and with ``world`` as the child frame it exits with ``2``.

.. code-block:: console

   $ ros2 run turtle_tf2_py static_turtle_tf2_broadcaster world 0 0 1 0 0 0
   [INFO] [...] [logger]: Your static turtle name cannot be "world"

5. A fixed frame
----------------

``turtle_tf2_fixed_frame_demo.launch.py`` starts the demo of step 2 with ``target_frame:=carrot1``, and ``fixed_frame_tf2_broadcaster``, which broadcasts ``carrot1`` 2 m to the left of ``turtle1``:

.. code-block:: console

   $ ros2 launch turtle_tf2_py turtle_tf2_fixed_frame_demo.launch.py

In a second terminal, drive ``turtle1``:

.. code-block:: console

   $ ros2 run turtlesim turtle_teleop_key

``turtle2`` follows ``carrot1``, so it stays 2 m to the left of ``turtle1``:

.. image:: images/turtle_tf2_fixed_frame_demo.png
   :alt: turtlesim with turtle2 following a point 2 m to the left of turtle1
   :width: 300

``carrot1`` is a child of ``turtle1``:

.. code-block:: console

   $ ros2 run tf2_ros tf2_echo turtle1 carrot1
   At time ...
   - Translation: [0.000, 2.000, 0.000]
   ...

6. A moving frame
-----------------

``turtle_tf2_dynamic_frame_demo.launch.py`` does the same with ``dynamic_frame_tf2_broadcaster``, which moves ``carrot1`` around ``turtle1``, 10 m away:

.. code-block:: console

   $ ros2 launch turtle_tf2_py turtle_tf2_dynamic_frame_demo.launch.py

``turtle2`` chases ``carrot1`` but can't reach it.
The Python broadcaster uses the time in whole seconds, so ``carrot1`` jumps every second between 10 m to the left and 10 m to the right of ``turtle1``.
In ``turtle_tf2_cpp``, ``carrot1`` moves on a circle.
The translation of ``carrot1`` in ``turtle1`` alternates between ``[0.000, 10.000, 0.000]`` and ``[0.000, -10.000, 0.000]``:

.. code-block:: console

   $ ros2 run tf2_ros tf2_echo turtle1 carrot1

.. _message_filter_tutorial:

7. Using a message filter
-------------------------

``turtle_tf2_sensor_message.launch.py`` spawns ``turtle3``, drives it in a circle, and publishes its position in the ``world`` frame on ``/turtle3/turtle_point_stamped``:

.. code-block:: console

   $ ros2 launch turtle_tf2_py turtle_tf2_sensor_message.launch.py

Check the points:

.. code-block:: console

   $ ros2 topic echo /turtle3/turtle_point_stamped
   header:
     stamp:
       sec: 1796339017
       nanosec: 260797646
     frame_id: world
   point:
     x: 3.112682580947876
     y: 3.4762372970581055
     z: 0.0
   ---

The message filter of the tutorial is only written in C++.
In a second terminal, ``turtle_tf2_message_filter``, from ``turtle_tf2_cpp``, transforms each point to the frame of ``turtle1``:

.. code-block:: console

   $ ros2 run turtle_tf2_cpp turtle_tf2_message_filter
   [INFO] [...] [turtle_tf2_pose_drawer]: Point of turtle3 in frame of turtle1: x:-2.552321 y:-2.528077 z:0.000000

The message filter only calls the callback when the transform from ``world`` to ``turtle1`` at the time of the point is available.

8. Known issues
---------------

* ``static_turtle_tf2_broadcaster`` accepts exactly its seven arguments: with ``--ros-args`` it prints its usage and exits, so it can't be renamed or started from a launch file.
  Use ``static_transform_publisher`` from ``tf2_ros`` for that.
* ``turtle_tf2_message_broadcaster`` creates new publishers every second, so ``turtle_tf2_message_filter`` logs each point several times.
* ``dynamic_frame_tf2_broadcaster`` uses the time in whole seconds, so ``carrot1`` jumps instead of moving on a circle.
