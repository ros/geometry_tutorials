turtle_tf2_py
=============

``turtle_tf2_py`` is the Python code of the `tf2 tutorials <https://docs.ros.org/en/rolling/ROS-Framework/client-libraries/Working-with-Client-Libraries/Tf2/Tf2-Main.html>`_.
It uses `turtlesim <https://docs.ros.org/en/rolling/p/turtlesim/>`_ to show how to broadcast and listen to transforms with `tf2_ros <https://docs.ros.org/en/rolling/p/tf2_ros/>`_:
each turtle broadcasts its pose as a frame, and a second turtle uses these frames to follow the first one, or a frame attached to it.
`turtle_tf2_cpp <https://docs.ros.org/en/rolling/p/turtle_tf2_cpp/>`_ is the same code in C++.

.. code-block:: console

   $ sudo apt install ros-rolling-turtle-tf2-py
   $ ros2 launch turtle_tf2_py turtle_tf2_demo.launch.py

In a second terminal, drive the first turtle with the arrow keys, and the second turtle follows it:

.. code-block:: console

   $ ros2 run turtlesim turtle_teleop_key

.. image:: images/turtle_tf2_demo.png
   :alt: turtlesim with turtle2 following turtle1
   :width: 300

Follow :doc:`tutorials` to run all the demos step by step.

.. toctree::
   :maxdepth: 2

   self
   tutorials
   api
   Package information </standards>

1. Executables
--------------

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - Executable
     - Description
   * - :ref:`turtle_tf2_broadcaster`
     - Broadcasts the pose of a turtle as a frame.
   * - :ref:`turtle_tf2_listener`
     - Spawns ``turtle2`` and drives it to a frame.
   * - :ref:`static_turtle_tf2_broadcaster`
     - Broadcasts a static frame, given on the command line.
   * - :ref:`fixed_frame_tf2_broadcaster`
     - Broadcasts a frame ``carrot1`` at a fixed position from ``turtle1``.
   * - :ref:`dynamic_frame_tf2_broadcaster`
     - Broadcasts a frame ``carrot1`` that moves around ``turtle1``.
   * - :ref:`turtle_tf2_message_broadcaster`
     - Spawns ``turtle3``, drives it in a circle and publishes its position.

.. _turtle_tf2_broadcaster:

1.1 turtle_tf2_broadcaster
^^^^^^^^^^^^^^^^^^^^^^^^^^

Broadcasts the pose of a turtle as the transform from ``world`` to a frame named like the turtle.
Tutorial: `Writing a broadcaster (Python) <https://docs.ros.org/en/rolling/ROS-Framework/client-libraries/Working-with-Client-Libraries/Tf2/Writing-A-Tf2-Broadcaster-Py.html>`_.

**Parameters**

* ``turtlename`` (string, default: ``turtle``): name of the turtle, and of its frame.

**Subscribed topics**

* ``/<turtlename>/pose`` (``turtlesim_msgs/msg/Pose``): pose of the turtle.

**Published transforms**

* ``world`` → ``<turtlename>``, each time a pose is received.

.. _turtle_tf2_listener:

1.2 turtle_tf2_listener
^^^^^^^^^^^^^^^^^^^^^^^

Spawns ``turtle2`` at x=4, y=2, and drives it to a target frame.
Every second, it looks up the transform from ``turtle2`` to the target frame, and sends a velocity command that turns ``turtle2`` towards the target and moves it forward at a speed proportional to the distance.
Tutorial: `Writing a listener (Python) <https://docs.ros.org/en/rolling/ROS-Framework/client-libraries/Working-with-Client-Libraries/Tf2/Writing-A-Tf2-Listener-Py.html>`_.

**Parameters**

* ``target_frame`` (string, default: ``turtle1``): frame that ``turtle2`` follows.

**Published topics**

* ``turtle2/cmd_vel`` (``geometry_msgs/msg/Twist``): velocity of ``turtle2``.

**Service clients**

* ``spawn`` (``turtlesim_msgs/srv/Spawn``): spawns ``turtle2``.

**Transforms**

* ``turtle2`` → ``<target_frame>``, looked up every second.

.. _static_turtle_tf2_broadcaster:

1.3 static_turtle_tf2_broadcaster
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Broadcasts a static transform from ``world`` to a frame, once at startup.
The frame and the transform are given on the command line:

.. code-block:: console

   $ ros2 run turtle_tf2_py static_turtle_tf2_broadcaster <child_frame_name> <x> <y> <z> <roll> <pitch> <yaw>

The angles are in radians, and the child frame can't be ``world``.
Tutorial: `Writing a static broadcaster (Python) <https://docs.ros.org/en/rolling/ROS-Framework/client-libraries/Working-with-Client-Libraries/Tf2/Writing-A-Tf2-Static-Broadcaster-Py.html>`_.
To publish static transforms in a real system, use ``static_transform_publisher`` from ``tf2_ros`` instead.

**Published transforms**

* ``world`` → ``<child_frame_name>``, on ``/tf_static``.

.. _fixed_frame_tf2_broadcaster:

1.4 fixed_frame_tf2_broadcaster
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Broadcasts a frame ``carrot1``, 2 m to the left of ``turtle1``, at 10 Hz.
Tutorial: `Adding a frame (Python) <https://docs.ros.org/en/rolling/ROS-Framework/client-libraries/Working-with-Client-Libraries/Tf2/Adding-A-Frame-Py.html>`_.

**Published transforms**

* ``turtle1`` → ``carrot1``: x=0, y=2.

.. _dynamic_frame_tf2_broadcaster:

1.5 dynamic_frame_tf2_broadcaster
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Broadcasts a frame ``carrot1`` that moves around ``turtle1``, 10 m away, at 10 Hz.
Tutorial: `Adding a frame (Python) <https://docs.ros.org/en/rolling/ROS-Framework/client-libraries/Working-with-Client-Libraries/Tf2/Adding-A-Frame-Py.html>`_.

**Published transforms**

* ``turtle1`` → ``carrot1``: x=10·sin(πt), y=10·cos(πt), with t the time in whole seconds.
  As t is a whole number, ``carrot1`` jumps between 10 m to the left and 10 m to the right of ``turtle1`` every second, instead of moving on a circle like in ``turtle_tf2_cpp``.

.. _turtle_tf2_message_broadcaster:

1.6 turtle_tf2_message_broadcaster
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Spawns ``turtle3`` at x=4, y=2, drives it in a circle, and publishes its position in the ``world`` frame.
``turtle_tf2_message_filter``, from ``turtle_tf2_cpp``, transforms these points with a ``tf2_ros::MessageFilter``: see :ref:`message_filter_tutorial`.
Tutorial: `Using stamped datatypes with tf2_ros::MessageFilter <https://docs.ros.org/en/rolling/ROS-Framework/client-libraries/Working-with-Client-Libraries/Tf2/Using-Stamped-Datatypes-With-Tf2-Ros-MessageFilter.html>`_.

**Subscribed topics**

* ``turtle3/pose`` (``turtlesim_msgs/msg/Pose``): pose of ``turtle3``.

**Published topics**

* ``turtle3/cmd_vel`` (``geometry_msgs/msg/Twist``): velocity of ``turtle3``: 1 m/s forward and 1 rad/s.
* ``turtle3/turtle_point_stamped`` (``geometry_msgs/msg/PointStamped``): position of ``turtle3``, in the ``world`` frame.

**Service clients**

* ``spawn`` (``turtlesim_msgs/srv/Spawn``): spawns ``turtle3``.

2. Launch files
---------------

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - Launch file
     - Description
   * - ``turtle_tf2_demo.launch.py``
     - ``turtlesim``, a ``turtle_tf2_broadcaster`` for ``turtle1`` and ``turtle2``, and ``turtle_tf2_listener``: ``turtle2`` follows ``turtle1``.
       The ``target_frame`` argument (default: ``turtle1``) sets the frame to follow.
   * - ``turtle_tf2_fixed_frame_demo.launch.py``
     - The demo with ``fixed_frame_tf2_broadcaster``: ``turtle2`` follows ``carrot1``, 2 m to the left of ``turtle1``.
   * - ``turtle_tf2_dynamic_frame_demo.launch.py``
     - The demo with ``dynamic_frame_tf2_broadcaster``: ``turtle2`` follows ``carrot1``, which moves around ``turtle1``.
   * - ``turtle_tf2_sensor_message.launch.py``
     - ``turtlesim``, a ``turtle_tf2_broadcaster`` for ``turtle1`` and ``turtle3``, and ``turtle_tf2_message_broadcaster``: the input of the message filter demo.
       Its ``target_frame`` argument is not used.

The package also installs ``rviz/turtle_rviz.rviz``, an ``rviz2`` configuration that shows the frames: see :ref:`inspecting_frames`.

3. Frames
---------

All the demos use the same tree of frames:

.. code-block:: text

   world
   ├── turtle1
   │   └── carrot1   (fixed_frame_tf2_broadcaster or dynamic_frame_tf2_broadcaster)
   ├── turtle2
   ├── turtle3       (message filter demo)
   └── <child_frame_name>   (static_turtle_tf2_broadcaster)
