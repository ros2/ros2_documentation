.. meta::
   :contentType: release-note
   :experience: intermediate, expert
   :area: framework
   :distribution: {DISTRO}
   :product: {PRODUCT}

.. _upcoming-release:

.. _makoa-release:

Makoa Mata-mata (codename ``makoa``; May, 2027)
===============================================

.. showmeta::
   :order: area, contentType, experience
   :labels: area=Area, contentType=Content type, experience=Level

.. contents:: Contents
   :depth: 2
   :local:

.. toctree::
   :hidden:

   makoa/release-timeline.rst
   makoa/supported-platforms.rst

.. short-description::
  *Makoa Mata-mata* is the thirtienth release of ROS 2.

It is a regular release, and is supported until December 2028.

* TODO - link installation docs
* :doc:`makoa/release-timeline`
* :doc:`makoa/supported-platforms`

New Features in Makoa
---------------------

TODO

Changes since the Lyrical release
---------------------------------

Removed RMW for Fast DDS with dynamic typesupport
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Package ``rmw_fastrtps_dynamic_cpp`` has been removed.
This means that users will no longer be able to select ``RMW_IMPLEMENTATION=rmw_fastrtps_dynamic_cpp``.
Users are encouraged to use ``RMW_IMPLEMENTATION=rmw_fastrtps_cpp`` instead.

``ros2`` commands do not use the daemon when security is enabled
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

When ``ROS_SECURITY_ENABLE`` is ``true``, ``ros2`` commands such as ``ros2 node list`` and ``ros2 topic list`` no longer start or use the ROS 2 daemon.
Before, the first such command started a daemon that kept the security enclave of the shell, and the daemon answered graph queries from any local process, including processes without security credentials.
Now each command discovers the graph with its own security enclave, as if ``--no-daemon`` were given, so use ``--spin-time`` to allow enough time for discovery in a secured network.
``ros2 daemon start`` still starts the daemon when security is enabled, but prints a warning.

See `ros2/ros2cli#1468 <https://github.com/ros2/ros2cli/pull/1468>`__ for more details.

``rclcpp::Duration::from_seconds`` throws on out-of-range values
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

``rclcpp::Duration::from_seconds`` now throws an exception if the value is infinite, NaN, or does not fit in a 64-bit count of nanoseconds (about 292 years).
Before, the result of the conversion was undefined, and a very large timeout could become negative.
For example, ``from_seconds(1.0 / rate)`` now throws if ``rate`` is zero.

See `ros2/rclcpp#3532 <https://github.com/ros2/rclcpp/pull/3532>`__ for more details.

``null`` in a parameters file unsets the parameter
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

A plain ``null``, ``Null``, ``NULL`` or ``~`` as a parameter value in a parameters file now leaves the parameter unset.
It also clears a value set earlier for the same node name, in the same file or a previous one.
Before, it was read as the string ``"null"``.
To set that string, quote it: ``"null"``.
On the command line, ``-p name:=null`` still sets the string.

See `ros2/rcl#1377 <https://github.com/ros2/rcl/pull/1377>`__ for more details.
