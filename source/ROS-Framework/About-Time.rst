.. meta::
   :contentType: about
   :experience: beginner, intermediate
   :area: framework
   :distribution: {DISTRO}
   :product: {PRODUCT}

.. _AboutTime:

Time
====

.. short-description::
   ROS time lets the same node run against the real clock, a simulator, or recorded data.
   This article explains the clocks available to a node, how simulated time works, and what your code must handle when time runs at a different speed, stops, or jumps.

.. showmeta::
   :order: area, contentType, experience
   :labels: area=Area, contentType=Content type, experience=Level

.. contents:: Contents
   :depth: 2
   :local:

Summary
-------

Every node has a clock that reports ROS time.
By default, ROS time is the same as the computer's system time.
When the node's ``use_sim_time`` parameter is ``true``, ROS time comes from the ``/clock`` topic instead, so a simulator or a bag player controls it.

If your node takes all of its time from the node's clock, it works unchanged on a robot, in simulation, and with recorded data.
If part of it uses another clock, that part keeps running at normal speed while the rest of the system runs faster, slower, or not at all.

.. _AboutTimeClockTypes:

Clock types
-----------

ROS client libraries provide three types of clock:

.. list-table::
   :header-rows: 1
   :widths: 14 22 22 42

   * - Clock
     - C++
     - Python
     - Use it for
   * - ROS time
     - ``RCL_ROS_TIME``
     - ``ClockType.ROS_TIME``
     - Almost everything: message timestamps, tf2 lookups, control loops, filters, and timeouts on robot behavior.
   * - System time
     - ``RCL_SYSTEM_TIME``
     - ``ClockType.SYSTEM_TIME``
     - Date and time of day in the real world, for example to name a log file.
       It can jump when the computer's clock is adjusted.
   * - Steady time
     - ``RCL_STEADY_TIME``
     - ``ClockType.STEADY_TIME``
     - Measuring real elapsed time, for example a timeout on a hardware driver or how long a computation takes.
       It never goes backwards, but its values have no meaning outside the computer that produced them.

Get ROS time from the node, rather than creating a clock yourself:

.. tabs::

   .. group-tab:: C++

      .. code-block:: C++

         rclcpp::Time now = this->get_clock()->now();

   .. group-tab:: Python

      .. code-block:: python

         now = self.get_clock().now()

A clock that you create yourself with the ROS time type is not connected to the ``/clock`` topic, so it always reports system time.

Simulated time
--------------

Simulated time has two parts, and you need both:

* One **time source** publishes {interface(rosgraph_msgs/msg/Clock)} messages on the ``/clock`` topic.
  This is usually a simulator, or ``ros2 bag play`` with the ``--clock`` option.
* **Every node** that should follow it has the ``use_sim_time`` parameter set to ``true``.

.. mermaid::

   flowchart LR
     S["Time source<br/>(simulator or bag player)"] -- "/clock" --> A["Node<br/>use_sim_time: true"]
     S -- "/clock" --> B["Node<br/>use_sim_time: true"]
     C["Computer's system clock"] --> D["Node<br/>use_sim_time: false"]

In this diagram, the last node does not share a time with the other two.
Its messages carry timestamps that can be years away from theirs, which is a common reason for tf2 lookups to fail in simulation.

You can set the parameter for one node on the command line:

.. code-block:: console

   $ ros2 run <package> <executable> --ros-args -p use_sim_time:=true

In a launch file, you can set it for all of the nodes that follow:

.. code-block:: xml

   <launch>
     <set_parameter name="use_sim_time" value="true"/>
     <node pkg="demo_nodes_cpp" exec="talker"/>
     <node pkg="demo_nodes_cpp" exec="listener"/>
   </launch>

How simulated time behaves
^^^^^^^^^^^^^^^^^^^^^^^^^^

It starts at zero
   Until the first ``/clock`` message arrives, the clock reports zero.
   Treat zero as "time is not known yet".

It moves in steps
   The clock reports the last value received and does not estimate the time between messages.
   A 100 Hz timer cannot keep up with a ``/clock`` topic published at 10 Hz of simulated time.

It can run at any speed, or stop
   While a simulation is paused, ROS time stands still, and ROS timers and sleeps wait.

It can jump
   Time moves backwards when a simulation is reset or a bag loops, and can move forwards by a large amount when you skip ahead.

Timers, rates, and sleeping
---------------------------

These calls look similar but follow different clocks:

.. list-table::
   :header-rows: 1
   :widths: 14 43 43

   * - Library
     - Follows ROS time
     - Ignores simulated time
   * - ``rclcpp``
     - * ``this->create_timer(period, callback)``
       * ``rclcpp::Rate(rate, this->get_clock())``
       * ``this->get_clock()->sleep_for(duration)``
     - * ``this->create_wall_timer(period, callback)``
       * ``rclcpp::Rate(rate)`` and ``rclcpp::WallRate(rate)``
       * ``rclcpp::sleep_for(duration)`` and ``std::this_thread::sleep_for(duration)``
   * - ``rclpy``
     - * ``self.create_timer(period, callback)``
       * ``self.create_rate(rate)``
       * ``self.get_clock().sleep_for(duration)``
     - * ``self.create_timer(period, callback, clock=Clock(clock_type=ClockType.STEADY_TIME))``
       * ``time.sleep(seconds)``

Many C++ examples use ``create_wall_timer``.
This is fine for a demo, but for behavior that should follow the simulation, use ``create_timer``.

.. warning::

   Sleeping inside a callback blocks the thread that runs it.
   In Python there is a second risk with simulated time: the ``/clock`` subscription is handled by the same executor as your callbacks, in the node's default callback group.
   A callback in that group that sleeps in ROS time waits forever, because the clock cannot advance until the callback returns.
   This happens even with a multi-threaded executor.
   Prefer a timer.

Writing code that works at any speed
------------------------------------

Suppose that a node estimates speed from position messages.
This version uses the time at which the callback happens to run, measured by the computer:

.. code-block:: python

   def on_position(self, msg):
       now = time.monotonic()
       speed = (msg.point.x - self.last_x) / (now - self.last_time)

If you replay a bag at twice the normal speed, the messages arrive twice as fast, and the node reports twice the real speed.
Delays in the network or the executor also change the result.

The timestamp in the message header records when the measurement was made, so it gives the right answer at any playback speed:

.. code-block:: python

   def on_position(self, msg):
       stamp = Time.from_msg(msg.header.stamp)
       if self.last_stamp is not None and stamp > self.last_stamp:
           elapsed = (stamp - self.last_stamp).nanoseconds * 1e-9
           speed = (msg.point.x - self.last_x) / elapsed
       self.last_stamp = stamp
       self.last_x = msg.point.x

As a rule:

* When you process a message, use the timestamp in its header.
* When you create a measurement, set the header timestamp from the node's clock, as close as possible to the moment of measurement.
* When you publish a result calculated from a message, copy that message's timestamp.

.. _AboutTimeJumps:

Handling time jumps
-------------------

If your node keeps a history, such as a filter, a buffer, or a "last seen" time, that history is wrong after time moves backwards.
You can register a callback on the clock to clear it:

.. tabs::

   .. group-tab:: C++

      .. code-block:: C++

         rcl_jump_threshold_t threshold;
         threshold.on_clock_change = true;
         threshold.min_forward.nanoseconds = 0;    // Zero disables this check
         threshold.min_backward.nanoseconds = -1;  // Any backwards jump

         // Keep the returned handler: the callback is removed when it is destroyed
         jump_handler_ = this->get_clock()->create_jump_callback(
           nullptr,
           [this](const rcl_time_jump_t &) {history_.clear();},
           threshold);

   .. group-tab:: Python

      .. code-block:: python

         threshold = JumpThreshold(
             min_forward=None,
             min_backward=Duration(nanoseconds=-1),
             on_clock_change=True)

         # Keep the returned handle so that you can unregister the callback
         self.jump_handle = self.get_clock().create_jump_callback(
             threshold, post_callback=lambda jump: self.history.clear())

``on_clock_change`` also runs the callback when ``use_sim_time`` is changed while the node is running.
The tf2 buffer uses the same mechanism to clear itself.

Related content
---------------

Related articles
^^^^^^^^^^^^^^^^

* :doc:`client-libraries/Working-with-Client-Libraries/Using-Simulated-Time`
* :doc:`About-Parameters`
* :doc:`client-libraries/About-Executors/About-Executors`
* :doc:`interfaces/Working-with-interfaces/Recording-And-Playing-Back-Data/Recording-And-Playing-Back-Data`
* :doc:`client-libraries/Working-with-Client-Libraries/Tf2/Learning-About-Tf2-And-Time-Cpp`
* `Clock and Time design article <https://design.ros2.org/articles/clock_and_time.html>`__

FAQs
----

Why does my node do nothing when I set ``use_sim_time`` to ``true``?
   Usually because nothing is publishing on ``/clock``, so time stays at zero and ROS timers never run.
   Check with ``ros2 topic echo /clock``.
   For a bag, add ``--clock`` to ``ros2 bag play``.
   For Gazebo, make sure that the ``/clock`` topic is bridged to ROS.

Why do I get "can't subtract times with different time sources"?
   The two times come from different types of clock.
   In C++, the usual cause is a member such as ``rclcpp::Time last_time_;``, which uses system time by default.
   Declare it as ``rclcpp::Time last_time_{0, 0, RCL_ROS_TIME};`` instead.
   In Python, ``Time()`` also uses system time by default, and mixing types raises a ``TypeError``.

Why does tf2 keep reporting "Detected jump back in time"?
   If it happens once, the simulation was reset or the bag looped.
   If it happens continuously, there is probably more than one publisher on ``/clock``.
   Check with ``ros2 topic info /clock --verbose``.

Should I set ``use_sim_time`` on a real robot?
   No.
   Leave it at ``false``, and keep the clocks of the robot's computers synchronized with a tool such as NTP or PTP.
