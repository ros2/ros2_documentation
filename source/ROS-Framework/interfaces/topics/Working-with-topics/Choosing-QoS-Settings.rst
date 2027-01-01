.. meta::
   :contentType: how-to
   :experience: beginner, intermediate
   :area: interfaces, framework
   :distribution: {DISTRO}
   :product: {PRODUCT}

.. _ChoosingQoS:

Choosing Quality of Service settings - how-to
=============================================

.. short-description::
   Every publisher and subscription has Quality of Service (QoS) settings, and the wrong ones can lose messages or prevent a connection.
   This article shows which settings to use for common kinds of data, and how to match a topic that already exists.
   After you follow it, you can choose and set a QoS profile in C++, Python, and on the command line.

.. showmeta::
   :order: area, contentType, experience
   :labels: area=Area, contentType=Content type, experience=Level

.. contents:: Contents
   :depth: 2
   :local:

Summary
-------

* To subscribe to a topic that already exists, look at its publisher and `match it <Subscribe to an existing topic_>`_.
* For your own topic, start with the `settings for your kind of data <Choose settings for your own topic_>`_.
* If you aren't sure, use the default: pass a queue depth of ``10``.

For what each policy means, see :doc:`Quality of Service settings <../About-Quality-of-Service-Settings>`.

Subscribe to an existing topic
------------------------------

Look at the settings of the publisher:

.. code-block:: console

   $ ros2 topic info /scan --verbose

In the ``PUBLISHER`` section, find ``Reliability`` and ``Durability``, and use this table:

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Publisher
     - Subscription
   * - ``BEST_EFFORT``
     - Use best effort.
       A reliable subscription, which is the default, doesn't connect.
   * - ``RELIABLE``
     - Use reliable if you need every message, or best effort if only the newest data matters.
   * - ``TRANSIENT_LOCAL``
     - Use transient local to also receive messages that were sent before your node started.
       A volatile subscription, which is the default, connects but only receives new messages.
   * - ``VOLATILE``
     - Use volatile.
       A transient local subscription doesn't connect.

A subscription that is best effort and volatile, such as the sensor data profile, connects to a publisher with any reliability and durability.

Topics that you combine with ``message_filters`` don't need the same settings.
Each subscription only has to match its own publisher.

Choose settings for your own topic
----------------------------------

.. list-table::
   :header-rows: 1
   :widths: 30 35 35

   * - Kind of data
     - Settings
     - Why
   * - Most topics, such as commands, status and results
     - Default: reliable, volatile, depth 10
     - Lost messages are sent again.
   * - Sensor data at a high rate, such as images and laser scans
     - Sensor data: best effort, volatile, depth 5
     - A new message replaces a lost one, so it isn't worth sending again.
   * - Data that rarely changes, such as a map, configuration or robot description
     - Reliable, transient local, depth 1
     - Nodes that start later still receive the last message.

If some subscriptions need every message and others only the newest, make the publisher reliable.
Each subscription can then choose reliable or best effort.

Set the profile in your code
----------------------------

Sensor data
^^^^^^^^^^^

.. tabs::

   .. group-tab:: C++

      .. code-block:: c++

         publisher_ = this->create_publisher<sensor_msgs::msg::LaserScan>(
           "scan", rclcpp::SensorDataQoS());

         subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
           "scan", rclcpp::SensorDataQoS(), callback);

   .. group-tab:: Python

      .. code-block:: python

         from rclpy.qos import qos_profile_sensor_data

         self.publisher = self.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)

         self.subscription = self.create_subscription(
             LaserScan, 'scan', self.callback, qos_profile_sensor_data)

Data for nodes that start later
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Use transient local in the publisher **and** the subscription.
This replaces latched topics from ROS 1.

.. tabs::

   .. group-tab:: C++

      .. code-block:: c++

         auto qos = rclcpp::QoS(1).transient_local();

         publisher_ = this->create_publisher<std_msgs::msg::String>("config", qos);

         subscription_ = this->create_subscription<std_msgs::msg::String>(
           "config", qos, callback);

   .. group-tab:: Python

      .. code-block:: python

         from rclpy.qos import DurabilityPolicy, QoSProfile

         qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

         self.publisher = self.create_publisher(String, 'config', qos)

         self.subscription = self.create_subscription(
             String, 'config', self.callback, qos)

The publisher must keep running, because it stores the messages.
With a depth of 1, a node that starts later receives only the last message.

Choose the depth
----------------

The depth of a subscription is the number of messages that wait while your callback is busy.
When the queue is full, the oldest message is dropped, **even if the connection is reliable**.

For example, if 20 messages arrive during one long callback, a subscription with a depth of 5 receives only the last 5.

* If only the newest message matters, use a depth of ``1``.
* If you need every message, use a depth larger than the number of messages that can arrive during your longest callback.
  If messages always arrive faster than the callback handles them, a larger depth only delays the loss, so make the callback faster.

Use QoS on the command line
---------------------------

``ros2 topic echo`` chooses settings that connect to the publishers it finds.
This means that it can show messages that your node doesn't receive.

``ros2 topic pub`` uses the default profile.
Set the options yourself to match your node, for example to publish a message that nodes started later also receive:

.. code-block:: console

   $ ros2 topic pub /config std_msgs/msg/String "{data: hello}" --qos-durability transient_local --qos-depth 1

Use ``--qos-profile sensor_data`` to publish with the sensor data profile.

To change the settings of a node without changing its code, see :doc:`Configuring QoS overrides using parameters <Configuring-QoS-Overrides>`.
This only works if the node allows it.

If no messages arrive
---------------------

When the settings don't match, the node prints a warning that names the policy:

.. code-block:: text

   [WARN] [listener]: New publisher discovered on topic 'scan', offering incompatible QoS. No messages will be received from it. Last incompatible policy: RELIABILITY

Change the policy in the warning as described in `Subscribe to an existing topic`_.
For all the combinations, see :ref:`QoS compatibilities <about-qos_compatibilities>`.

.. note::

   With ``rmw_zenoh_cpp``, reliability and durability settings that don't match still connect, and there is no warning.
   Choose matching settings anyway, so that your node also works with other middleware.

Related content
---------------

Related articles:

.. ros-related-articles::
