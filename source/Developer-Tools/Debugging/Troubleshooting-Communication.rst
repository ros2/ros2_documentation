.. meta::
   :contentType: how-to
   :experience: beginner, intermediate
   :area: debugging, tools
   :distribution: {DISTRO}
   :product: {PRODUCT}

.. _TroubleshootingCommunication:

Troubleshooting communication between nodes - how-to
====================================================

.. short-description::
   Nodes that can't see each other, or that are connected but receive no messages, are common problems in ROS.
   In this article, you will learn how to find out which step fails, using the ROS command line tools.
   After you follow these steps, you will know the cause and how to fix it.

.. showmeta::
   :order: area, contentType, experience
   :labels: area=Area, contentType=Content type, experience=Level

.. contents:: Contents
   :depth: 2
   :local:

Summary
-------

Start with ``ros2 doctor``.
It finds the most common causes, and tells you which step of this article to go to.
If it finds nothing, ``ros2 doctor hello`` shows whether two computers can communicate.

For a message to arrive, two things have to work:

#. **Discovery**: the nodes find each other.
#. **Data**: the publisher and subscription match, and messages get through.

The examples use the ``talker`` and ``listener`` nodes from ``demo_nodes_cpp``.
If they communicate but your nodes don't, the network is fine and the problem is in how your nodes are set up.

Run ros2 doctor
---------------

While both nodes are running, run this in the shell of the node that doesn't receive messages:

.. code-block:: console

   $ ros2 doctor --exclude-packages --include-warnings

``--exclude-packages`` skips a slow check for package updates, which isn't related to communication.

.. list-table::
   :header-rows: 1
   :widths: 55 45

   * - Message
     - Go to
   * - ``The ros2 daemon does not know these nodes``
     - :ref:`Restart the daemon <TroubleshootingDaemon>`
   * - ``ROS_DOMAIN_ID`` or ``ROS_AUTOMATIC_DISCOVERY_RANGE``
     - :ref:`Compare the environment <TroubleshootingEnvironment>`
   * - ``No multicast IP address is found``
     - :ref:`Check the network <TroubleshootingNetwork>`
   * - ``Publisher without subscriber`` and ``Subscriber without publisher``
     - :ref:`Check the topic name <TroubleshootingTopicName>`
   * - ``Different types found`` or ``Different versions of``
     - :ref:`Check the message type <TroubleshootingMessageType>`
   * - ``QoS compatibility error found``
     - :ref:`Check the QoS settings <TroubleshootingQoS>`
   * - ``Unable to connect to a Zenoh router``
     - :ref:`Zenoh <TroubleshootingZenoh>`

If you only see ``Subscriber without publisher``, the publishing node wasn't discovered.
Go to :ref:`Nodes can't see each other <TroubleshootingDiscovery>`.

If all checks pass, see which nodes can be discovered from this shell:

.. code-block:: console

   $ ros2 node list --no-daemon --spin-time 5

* If the other node is missing, go to :ref:`Nodes can't see each other <TroubleshootingDiscovery>`.
* If the other node is listed, go to :ref:`Nodes see each other, but no messages arrive <TroubleshootingData>`.

.. _TroubleshootingDaemon:

Restart the daemon
------------------

``ros2`` commands get their information from a daemon that runs in the background.
The daemon keeps the settings of the shell that started it, so it can miss nodes that are there.
If the settings have changed, ``ros2`` commands print a warning such as:

.. code-block:: text

   Warning: ROS_AUTOMATIC_DISCOVERY_RANGE changed since the ros2 daemon started, so it is not used. Run `ros2 daemon stop` to restart it with the current environment.

Stop the daemon, and the next command starts a new one:

.. code-block:: console

   $ ros2 daemon stop

.. _TroubleshootingDiscovery:

Nodes can't see each other
--------------------------

.. _TroubleshootingEnvironment:

1 Compare the environment
^^^^^^^^^^^^^^^^^^^^^^^^^

Run this in the shells of both nodes, and compare the results:

.. code-block:: console

   $ ros2 doctor --report

Look at the ``ROS ENVIRONMENT`` and ``RMW MIDDLEWARE`` sections.
Variables that aren't listed are unset.

* ``ROS_DOMAIN_ID`` must be the same for both nodes.
  If it is unset, the domain is ``0``.
  See :doc:`The ROS_DOMAIN_ID <../../ROS-Framework/nodes/About-Domain-ID>`.
* ``ROS_AUTOMATIC_DISCOVERY_RANGE`` must be ``SUBNET`` on both sides if the nodes are on different computers.
  A value that ROS doesn't recognize, including lowercase ``subnet``, acts as ``LOCALHOST`` and gives a warning when the node starts.
  See :doc:`Improved Dynamic Discovery <../Launch/Improved-Dynamic-Discovery>`.
* ``middleware name`` should be the same for both nodes.
  ``rmw_zenoh_cpp`` can't communicate with the DDS implementations.
  Different DDS implementations can often exchange messages with each other, but this isn't guaranteed.
  See :doc:`Different middleware vendors <../../ROS-Framework/middleware/About-Different-Middleware-Vendors>`.

A node reads these settings when it starts, so restart it after a change.
Nodes that are started by a service, a container, or another user might not have the settings from your shell.

.. _TroubleshootingNetwork:

2 Check the network
^^^^^^^^^^^^^^^^^^^

If the nodes are on different computers, first check that the computers can reach each other:

.. code-block:: console

   $ ping <address_of_the_other_computer>

DDS uses UDP multicast for discovery, and ``ping`` can work when multicast doesn't.
To test both ROS communication and multicast, run this on both computers at the same time:

.. code-block:: console

   $ ros2 doctor hello

Every second, it prints the messages that it received from the other computer.
``Subscribed from`` counts messages on a ROS topic, and ``Received from`` counts multicast messages that don't use ROS.
Look for the name of the other computer:

.. list-table::
   :header-rows: 1
   :widths: 22 22 56

   * - Subscribed from
     - Received from
     - Meaning
   * - Listed
     - Listed
     - The computers can communicate.
       Compare the environment of your nodes with the shells in which you ran this test.
   * - Not listed
     - Listed
     - The network is fine, but the ROS settings are different.
       :ref:`Compare the environment <TroubleshootingEnvironment>`.
   * - Listed
     - Not listed
     - Multicast is blocked, but ROS doesn't need it, for example because you set ``ROS_STATIC_PEERS``.
   * - Not listed
     - Not listed
     - Multicast is blocked.

Common causes of blocked multicast are a firewall, a Wi-Fi access point, a VPN, a cloud network, or WSL2.
You can do one of the following:

* Allow multicast and UDP traffic, see :ref:`Installation troubleshooting <linux-troubleshooting>` for the firewall commands on Ubuntu.
* Give ROS the address of the other computer, so that it doesn't need multicast for discovery:

  .. code-block:: console

     $ export ROS_STATIC_PEERS=<address_of_the_other_computer>

  The firewall still has to allow UDP traffic between the computers.
* Use a :doc:`Fast DDS discovery server <../Launch/Discovery-Server/Discovery-Server>`, or :doc:`Zenoh <../../Get-Started/Installation/RMW-Implementations/Non-DDS-Implementations/Working-with-Zenoh>`.

.. _TroubleshootingData:

Nodes see each other, but no messages arrive
--------------------------------------------

.. _TroubleshootingTopicName:

1 Check the topic name
^^^^^^^^^^^^^^^^^^^^^^

.. code-block:: console

   $ ros2 topic info /chatter
   Type: example_interfaces/msg/String
   Publisher count: 0
   Subscription count: 1

If one of the counts is ``0``, the nodes use different topic names.
A namespace or a remapping is the usual reason.
Look for a similar name in the list of topics, such as ``/robot1/chatter`` here:

.. code-block:: console

   $ ros2 topic list
   /chatter
   /parameter_events
   /robot1/chatter
   /rosout

``ros2 node info <node_name>`` shows the full names that a node uses.

.. _TroubleshootingMessageType:

2 Check the message type
^^^^^^^^^^^^^^^^^^^^^^^^

A publisher and a subscription only connect if they use the same type.
The nodes don't print a warning if they don't, but ``ros2 doctor`` does.

.. code-block:: console

   $ ros2 topic list -t
   /status [std_msgs/msg/Int32, std_msgs/msg/String]

If a topic has more than one type, use ``ros2 topic info --verbose`` to find the node with the wrong one.

If the types have the same name, compare the ``Topic type hash`` in that output.
Different hashes mean that the nodes were built with different versions of the message.
Rebuild both with the same version.

.. _TroubleshootingQoS:

3 Check the QoS settings
^^^^^^^^^^^^^^^^^^^^^^^^

If the :doc:`Quality of Service settings <../../ROS-Framework/interfaces/topics/About-Quality-of-Service-Settings>` aren't compatible, the publisher and subscription don't connect.
Look for a warning like this one in the output of your node:

.. code-block:: text

   [WARN] [listener]: New publisher discovered on topic '/chatter', offering incompatible QoS. No messages will be sent to it. Last incompatible policy: RELIABILITY_QOS_POLICY

To compare the settings, run:

.. code-block:: console

   $ ros2 topic info /chatter --verbose

This is a shortened example of the output:

.. code-block:: text

   Endpoint type: PUBLISHER
   QoS profile:
     Reliability: BEST_EFFORT
     Durability: VOLATILE

   Endpoint type: SUBSCRIPTION
   QoS profile:
     Reliability: RELIABLE
     Durability: VOLATILE

These combinations don't connect:

.. list-table::
   :header-rows: 1
   :widths: 20 25 25 30

   * - Policy
     - Publisher
     - Subscription
     - Usual fix
   * - Reliability
     - ``BEST_EFFORT``
     - ``RELIABLE``
     - Use best effort in the subscription.
       Sensor drivers often publish this way, so use the sensor data profile.
   * - Durability
     - ``VOLATILE``
     - ``TRANSIENT_LOCAL``
     - Use volatile in the subscription, or transient local in the publisher.

Deadline and liveliness settings can also be incompatible, see :ref:`QoS compatibilities <about-qos_compatibilities>`.

.. note::

   ``ros2 topic echo`` adapts its QoS settings to the publisher.
   If it shows messages but your node receives nothing, QoS is a likely cause.

To use the sensor data profile in a subscription:

.. tabs::

   .. group-tab:: C++

      .. code-block:: C++

         subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
           "scan", rclcpp::SensorDataQoS(), callback);

   .. group-tab:: Python

      .. code-block:: python

         from rclpy.qos import qos_profile_sensor_data

         self.subscription = self.create_subscription(
             LaserScan, 'scan', self.callback, qos_profile_sensor_data)

4 Check for messages that were sent earlier
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Some topics, such as ``/map`` or ``/robot_description``, are published only once.
A subscription that starts later receives that message only if the publisher and the subscription both use ``TRANSIENT_LOCAL`` durability.
If only the publisher uses it, they connect without a warning, but the earlier message isn't delivered.

.. code-block:: console

   $ ros2 topic echo /map --qos-durability transient_local --qos-reliability reliable

5 Check containers and users on the same computer
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

With Fast DDS, the default middleware, nodes on the same computer send messages through shared memory.
If the nodes can't access each other's shared memory, topics are listed but no messages arrive, and there is no warning.
This happens in two common cases:

* Docker containers that share the host network with ``--net=host``, but not the shared memory.
  Add ``--ipc=host`` to each container.
* Nodes that run as different users, for example one with ``sudo``.
  Run them as the same user.

To check whether this is the cause, or if you can't change how the nodes are started, turn off shared memory for one of the nodes:

.. code-block:: console

   $ FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ros2 run demo_nodes_cpp listener

6 Check that the callback runs
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

If ``ros2 topic info`` shows compatible settings and ``ros2 topic echo`` shows messages, they probably reach your node, but its callback doesn't run.

* Make sure that the node is spinning, for example with ``rclcpp::spin(node)`` or ``rclpy.spin(node)``.
* Make sure that no other callback is blocked, for example while it waits for a service response.
  See :doc:`Using callback groups <../../ROS-Framework/nodes/Working-with-nodes/Using-callback-groups>`.
* In C++, keep the subscription in a member variable.
  It stops receiving messages when the last pointer to it is gone.

.. _TroubleshootingZenoh:

Zenoh
-----

With ``rmw_zenoh_cpp``, nodes find each other through a router.
Without one, nodes start normally but don't communicate, and print this warning:

.. code-block:: text

   [WARN] [rmw_zenoh_cpp]: Unable to connect to a Zenoh router. Have you started a router with `ros2 run rmw_zenoh_cpp rmw_zenohd`?

Start a router on each computer:

.. code-block:: console

   $ ros2 run rmw_zenoh_cpp rmw_zenohd

Nodes that are already running connect to it, you don't need to restart them.

Routers on different computers don't find each other by default.
On one of the computers, start the router with the address of the other one:

.. code-block:: console

   $ export ZENOH_CONFIG_OVERRIDE='connect/endpoints=["tcp/<address_of_the_other_computer>:7447"]'
   $ ros2 run rmw_zenoh_cpp rmw_zenohd

The firewall has to allow TCP port 7447.

``ROS_AUTOMATIC_DISCOVERY_RANGE`` and ``ROS_STATIC_PEERS`` have no effect on ``rmw_zenoh_cpp``.
See :doc:`Working with Zenoh <../../Get-Started/Installation/RMW-Implementations/Non-DDS-Implementations/Working-with-Zenoh>`.

Ask for help
------------

If you still can't find the cause, ask on `Robotics Stack Exchange <https://robotics.stackexchange.com/>`__.
Include the following from both nodes:

* The output of ``ros2 doctor --report``.
* The output of ``ros2 topic info --verbose`` for the topic.
* How the nodes are started, and whether they run in containers or on different computers.

Related content
---------------

Related articles:

* :doc:`Nodes <../../ROS-Framework/About-Nodes>`
* :doc:`Quality of Service settings <../../ROS-Framework/interfaces/topics/About-Quality-of-Service-Settings>`
* :doc:`Troubleshooting installation <../../Get-Started/Installation/Installation-Troubleshooting>`

.. ros-related-articles::
