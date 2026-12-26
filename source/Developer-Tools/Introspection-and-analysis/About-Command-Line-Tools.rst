.. redirect-from::

    Introspection-with-command-line-tools
    Tutorials/Introspection-with-command-line-tools
    Concepts/About-Command-Line-Tools
    Concepts/Basic/About-Command-Line-Tools

.. meta::
   :contentType: about
   :experience: beginner
   :area: introspection
   :distribution: {DISTRO}
   :product: {PRODUCT}

Introspection with command line tools
=====================================

.. short-description::
   ROS command-line tools let you inspect and interact with nodes, topics, services, packages, and other parts of a running system.
   This article introduces the ``ros2`` command, its main sub-commands, and the daemon used for faster graph queries.
   After reading it, you can publish and echo topic data, inspect available tools, and manage the daemon.
.. showmeta::
   :order: area, contentType, experience
   :labels: area=Area, contentType=Content type, experience=Level

.. contents:: Contents
   :depth: 2
   :local:

ROS 2 includes a suite of command-line tools for introspecting a ROS 2 system.

Usage
-----

The main entry point for the tools is the command ``ros2``, which itself has various sub-commands for introspecting and working with nodes, topics, services, and more.

To see all available sub-commands run:

.. code-block:: console

   $ ros2 --help

Examples of sub-commands that are available include:

* ``action``: Introspect/interact with ROS actions
* ``bag``: Record/play a rosbag
* ``component``: Manage component containers
* ``daemon``: Introspect/configure the ROS 2 daemon
* ``doctor``: Check ROS setup for potential issues
* ``interface``: Show information about ROS interfaces
* ``launch``: Run/introspect a launch file
* ``lifecycle``: Introspect/manage nodes with managed lifecycles
* ``multicast``: Multicast debugging commands
* ``node``: Introspect ROS nodes
* ``param``: Introspect/configure parameters on a node
* ``pkg``: Introspect ROS packages
* ``plugin``: Introspect ROS plugins
* ``run``: Run ROS nodes
* ``security``: Configure security settings
* ``service``: Introspect/call ROS services
* ``test``: Run a ROS launch test
* ``topic``: Introspect/publish ROS topics
* ``trace``: Tracing tools to get information on ROS nodes execution (only available on Linux)

Example
-------

To produce the typical talker-listener example using command-line tools, the ``topic`` sub-command can be used to publish and echo messages on a topic.

Publish messages in one terminal with:

.. code-block:: console

   $ ros2 topic pub /chatter std_msgs/msg/String "data: Hello world"
   publisher: beginning loop
   publishing #1: std_msgs.msg.String(data='Hello world')

   publishing #2: std_msgs.msg.String(data='Hello world')

Echo messages received in another terminal with:

.. code-block:: console

   $ ros2 topic echo /chatter
   data: Hello world

   data: Hello world

ROS 2 Daemon: Background Discovery Service
------------------------------------------

ROS 2 uses a distributed discovery process for nodes to connect to each other.
As this process purposefully does not use a centralized discovery mechanism, it can take time for ROS nodes to discover all other participants in the ROS graph.
To address this, ROS 2 runs a background daemon process that maintains information about the ROS graph to provide faster responses to queries, such as the list of node names.

The ROS 2 daemon is automatically started when you first use command-line tools like ``ros2 node list``, ``ros2 topic list``, or other introspection commands.
If no daemon is running, these tools will instantiate a new daemon process in the background before executing the requested command.
When ROS 2 security is enabled, these tools do not start or use the daemon, as described in `Using the Daemon with ROS 2 Security`_.

The daemon communicates using the localhost network interface (127.0.0.1) and uses the :doc:`ROS_DOMAIN_ID <../../../ROS-Framework/nodes/About-Domain-ID>` environment variable as a port number offset.
This means that if you want to control a specific daemon instance (for example, using ``ros2 daemon stop``), you must ensure that your :doc:`ROS_DOMAIN_ID <../../../ROS-Framework/nodes/About-Domain-ID>` matches the domain ID used by that daemon.
Different :doc:`ROS_DOMAIN_ID <../../../ROS-Framework/nodes/About-Domain-ID>` values will result in separate daemon instances running on different ports.

You can run ``ros2 daemon --help`` for more options for interacting with the daemon, including commands to start, stop, or check the status of the daemon process.

Running the Daemon in the Foreground
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

For debugging purposes, it can be useful to run the ROS 2 daemon in the foreground so that its output is printed directly to stdout and stderr.
This can be done using the ``_ros2_daemon`` command, which is the entry point for the daemon process itself:

.. code-block:: console

   $ _ros2_daemon --ros-domain-id 0 --rmw-implementation rmw_fastrtps_cpp

This will start the daemon without daemonizing, allowing you to observe all discovery activity and XML-RPC requests in real time.
Replace ``--ros-domain-id`` and ``--rmw-implementation`` values with those appropriate for your setup.

.. note::

   Make sure to stop any existing daemon instance (``ros2 daemon stop``) before starting one in the foreground to avoid port conflicts.

Using the Daemon with ROS 2 Security
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

The daemon answers queries from any process on the local host, and it does not authenticate them.
A daemon started from a shell with ROS 2 security enabled discovers the graph with the security enclave of that shell, and would expose what it discovers to processes that have no security credentials.

For this reason, when ``ROS_SECURITY_ENABLE`` is ``true``, command-line tools neither start a daemon nor use one that is already running, as if ``--no-daemon`` were given.
Each command discovers the graph with its own security enclave instead.
This takes longer than a query to the daemon, so use ``--spin-time`` to give the command enough time to discover a secured network:

.. code-block:: console

   $ ros2 node list --spin-time 3

``ros2 daemon start`` still starts the daemon when security is enabled, but prints a warning, because the daemon then exposes the graph it discovers to any local process.

See :doc:`Introducing ROS 2 security <../Launch/Security/Introducing-ros2-security>` for how to use command-line tools in a secured network.

Implementation
--------------

The source code for the ``ros2`` command is available at https://github.com/ros2/ros2cli.

The ``ros2`` tool has been implemented as a framework that can be extended via plugins.
For example, the `sros2 <https://github.com/ros2/sros2>`__ package provides a ``security`` sub-command that is automatically detected by the ``ros2`` tool if the ``sros2`` package is installed.

Related content
---------------

Related articles:

.. ros-related-articles::
