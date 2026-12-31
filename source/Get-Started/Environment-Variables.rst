.. meta::
   :contentType: reference
   :experience: beginner, intermediate, expert
   :area: framework, tools
   :distribution: {DISTRO}
   :product: {PRODUCT}

.. _EnvironmentVariables:

Environment variables
=====================

.. short-description::
   Environment variables configure how ROS nodes and tools discover each other, log, and behave at runtime and build time.
   This article lists the environment variables that the ROS core packages and build tools use, with their values, defaults, and effects.

.. showmeta::
   :order: area, contentType, experience
   :labels: area=Area, contentType=Content type, experience=Level

.. contents:: Contents
   :depth: 2
   :local:

Using environment variables
---------------------------

A process reads its environment when it starts.
Set a variable before you start the node or tool, and restart anything that is already running.
This includes the ``ros2`` command line daemon: run ``ros2 daemon stop`` after changing a variable that affects discovery or middleware.

For most variables, an empty value is the same as an unset variable.
Most values are case-sensitive.

To see which common ROS variables are set in the current shell, run:

.. code-block:: console

   $ ros2 doctor --report

To set variables for the nodes in a launch file, use the ``SetEnvironmentVariable`` launch action, or the ``set_env`` tag in XML and YAML.

This article covers variables read by the ROS core packages, ``colcon``, and ``rosdep``.
Variables that only affect a package's own tests are left out.
Middleware vendors support more variables than the ones listed here, see their documentation.

Commonly used variables
-----------------------

.. list-table::
   :header-rows: 1
   :widths: 45 55

   * - To do this
     - Use
   * - Keep groups of nodes on the same network apart
     - :envvar:`ROS_DOMAIN_ID`
   * - Limit discovery to this computer
     - :envvar:`ROS_AUTOMATIC_DISCOVERY_RANGE`
   * - Reach a computer that multicast can't reach
     - :envvar:`ROS_STATIC_PEERS`
   * - Choose the middleware
     - :envvar:`RMW_IMPLEMENTATION`
   * - Change where log files are written
     - :envvar:`ROS_LOG_DIR`
   * - Change the console log format
     - :envvar:`RCUTILS_CONSOLE_OUTPUT_FORMAT`

Set by the setup files
----------------------

Sourcing a ``setup`` file sets these variables.
You don't normally set them yourself.

.. envvar:: ROS_DISTRO

   Name of the active ROS distribution, for example ``{DISTRO}``.

.. envvar:: ROS_VERSION

   Major version of ROS.
   Always ``2``.

.. envvar:: ROS_PYTHON_VERSION

   Major version of Python that ROS uses.
   Always ``3``.

.. envvar:: AMENT_PREFIX_PATH

   List of installation prefixes in which ROS looks for packages, with the most recently sourced workspace first.
   If a package can't be found, check that its workspace is in this list.

The setup files also extend standard variables, such as ``PATH``, ``PYTHONPATH``, ``CMAKE_PREFIX_PATH``, and the library search path of the platform, for example ``LD_LIBRARY_PATH`` on Linux.

Discovery and communication
---------------------------

.. envvar:: ROS_DOMAIN_ID

   Domain that nodes join.
   Only nodes in the same domain can communicate.

   * Values: an integer, see :doc:`The ROS_DOMAIN_ID <../ROS-Framework/nodes/About-Domain-ID>` for the safe range
   * Default: ``0``

.. envvar:: ROS_AUTOMATIC_DISCOVERY_RANGE

   How far nodes look for other nodes.
   ``rmw_zenoh_cpp`` ignores this variable.

   * ``SUBNET``: any node that multicast can reach
   * ``LOCALHOST``: only nodes on the same computer
   * ``OFF``: no other nodes, even on the same computer
   * ``SYSTEM_DEFAULT``: don't change the discovery settings of the middleware
   * Default: ``SUBNET``, which the setup files also set if the variable is unset

   Any other value gives a warning and acts as ``LOCALHOST``.
   See :doc:`Improved Dynamic Discovery <../Developer-Tools/Launch/Improved-Dynamic-Discovery>`.

.. envvar:: ROS_STATIC_PEERS

   Addresses of computers to look for nodes on, in addition to automatic discovery.
   ``rmw_zenoh_cpp`` ignores this variable.
   It also has no effect when :envvar:`ROS_AUTOMATIC_DISCOVERY_RANGE` is ``OFF`` or ``SYSTEM_DEFAULT``.

   * Values: IP addresses or host names separated by semicolons, for example ``192.168.0.1;remote.com``
   * Default: no static peers

.. envvar:: ROS_DISABLE_LOANED_MESSAGES

   Whether publishers and subscriptions can use :doc:`loaned messages <../ROS-Framework/client-libraries/Working-with-Client-Libraries/Configure-ZeroCopy-loaned-messages>`.

   * ``0``: enabled for publishers and subscriptions
   * ``1``: disabled for publishers and subscriptions
   * Default: enabled for publishers, disabled for subscriptions

Middleware selection
--------------------

.. envvar:: RMW_IMPLEMENTATION

   Middleware implementation to use, see :doc:`Working with multiple ROS 2 middleware implementations <Installation/RMW-Implementations/Working-with-multiple-RMW-implementations>`.
   If it is set while you build a workspace, it also selects the default implementation for CMake.

   * Values: the name of an installed implementation, for example ``rmw_fastrtps_cpp``, ``rmw_cyclonedds_cpp``, ``rmw_zenoh_cpp``, or ``rmw_connextdds``
   * Default: ``rmw_fastrtps_cpp`` if it is installed

.. envvar:: RCL_ASSERT_RMW_ID_MATCHES

   Name of the middleware implementation that must be in use.
   Initialization fails if a different one is loaded.

   * Default: no check

Logging
-------

These variables apply to a whole process, including every node in it.
See :doc:`Logging <../ROS-Framework/nodes/About-Logging/About-Logging>` for more about how logging works.

.. envvar:: ROS_LOG_DIR

   Directory for log files.

   * Default: ``$ROS_HOME/log``

.. envvar:: ROS_HOME

   Directory for files that ROS writes for the user, such as logs, traces, and camera calibrations.

   * Default: ``~/.ros``

.. envvar:: RCUTILS_CONSOLE_OUTPUT_FORMAT

   Format of console log messages.
   The :ref:`logging article <logging-configuration-environment-variables>` lists the available fields.

   * Default: ``[{severity}] [{time}] [{name}]: {message}``

.. envvar:: RCUTILS_COLORIZED_OUTPUT

   Whether console log messages are colored.

   * ``0``: never
   * ``1``: always
   * Default: only when the output is a terminal

.. envvar:: RCUTILS_LOGGING_USE_STDOUT

   Stream that console log messages go to.

   * ``0``: standard error
   * ``1``: standard output
   * Default: ``0``

.. envvar:: RCUTILS_LOGGING_BUFFERED_STREAM

   Buffering of the console log stream.

   * ``0``: unbuffered
   * ``1``: line buffered
   * Default: the default of the stream

.. envvar:: RCUTILS_DEFAULT_LOGGER_DEFAULT_LEVEL

   Level for loggers that have no level of their own.
   Use the ``--log-level`` ROS argument to set the level for one process or logger.

   * Values: ``DEBUG``, ``INFO``, ``WARN``, ``ERROR``, or ``FATAL``
   * Default: ``INFO``

.. envvar:: RCL_LOGGING_IMPLEMENTATION

   Library that writes log files.

   * Values: ``rcl_logging_spdlog``, ``rcl_logging_noop``, or the name of another installed implementation
   * Default: ``rcl_logging_spdlog``

.. envvar:: RCL_LOGGING_SPDLOG_FLUSH_PERIOD_SECONDS

   Seconds between writes of buffered messages to the log file.
   Errors are always written immediately.

   * Values: ``0`` to write every message immediately, or a positive integer
   * Default: ``5``

.. envvar:: RCL_LOGGING_SPDLOG_EXPERIMENTAL_OLD_FLUSHING_BEHAVIOR

   Set to ``1`` to leave flushing to the ``spdlog`` library, as older distributions did.

   * Default: ``0``

Security
--------

These variables control :doc:`ROS 2 security <../Developer-Tools/Launch/Security/About-Security>`.

.. envvar:: ROS_SECURITY_ENABLE

   Set to ``true`` to turn security on.
   Any other value leaves it off.

   * Default: off

.. envvar:: ROS_SECURITY_STRATEGY

   What to do when a node has no valid security files.

   * ``Enforce``: the node fails to start
   * ``Permissive``: the node starts without security
   * Default: ``Permissive``, which is also used for any unknown value

.. envvar:: ROS_SECURITY_KEYSTORE

   Path to the root of the keystore.

.. envvar:: ROS_SECURITY_ENCLAVE_OVERRIDE

   Enclave to use for every node in the process, instead of the one given with ``--enclave``.

.. envvar:: ROS_SECURITY_LOG_FILE

   File for security log messages.
   Supported by ``rmw_fastrtps_cpp`` and ``rmw_connextdds``.

.. envvar:: ROS_SECURITY_LOG_PUBLISH

   Set to ``true`` to publish security log messages over DDS.
   Supported by ``rmw_fastrtps_cpp`` and ``rmw_connextdds``.

.. envvar:: ROS_SECURITY_LOG_VERBOSITY

   Lowest level of security messages to log.
   Supported by ``rmw_fastrtps_cpp`` and ``rmw_connextdds``.

   * Values: ``DEBUG``, ``INFO``, ``WARN``, ``ERROR``, or ``FATAL``

Command line tools and launch
-----------------------------

.. envvar:: ROS2CLI_COLOR_OUTPUT

   Set to ``1`` to color the output of ``ros2`` commands when it goes to a terminal.
   The ``--color`` option does the same for one command.

   * Default: no color

.. envvar:: OVERRIDE_LAUNCH_PROCESS_OUTPUT

   Where launch sends the output of processes, regardless of what the launch file says.
   ``ros2 launch --show-all-subprocesses-output`` sets it to ``both``.

   * Values: any value of the ``output`` launch parameter, such as ``screen``, ``log``, ``both``, or ``own_log``

.. envvar:: OVERRIDE_LAUNCH_SCREEN_FORMAT

   Format of launch messages on the screen, in Python ``{}`` logging style, or ``default`` or ``default_with_timestamp``.

.. envvar:: OVERRIDE_LAUNCH_LOG_FORMAT

   Format of messages in the launch log file, in Python ``{}`` logging style, or ``default``.

.. envvar:: RQT_BAG_DISABLE_MESSAGE_INDEX

   Set to ``1`` to stop ``rqt_bag`` from using message index plugins.

Tracing
-------

See :doc:`Building ROS 2 with tracing <../Developer-Tools/Debugging/Building-ROS-2-with-Tracing>`.

.. envvar:: ROS_TRACE_DIR

   Directory for traces.

   * Default: ``$ROS_HOME/tracing``

.. envvar:: TRACETOOLS_RUNTIME_DISABLE

   Set to ``1`` to turn tracing off when a process starts.

.. envvar:: TRACETOOLS_VERBOSE

   Set to ``1`` to print a message when tracing is off.

Fast DDS
--------

These variables apply to ``rmw_fastrtps_cpp``.
The `Fast DDS documentation <https://fast-dds.docs.eprosima.com/en/latest/fastdds/env_vars/env_vars.html>`__ describes the ones that start with ``FASTDDS_`` in full.

.. envvar:: RMW_FASTRTPS_USE_QOS_FROM_XML

   Set to ``1`` to take QoS settings that ROS doesn't cover from an XML profile, see :doc:`Configuring Fast DDS <../Developer-Tools/Launch/FastDDS-Configuration>`.

.. envvar:: RMW_FASTRTPS_PUBLICATION_MODE

   How publishers send data.
   It has no effect when :envvar:`RMW_FASTRTPS_USE_QOS_FROM_XML` is ``1``.

   * Values: ``SYNCHRONOUS``, ``ASYNCHRONOUS``, or ``AUTO``
   * Default: ``SYNCHRONOUS``

.. envvar:: FASTDDS_DEFAULT_PROFILES_FILE

   Path to an XML profiles file.

.. envvar:: SKIP_DEFAULT_XML_FILE

   Set to ``1`` to ignore a ``DEFAULT_FASTDDS_PROFILES.xml`` file in the current directory.

.. envvar:: FASTDDS_BUILTIN_TRANSPORTS

   Transports to use.

   * Values: ``DEFAULT``, ``DEFAULTv6``, ``SHM``, ``UDPv4``, ``UDPv6``, ``LARGE_DATA``, ``LARGE_DATAv6``, ``P2P``, or ``NONE``
   * Default: ``DEFAULT``, which uses shared memory on the same computer and UDP between computers

.. envvar:: ROS_DISCOVERY_SERVER

   Addresses of discovery servers, separated by semicolons, see :doc:`Using Fast DDS Discovery Server <../Developer-Tools/Launch/Discovery-Server/Discovery-Server>`.

.. envvar:: ROS_SUPER_CLIENT

   Set to ``TRUE`` to receive all discovery information from the discovery server, which tools such as ``ros2 topic list`` need.

.. envvar:: ROS2_EASY_MODE

   IPv4 address of the computer that runs the main discovery server.
   Starts a discovery server in the background if needed.

.. envvar:: FASTDDS_ENVIRONMENT_FILE

   Path to a JSON file that sets :envvar:`ROS_DISCOVERY_SERVER`, and can be changed while the process runs.

.. envvar:: FASTDDS_STATISTICS

   Statistics topics to enable, separated by semicolons.

.. envvar:: FASTDDS_PKCS11_PIN

   PIN for reading security keys from a PKCS#11 device.

Cyclone DDS
-----------

.. envvar:: CYCLONEDDS_URI

   Configuration for ``rmw_cyclonedds_cpp``, as the path or ``file://`` address of an XML file, or as XML text.
   See the `Cyclone DDS configuration guide <https://cyclonedds.io/docs/cyclonedds/latest/config/index.html>`__.

Zenoh
-----

These variables apply to ``rmw_zenoh_cpp``.
See the `rmw_zenoh documentation <https://github.com/ros2/rmw_zenoh#configuration>`__.

.. envvar:: ZENOH_ROUTER_CHECK_ATTEMPTS

   How many times a node tries to connect to the Zenoh router when it starts, one second apart.
   The node starts even if no router is found.

   * Values: a positive integer, ``0`` to wait until a router is found, or a negative integer to skip the check
   * Default: ``1``

.. envvar:: ZENOH_SESSION_CONFIG_URI

   Path to the Zenoh configuration file for nodes.

.. envvar:: ZENOH_ROUTER_CONFIG_URI

   Path to the Zenoh configuration file for the router.

.. envvar:: ZENOH_CONFIG_OVERRIDE

   Settings that replace values from the configuration file, as ``key=value`` pairs separated by semicolons.
   For example, ``scouting/multicast/enabled=true``.

.. envvar:: RUST_LOG

   Level of the log messages from the Zenoh library, for example ``zenoh=debug``.

   * Default: ``warn`` for nodes, ``info`` for the router

.. envvar:: RMW_ZENOH_BUFFER_POOL_MAX_SIZE_BYTES

   Largest amount of memory, in bytes, to keep for reusing message buffers.

   * Default: ``8388608`` (8 MiB)

.. envvar:: ZENOH_SHM_ALLOC_SIZE

   Size, in bytes, of the shared memory segment of each node.
   Kept for compatibility, use the Zenoh configuration instead.

.. envvar:: ZENOH_SHM_MESSAGE_SIZE_THRESHOLD

   Smallest message size, in bytes, to send through shared memory.
   Must be a power of 2.
   Kept for compatibility, use the Zenoh configuration instead.

RTI Connext DDS
---------------

These variables apply to ``rmw_connextdds``.
See the `rmw_connextdds documentation <https://github.com/ros2/rmw_connextdds#runtime-configuration>`__.

For the variables that start with ``RMW_CONNEXT_DISABLE_``, and for :envvar:`RMW_CONNEXT_CYCLONE_COMPATIBILITY_MODE`, any value that isn't empty turns the option on, including ``0``.

.. envvar:: CONNEXTDDS_DIR

   Path to the Connext installation to build with.
   If it is unset, ``NDDSHOME`` is used.

.. envvar:: CONNEXTDDS_ARCH

   Connext target architecture to build for.

   * Default: detected from the Connext installation

.. envvar:: RMW_CONNEXT_INITIAL_PEERS

   Addresses to contact during discovery, separated by commas.

.. envvar:: RMW_CONNEXT_PARTICIPANT_QOS_OVERRIDE_POLICY

   Which settings of the default participant QoS profile ROS changes.

   * Values: ``all``, ``basic``, or ``never``
   * Default: ``all``

.. envvar:: RMW_CONNEXT_ENDPOINT_QOS_OVERRIDE_POLICY

   Which publishers and subscriptions use ROS QoS settings on top of the default QoS profile.

   * Values: ``always``, ``never``, or ``dds_topics: <regex>`` to ignore ROS QoS settings only for matching topics
   * Default: ``always``

.. envvar:: RMW_CONNEXT_USER_TOPICS_PUBLISH_MODE

   How publishers send data.

   * Values: ``synchronous``, ``asynchronous``, or ``auto``

.. envvar:: RMW_CONNEXT_DISCOVERY_TOPICS_PUBLISH_MODE

   How discovery data is sent.

   * Values: ``synchronous``, ``asynchronous``, or ``auto``

.. envvar:: RMW_CONNEXT_REQUEST_REPLY_MAPPING

   How service requests and replies are sent.

   * Values: ``extended`` or ``basic``
   * Default: ``extended``

.. envvar:: RMW_CONNEXT_CYCLONE_COMPATIBILITY_MODE

   Makes services work with nodes that use ``rmw_cyclonedds_cpp``.

.. envvar:: RMW_CONNEXT_DISABLE_FAST_ENDPOINT_DISCOVERY

   Turns off faster discovery, which reduces network traffic.

.. envvar:: RMW_CONNEXT_DISABLE_LARGE_DATA_OPTIMIZATIONS

   Turns off automatic tuning for large messages.

.. envvar:: RMW_CONNEXT_DISABLE_RELIABILITY_OPTIMIZATIONS

   Turns off automatic tuning of reliable communication.

Building workspaces
-------------------

``colcon --help`` also lists the ``colcon`` variables.

.. envvar:: COLCON_HOME

   Directory for ``colcon`` configuration.

   * Default: ``~/.colcon``

.. envvar:: COLCON_DEFAULTS_FILE

   Path to a YAML file with default command line arguments.

   * Default: ``$COLCON_HOME/defaults.yaml``

.. envvar:: COLCON_LOG_PATH

   Directory for ``colcon`` log files.
   Set it to ``/dev/null``, or ``nul`` on Windows, to turn log files off.

   * Default: ``log``

.. envvar:: COLCON_LOG_LEVEL

   Level of the messages from ``colcon`` itself.

   * Values: ``debug``, ``info``, ``warn``, ``error``, ``critical``, or a positive number

.. envvar:: COLCON_DEFAULT_EXECUTOR

   Default for the ``--executor`` option, for example ``sequential``.

.. envvar:: COLCON_DEFAULT_OUTPUT_STYLE

   Default output style.

.. envvar:: COLCON_EXTENSION_BLOCKLIST

   ``colcon`` extensions to turn off.

.. envvar:: COLCON_FEATURE_FLAGS

   ``colcon`` features to try before they are ready for general use.

.. envvar:: COLCON_WARNINGS

   Python warnings filter for ``colcon``, in the format of ``PYTHONWARNINGS``.

.. envvar:: COLCON_ALL_SHELLS

   Set to any value to create setup files for all supported shells.

.. envvar:: COLCON_TRACE

   Set to any value to print each file that is sourced by a setup file created by ``colcon``.

.. envvar:: AMENT_TRACE_SETUP_FILES

   Set to any value to print each file that is sourced by a setup file created by ``ament``.

.. envvar:: STATIC_ROSIDL_TYPESUPPORT_C

   C type supports to build interfaces with, separated by colons.

   * Default: all installed type supports

.. envvar:: STATIC_ROSIDL_TYPESUPPORT_CPP

   C++ type supports to build interfaces with, separated by colons.

   * Default: all installed type supports

.. envvar:: FASTRTPS_STATIC_DISABLE

   Set to ``1`` to skip building the Fast DDS type support packages.

.. envvar:: GZ_RELAX_VERSION_MATCH

   Set to any value to let the Gazebo vendor packages use an installed Gazebo library with a compatible version, instead of the exact version.

.. envvar:: GZ_BUILD_FROM_SOURCE

   Same effect as :envvar:`GZ_RELAX_VERSION_MATCH`, for people who build Gazebo from source.

.. envvar:: ROS_DISTRO_OVERRIDE

   Value of :envvar:`ROS_DISTRO` to use when building the ``ros_environment`` package.

Installing dependencies
-----------------------

.. envvar:: ROSDISTRO_INDEX_URL

   Address of the index of ROS distributions, see :doc:`Using a custom rosdistro version <../Migration-and-Upgrades/Using-Custom-Rosdistro>`.

.. envvar:: ROSDEP_SOURCE_PATH

   Directories in which ``rosdep`` looks for its sources lists.

.. envvar:: ROSDEP_DEBUG

   Set to any value to print debugging information from ``rosdep``.

.. envvar:: ROS_OS_OVERRIDE

   Operating system that ``rosdep`` should assume, as ``name:version:codename``, for example ``ubuntu:24.04:noble``.

.. envvar:: PIP_BREAK_SYSTEM_PACKAGES

   Set to ``1`` to let ``rosdep`` install ``pip`` packages outside of a virtual environment on systems that prevent it.

Testing and development
-----------------------

.. envvar:: RMW_TEST_FIXTURE_DISABLE_ISOLATION

   Set to any value to let :doc:`isolated tests <../Developer-Tools/Debugging/Testing/Isolated-Tests>` communicate with other nodes.

.. envvar:: RMW_IMPLEMENTATIONS

   Middleware implementations that ``rclpy`` reports as available, separated like the entries in ``PATH``.

   * Default: all installed implementations

.. envvar:: ROS_PYTHON_CHECK_FIELDS

   Set to ``1`` to check the type and range of every field that is assigned in a Python message.

   * Default: no checks

.. envvar:: AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS

   Set to any value to run ``ament_cppcheck`` with versions of ``cppcheck`` that have known performance problems.

.. envvar:: PERFORMANCE_TEST_FIXTURE_ENABLE_TRACE

   Set to ``1`` to print each memory operation in tests that use ``performance_test_fixture``.

Related content
---------------

Related articles:

* :doc:`Setting up your environment <Configuring-ROS2-Environment>`

.. ros-related-articles::
