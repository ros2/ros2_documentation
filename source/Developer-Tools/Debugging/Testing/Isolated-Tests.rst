.. meta::
   :contentType: how-to
   :experience: intermediate
   :area: debugging, builds, tools
   :distribution: {DISTRO}
   :product: {PRODUCT}

Running tests in an isolated ROS domain - how-to
================================================

.. short-description::
   Tests that use ROS communication can see the nodes and topics of other tests that run at the same time.
   This article shows how to register tests with the isolated test runner from ``ament_cmake_ros``, so that each test gets its own ROS domain.
   After you follow it, your gtest, gmock, pytest, launch and other tests no longer interfere with each other when they run in parallel.

.. showmeta::
   :order: area, contentType, experience
   :labels: area=Area, contentType=Content type, experience=Level

.. contents:: Contents
   :depth: 2
   :local:

Summary
-------

Nodes in the same :doc:`ROS domain <../../../ROS-Framework/nodes/About-Domain-ID>` discover each other.
Without isolation, every test uses the domain set in ``ROS_DOMAIN_ID``, or domain 0 if it is not set.
When tests run at the same time, a test can receive messages from another test, or count publishers that it did not create.
This happens when ``colcon test`` runs packages in parallel, when CTest runs tests in parallel (``--ctest-args -j4``), or when several CI jobs share one host.
The tests then fail at random.

The ``ament_cmake_ros`` package provides a test runner, ``run_test_isolated.py``, that runs each test in its own ROS domain.
It also provides CMake functions that use this runner.

Add the dependency
------------------

Add ``ament_cmake_ros`` as a test dependency in ``package.xml``:

.. code-block:: xml

   <test_depend>ament_cmake_ros</test_depend>

Find it in ``CMakeLists.txt``, inside the ``BUILD_TESTING`` block:

.. code-block:: cmake

   if(BUILD_TESTING)
     find_package(ament_cmake_ros REQUIRED)
     # Register the tests here
   endif()

``find_package(ament_cmake_ros)`` also finds ``ament_cmake_gtest``, ``ament_cmake_gmock`` and ``ament_cmake_pytest``.
It sets ``ament_cmake_ros_DIR`` to the folder that holds ``run_test_isolated.py``.

Use the isolated test functions
-------------------------------

Use the isolated version of the usual function.
It takes the same arguments.

* ``ament_add_ros_isolated_gtest`` instead of ``ament_add_gtest``
* ``ament_add_ros_isolated_gtest_test`` instead of ``ament_add_gtest_test``
* ``ament_add_ros_isolated_gmock`` instead of ``ament_add_gmock``
* ``ament_add_ros_isolated_gmock_test`` instead of ``ament_add_gmock_test``
* ``ament_add_ros_isolated_pytest_test`` instead of ``ament_add_pytest_test``
* ``ament_add_ros_isolated_test`` instead of ``ament_add_test``

For example:

.. code-block:: cmake

   ament_add_ros_isolated_gtest(test_talker test/test_talker.cpp)
   target_link_libraries(test_talker rclcpp::rclcpp ${std_msgs_TARGETS})

   ament_add_ros_isolated_pytest_test(test_domain_py test/test_domain.py)

   ament_add_ros_isolated_test(test_cli
     COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/test/test_cli.sh
     GENERATE_RESULT_FOR_RETURN_CODE_ZERO)

``GENERATE_RESULT_FOR_RETURN_CODE_ZERO`` writes a passing result file when the command exits with code 0.
Without it, the command must write its own JUnit result file.

Isolate launch tests
--------------------

There is no isolated version of ``add_launch_test``.
Instead, set its ``RUNNER`` argument to ``run_test_isolated.py``:

.. code-block:: cmake

   find_package(launch_testing_ament_cmake REQUIRED)
   add_launch_test(test/test_launch.py
     RUNNER ${ament_cmake_ros_DIR}/run_test_isolated.py)

``add_launch_test`` passes the arguments it does not know, such as ``RUNNER``, on to ``ament_add_test``.
The same works for any other function that does this.
For launch tests, also add ``<test_depend>launch_testing_ament_cmake</test_depend>`` to ``package.xml``.
See :doc:`Integration` for a full launch test example.

Replace wrappers that set their own runner
------------------------------------------

Some CMake functions call ``ament_add_test`` with a fixed ``RUNNER`` and stop with an error when given extra arguments.
One example is ``catch_ros2_add_integration_test`` from ``catch_ros2``.
Instead of these functions, call ``ament_add_ros_isolated_test`` with the same command.

For example, ``catch_ros2_add_integration_test(test_integration LAUNCH_FILE integration_test.launch.xml)`` can be replaced with:

.. code-block:: cmake

   ament_add_ros_isolated_test(test_integration
     TIMEOUT 60
     COMMAND ros2 launch ${PROJECT_NAME} integration_test.launch.xml
       result_file:=${AMENT_TEST_RESULTS_DIR}/${PROJECT_NAME}/test_integration.xml
     RESULT_FILE ${AMENT_TEST_RESULTS_DIR}/${PROJECT_NAME}/test_integration.xml)

The ``result_file`` launch argument tells the Catch2 test node where to write its result file.
``RESULT_FILE`` tells the test runner where to read it.

How the domain is chosen
------------------------

The runner starts the test through ``run_rmw_isolated`` from ``rmw_test_fixture_implementation``.
This uses the test fixture of the RMW implementation if it has one, and a default fixture otherwise.

The default fixture picks a free domain from 1 to 101, starting from an offset based on the process ID.
It holds the domain with a TCP port lock while the test runs, so other isolated tests skip it.
Tests that run at the same time get different domains, and tests that run one after another usually do too.
The fixture replaces any ``ROS_DOMAIN_ID`` that is already set.

.. note::

   The port lock only works between isolated tests that share a network namespace: on the same host, and in the same container if the tests run in containers.
   Tests that run at the same time in separate containers can get the same domain.
   A process started by hand in the same domain, or a test on another host on the same network, can still see the test.
   To keep discovery on the local host, set ``ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST``, as described in :doc:`Using Improved Dynamic Discovery <../../Launch/Improved-Dynamic-Discovery>`.

Turn isolation off
------------------

Set ``RMW_TEST_FIXTURE_DISABLE_ISOLATION`` to a non-empty value.
Tests then use ``ROS_DOMAIN_ID`` from the environment, or domain 0:

.. code-block:: console

   $ RMW_TEST_FIXTURE_DISABLE_ISOLATION=1 ROS_DOMAIN_ID=42 colcon test --packages-select my_package

Related content
---------------

Related articles:

* :doc:`Writing Basic Integration Tests with launch_testing <Integration>`
* :doc:`C++ unit testing with GTest <Cpp>`
  and :doc:`Python unit testing with Pytest <Python>`
* :doc:`Running tests from the command line <CLI>`
* :doc:`About domain ID <../../../ROS-Framework/nodes/About-Domain-ID>`

.. ros-related-articles::
