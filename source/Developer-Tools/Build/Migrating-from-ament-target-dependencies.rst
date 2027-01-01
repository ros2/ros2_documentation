.. meta::
   :contentType: how-to
   :experience: beginner, intermediate
   :area: builds, tools
   :distribution: {DISTRO}
   :product: {PRODUCT}

.. _MigratingAmentTargetDependencies:

Replacing ament_target_dependencies - how-to
============================================

.. short-description::
   Many older ROS packages and tutorials use the CMake macro ``ament_target_dependencies()``, which was removed in ROS 2 Lyrical.
   This article shows how to replace it with ``target_link_libraries()`` and how to find the target names you need.
   After you follow it, your package will build on Lyrical and newer, and still build on older distributions.

.. showmeta::
   :order: area, contentType, experience
   :labels: area=Area, contentType=Content type, experience=Level

.. contents:: Contents
   :depth: 2
   :local:

Summary
-------

If your package uses ``ament_target_dependencies()``, the build stops with this error on Lyrical and newer:

.. code-block:: text

   CMake Error at CMakeLists.txt:7 (ament_target_dependencies):
     Unknown CMake command "ament_target_dependencies".

Nothing is missing from your installation.
The macro was deprecated in Kilted and removed in Lyrical, so you need to change your ``CMakeLists.txt``.

The replacement, ``target_link_libraries()``, is a standard CMake command.
It also works on Humble and Jazzy, so you can use the same ``CMakeLists.txt`` for all of them.

Packages that only use the ``ament_auto_*`` macros from ``ament_cmake_auto`` don't need to change.

Replace the call
----------------

Before:

.. code-block:: cmake

   find_package(rclcpp REQUIRED)
   find_package(std_msgs REQUIRED)

   add_executable(talker src/talker.cpp)
   ament_target_dependencies(talker rclcpp std_msgs)

After:

.. code-block:: cmake

   find_package(rclcpp REQUIRED)
   find_package(std_msgs REQUIRED)

   add_executable(talker src/talker.cpp)
   target_link_libraries(talker PUBLIC rclcpp::rclcpp std_msgs::std_msgs)

Keep the ``find_package()`` calls and the dependencies in ``package.xml`` as they are.
Only the names in the replaced call change: ``ament_target_dependencies()`` takes *package* names, and ``target_link_libraries()`` takes *target* names.

For a library, use ``PUBLIC`` for dependencies that your installed headers include, and ``PRIVATE`` for dependencies that only your source files use.
For an executable, either one works.

Find the target names
---------------------

Most ROS packages, including message packages, have a target with the same name as the package: ``<package>::<package>``.
These are common exceptions:

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Package
     - Use in ``target_link_libraries()``
   * - ``rclcpp_components``
     - ``rclcpp_components::component``
   * - ``Eigen3``
     - ``Eigen3::Eigen``
   * - ``OpenCV``
     - ``${OpenCV_LIBS}``

For any other ROS package, print its targets by adding this line after ``find_package()``, and build again:

.. code-block:: cmake

   find_package(rclcpp_components REQUIRED)
   message(STATUS "Targets: ${rclcpp_components_TARGETS}")

``colcon build`` hides this output by default, so show it on the console:

.. code-block:: console

   $ colcon build --packages-select my_package --event-handlers console_direct+
   ...
   -- Targets: rclcpp_components::component;rclcpp_components::component_manager

For message packages, this prints a long list of generated targets.
Use ``<package>::<package>`` instead.

If the list is empty
^^^^^^^^^^^^^^^^^^^^

Some older packages don't provide targets, only variables.
Use the variables for those packages:

.. code-block:: cmake

   find_package(old_package REQUIRED)
   target_include_directories(talker PRIVATE ${old_package_INCLUDE_DIRS})
   target_link_libraries(talker PRIVATE ${old_package_LIBRARIES})

If you maintain the package, export a target from it instead.
See the "Installing" section of :doc:`Building ROS packages with ament_cmake <Ament-CMake-Documentation>`.

Fix errors after the change
---------------------------

The target was not found
^^^^^^^^^^^^^^^^^^^^^^^^

.. code-block:: text

   Target "talker" links to:

     std_msgs::std_msgs

   but the target was not found.

The ``find_package()`` call for that package is missing, or the target has a different name.
See `Find the target names`_.

All uses must be either all-keyword or all-plain
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

.. code-block:: text

   The plain signature for target_link_libraries has already been used with
   the target "my_test".  All uses of target_link_libraries with a target must
   be either all-keyword or all-plain.

For one target, either every ``target_link_libraries()`` call has a keyword such as ``PUBLIC``, or none does.

* If the other call is in your ``CMakeLists.txt``, add a keyword to it.
* If the target is a test created with ``ament_add_gtest()``, the other call is inside that macro.
  Leave out the keyword in your call:

  .. code-block:: cmake

     ament_add_gtest(my_test test/my_test.cpp)
     target_link_libraries(my_test std_msgs::std_msgs)

A package that uses your library doesn't build
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

.. code-block:: text

   The link interface of target "my_library::my_library" contains:

     rclcpp::rclcpp

   but the target was not found.

Your library links to ``rclcpp`` but doesn't tell other packages to find it.
Add the dependencies of your library to its ``CMakeLists.txt``, before ``ament_package()``:

.. code-block:: cmake

   ament_export_dependencies(rclcpp std_msgs)

Related content
---------------

Related articles:

.. ros-related-articles::
