.. meta::
   :contentType: tutorial
   :experience: beginner
   :area: client-libraries, framework
   :distribution: {DISTRO}
   :product: {PRODUCT}

.. redirect-from::

    Tutorials/Pluginlib
    Tutorials/Beginner-Client-Libraries/Pluginlib

Creating and using plugins (C++) — tutorial
===========================================

.. short-description::
   ``pluginlib`` lets ROS packages load classes at runtime without directly linking against their implementations.
   This tutorial shows how to define a C++ base class, export plugin implementations, and load them with ``pluginlib``.
   After completing it, you can build, register, inspect, and run a simple plugin-based application.

.. showmeta::
   :order: area, contentType, experience
   :labels: area=Area, contentType=Content type, experience=Level

**Goal:** Learn to create and load a simple plugin using ``pluginlib``.

**Tutorial level:** Beginner

**Time:** 20 minutes

.. contents:: Contents
   :depth: 2
   :local:

Background
----------

This tutorial is derived from `<http://wiki.ros.org/pluginlib>`_ and `Writing and Using a Simple Plugin Tutorial <http://wiki.ros.org/pluginlib/Tutorials/Writing%20and%20Using%20a%20Simple%20Plugin>`_.

``pluginlib`` is a C++ library for loading and unloading plugins from within a ROS package.
Plugins are dynamically loadable classes that are loaded from a runtime library (i.e. shared object, dynamically linked library).
With pluginlib, you do not have to explicitly link your application against the library containing the classes -- instead ``pluginlib`` can open a library containing exported classes at any point without the application having any prior awareness of the library or the header file containing the class definition.
Plugins are useful for extending/modifying application behavior without needing the application source code.

Prerequisites
-------------

This tutorial assumes basic C++ knowledge and that you have successfully :doc:`installed ROS 2 <../../../Get-Started/Installation>`.

Tasks
-----

In this tutorial, you will create two new packages, one that defines the base class, and another that provides the plugins.
The base class will define a generic polygon class, and then our plugins will define specific shapes.

1 Create the Base Class Package
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Create a new empty package in your ``~/ros2_ws/src`` folder with the following command:

.. code-block:: console

  $ ros2 pkg create --build-type ament_cmake --license Apache-2.0 --dependencies pluginlib --node-name area_node polygon_base


Open your favorite editor, edit ``~/ros2_ws/src/polygon_base/include/polygon_base/regular_polygon.hpp``, and paste the following inside of it:

.. code-block:: C++

    #ifndef POLYGON_BASE_REGULAR_POLYGON_HPP
    #define POLYGON_BASE_REGULAR_POLYGON_HPP

    #include <class_loader/interface_traits.hpp>

    namespace polygon_base
    {
      class RegularPolygon
      {
        public:
          virtual double area() = 0;
          virtual ~RegularPolygon() = default;

        protected:
          RegularPolygon() = default;
      };
    }  // namespace polygon_base

    // Interface traits specialized for our interface `polygon_base::RegularPolygon`
    // to define constructor parameters.
    template<>
    struct class_loader::InterfaceTraits<polygon_base::RegularPolygon>
    {
      // The constructor of the plugins will take a `double`.
      // You can use constructor with more arguments by listing them inside the
      // angle brackets.
      // Eg.: class_loader::ConstructorParameters<std::string, std::vector<int>>
      using constructor_parameters = class_loader::ConstructorParameters<double>;
    };

    #endif  // POLYGON_BASE_REGULAR_POLYGON_HPP

The code above creates an abstract class called ``RegularPolygon``.
One thing to notice is the presence of the ``class_loader::InterfaceTraits`` struct specialization.
To allow passing arguments to constructor, we need to tell ``pluginlib`` (and the underlying ``class_loader``), what type of arguments will be expected.
This is done by creating the specialization as shown in the example above.
If we do not create this specialization, the plugins must be constructible without any arguments.

.. note:: Parameters of the base class constructor can be different from what is declared for the plugins using the ``InterfaceTraits``.

We need to make this header available to other classes by exporting it as an interface library.
To do so, open ``~/ros2_ws/src/polygon_base/CMakeLists.txt`` for editing
and add the following lines after the ``find_package(pluginlib REQUIRED)`` command:

.. code-block:: cmake

    # Library (this will be used as the base class for plugins)
    add_library(${PROJECT_NAME} INTERFACE)
    add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})
    target_compile_features(${PROJECT_NAME} INTERFACE c_std_17 cxx_std_20)
    target_include_directories(${PROJECT_NAME} INTERFACE
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
      $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
    )
    target_link_libraries(${PROJECT_NAME} INTERFACE pluginlib::pluginlib)

    # Install headers
    install(DIRECTORY include/
      DESTINATION include/${PROJECT_NAME}
    )

    # Install library and export targets
    install(TARGETS ${PROJECT_NAME}
      EXPORT export_${PROJECT_NAME}
      ARCHIVE DESTINATION lib
      LIBRARY DESTINATION lib
      RUNTIME DESTINATION bin
    )
    install(EXPORT export_${PROJECT_NAME}
      NAMESPACE ${PROJECT_NAME}::
      DESTINATION share/${PROJECT_NAME}/cmake
    )

And add these commands before the ``ament_package`` command:

.. code-block:: cmake

    # Export modern CMake targets and dependencies
    ament_export_targets(
      export_${PROJECT_NAME}
    )
    ament_export_dependencies(
      pluginlib
    )

``ament_export_targets`` exports the ``polygon_base::polygon_base`` target (including its installed header path, ``include/${PROJECT_NAME}``), and ``ament_export_dependencies`` ensures downstream packages that link against ``polygon_base::polygon_base`` also find its ``pluginlib::pluginlib`` dependency.

We will return to this package later to write our test node.

2 Create the Plugin Package
^^^^^^^^^^^^^^^^^^^^^^^^^^^

Now we're going to write two non-virtual implementations of our abstract class.
Create a second empty package in your ``~/ros2_ws/src`` folder with the following command:

.. code-block:: console

  $ ros2 pkg create --build-type ament_cmake --license Apache-2.0 --dependencies polygon_base pluginlib --library-name polygon_plugins polygon_plugins

2.1 Source code for the plugins
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Open ``~/ros2_ws/src/polygon_plugins/src/polygon_plugins.cpp`` for editing, and paste the following inside of it:

.. code-block:: C++

    #include <polygon_base/regular_polygon.hpp>
    #include <cmath>

    namespace polygon_plugins
    {
      class Square : public polygon_base::RegularPolygon
      {
        public:
          Square(double side_length)
            : side_length_(side_length)
          {
          }

          double area() override
          {
            return side_length_ * side_length_;
          }

        protected:
          double side_length_;
      };

      class Triangle : public polygon_base::RegularPolygon
      {
        public:
          Triangle(double side_length)
            : side_length_(side_length)
          {
          }

          double area() override
          {
            return 0.5 * side_length_ * getHeight();
          }

          double getHeight()
          {
            return sqrt((side_length_ * side_length_) - ((side_length_ / 2) * (side_length_ / 2)));
          }

        protected:
          double side_length_;
      };
    }

    #include <pluginlib/class_list_macros.hpp>

    PLUGINLIB_EXPORT_CLASS(polygon_plugins::Square, polygon_base::RegularPolygon)
    PLUGINLIB_EXPORT_CLASS(polygon_plugins::Triangle, polygon_base::RegularPolygon)

The implementation of the Square and Triangle classes is fairly straightforward: save the side length, and use it to calculate the area.
The only piece that is pluginlib specific is the last three lines, which invokes some magical macros that register the classes as actual plugins.
Let's go through the arguments to the ``PLUGINLIB_EXPORT_CLASS`` macro:

1. The fully-qualified type of the plugin class, in this case, ``polygon_plugins::Square``.
2. The fully-qualified type of the base class, in this case, ``polygon_base::RegularPolygon``.

2.2 Plugin Declaration XML
~~~~~~~~~~~~~~~~~~~~~~~~~~

The steps above enable plugin instances to be created when the containing library is loaded, but the plugin loader still needs a way to find that library and to know what to reference within that library.
To this end, we'll also create an XML file that, along with a special export line in the package manifest, makes all the necessary information about our plugins available to the ROS toolchain.

Create ``~/ros2_ws/src/polygon_plugins/plugins.xml`` with the following code:

.. code-block:: XML

    <library path="polygon_plugins">
      <class type="polygon_plugins::Square" base_class_type="polygon_base::RegularPolygon">
        <description>This is a square plugin.</description>
      </class>
      <class type="polygon_plugins::Triangle" base_class_type="polygon_base::RegularPolygon" name="awesome_triangle">
        <description>This is a triangle plugin.</description>
      </class>
    </library>

A couple things to note:

1. The ``library`` tag gives the relative path to a library that contains the plugins that we want to export.
   In ROS 2, that is just the name of the library.
   In ROS 1, it contained the prefix ``lib`` or sometimes ``lib/lib`` (i.e. ``lib/libpolygon_plugins``), but here it is simpler.
2. The ``class`` tag declares a plugin that we want to export from our library.
   Let's go through its parameters:

  * ``type``: The fully qualified type of the plugin.
    For us, that's ``polygon_plugins::Square``.
  * ``base_class``: The fully qualified base class type for the plugin.
    For us, that's ``polygon_base::RegularPolygon``.
  * ``description``: A description of the plugin and what it does.
  * ``name`` (optional): A lookup name (i.e. magic name) used by the class loader.

2.3 CMake Plugin Declaration
~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The last step is to export your plugins via ``CMakeLists.txt``.
This is a change from ROS 1, where the exporting was done via ``package.xml``.
Add the following line to your ``~/ros2_ws/src/polygon_plugins/CMakeLists.txt`` after the line reading ``find_package(pluginlib REQUIRED)``:

.. code-block:: cmake

    pluginlib_export_plugin_description_file(polygon_base plugins.xml)

The arguments to the ``pluginlib_export_plugin_description_file`` command are:

1. The package with the base class, i.e. ``polygon_base``.
2. The relative path to the Plugin Declaration xml, i.e. ``plugins.xml``.

3 Use the Plugins
^^^^^^^^^^^^^^^^^

Now it's time to use the plugins.
This can be done in any package, but here we're going to do it in the base package.
Edit ``~/ros2_ws/src/polygon_base/src/area_node.cpp`` to contain the following:

.. code-block:: C++

    #include <pluginlib/class_loader.hpp>
    #include <polygon_base/regular_polygon.hpp>

    int main(int argc, char** argv)
    {
      // To avoid unused parameter warnings
      (void) argc;
      (void) argv;

      pluginlib::ClassLoader<polygon_base::RegularPolygon> poly_loader("polygon_base", "polygon_base::RegularPolygon");

      try
      {
        std::shared_ptr<polygon_base::RegularPolygon> triangle = poly_loader.createSharedInstance("awesome_triangle", 10.0);

        std::shared_ptr<polygon_base::RegularPolygon> square = poly_loader.createSharedInstance("polygon_plugins::Square", 10.0);

        printf("Triangle area: %.2f\n", triangle->area());
        printf("Square area: %.2f\n", square->area());
      }
      catch(pluginlib::PluginlibException& ex)
      {
        printf("The plugin failed to load for some reason. Error: %s\n", ex.what());
      }

      return 0;
    }

The ``ClassLoader`` is the key class to understand, defined in the ``class_loader.hpp`` `header file <https://github.com/ros/pluginlib/blob/ros2/pluginlib/include/pluginlib/class_loader.hpp>`_:

 * It is templated with the base class, i.e. ``polygon_base::RegularPolygon``.
 * The first argument is a string for the package name of the base class, i.e. ``polygon_base``.
 * The second argument is a string with the fully qualified base class type for the plugin, i.e. ``polygon_base::RegularPolygon``.

There are a number of ways to instantiate an instance of the class.
In this example, we're using shared pointers.
We just need to call ``createSharedInstance`` with a reference to the plugin: This can be either the fully-qualified type of the plugin class (the ``type`` attribute of the declaration XML file, e.g. ``polygon_plugins::Square``), or the optional magic name (the ``name`` attribute of the declaration XML file, e.g., ``awesome_triangle``).
The rest of the parameters in the call must match the types defined in the ``InterfaceTraits<polygon_base::RegularPolygon>`` and are passed to the constructor of the plugin.

Important note: the ``polygon_base`` package in which this node is defined does NOT depend on the ``polygon_plugins`` class.
The plugins will be loaded dynamically without any dependency needing to be declared.
Furthermore, we're instantiating the classes with hardcoded plugin names, but you can also do so dynamically with parameters, etc.

4 Build and run
^^^^^^^^^^^^^^^

Navigate back to the root of your workspace, ``ros2_ws``, and build your new packages:

.. code-block:: console

    $ colcon build --packages-select polygon_base polygon_plugins

From ``ros2_ws``, be sure to source the setup files:

.. tabs::

  .. group-tab:: Linux

    .. code-block:: console

      $ source install/setup.bash

  .. group-tab:: macOS

    .. code-block:: console

      $ . install/setup.bash

  .. group-tab:: Windows

    .. code-block:: console

      $ call install/setup.bat

The ``ros2 plugin`` command is provided by the ``ros2plugin`` package.
If this command is unavailable on a Debian package installation, install it with:

.. code-block:: console

   $ sudo apt install ros-{DISTRO}-ros2plugin

You can verify that your plugins were successfully registered by listing them:

.. code-block:: console

     $ ros2 plugin list
     polygon_plugins:
        Plugin(name='polygon_plugins::Square', type='polygon_plugins::Square', base='polygon_base::RegularPolygon')
        Plugin(name='polygon_plugins::Triangle', type='polygon_plugins::Triangle', base='polygon_base::RegularPolygon')

Now run the node:

.. code-block:: console

     $ ros2 run polygon_base area_node
     Triangle area: 43.30
     Square area: 100.00

Summary
-------

Congratulations!
You've just written and used your first plugins.

Related content
---------------

Related articles:

.. ros-related-articles::
