.. meta::
   :contentType: how-to
   :experience: intermediate, expert
   :area: builds, tools
   :distribution: {DISTRO}
   :product: {PRODUCT}

Vendoring a Third-Party Dependency - how-to
===========================================

.. short-description::
   A vendor package makes third-party software available to ROS packages when the platform's package manager does not provide a suitable version.
   This article explains when a vendor package is appropriate, and how to create, use, and retire one.

.. showmeta::
   :order: area, contentType, experience
   :labels: area=Area, contentType=Content type, experience=Level

.. contents:: Contents
   :depth: 2
   :local:

Summary
-------

A vendor package is a ROS package that provides third-party software to other ROS packages.
Its name is usually the name of the third-party software followed by ``_vendor``, for example ``spdlog_vendor``.

.. warning::

   Vendoring is discouraged, and should be a last resort.
   Vendor packages can conflict with system packages in ways that are hard to diagnose, and someone has to keep them up to date.

Consider the alternatives
-------------------------

Use the first of these options that works:

#. **Use the system package.**
   Depend on its rosdep key.
   If the package exists but has no key, `add one <https://github.com/ros/rosdistro/blob/master/CONTRIBUTING.md#rosdep-rules-contributions>`__.
   If its version is older than you want, consider supporting that version.
#. **Get the software into the platform.**
   Package it for Debian and Fedora, or ask for a newer version there.
   This is slow, but it removes the need for a vendor package in future ROS distributions.
#. **Release the software as a ROS package.**
   If its developers are willing to add a ``package.xml``, it can be released directly with the ``cmake`` build type.
   It then installs straight into the ROS prefix, so the checks in :ref:`vendoring-conflicts` matter even more.
   Its ROS package name must differ from any existing rosdep key, because the key takes precedence.
#. **Create a vendor package**, as described in this article.
#. **Keep the dependency out of the ROS distribution.**
   Users can build your package from source, or you can host your own package repository.

Avoid these workarounds in packages that you intend to release:

* Depending on a ``pip`` rosdep key, because such packages cannot be released as binaries.
* Depending on a PPA or other third-party repository, because the build farm does not use them.
* Downloading a dependency in the build of an ordinary package, for example with ``FetchContent``.
  Two packages that do this can load conflicting copies into the same process.

Decide whether to vendor
------------------------

Create a vendor package only if all of these are true:

* A package that is released, or about to be released, needs the software.
* At least one platform that the build farm builds binaries for has no suitable system package.
* The license allows redistribution, and meets the `requirements for released packages <https://github.com/ros/rosdistro/blob/master/CONTRIBUTING.md#guidelines-for-package-contents>`__.
* No other package in the ROS distribution already provides it.
* It does not break packages that use the system version, if there is one.
* Someone will maintain it, including security fixes, for the life of each ROS distribution it is released into.

Create the vendor package
-------------------------

If the software builds with CMake, use ``ament_vendor`` from ``ament_cmake_vendor_package``.
It installs the software to ``opt/<package name>`` inside the ROS prefix, separate from other packages.

This ``CMakeLists.txt`` vendors a library called ``foo``:

.. code-block:: cmake

   cmake_minimum_required(VERSION 3.20)
   project(foo_vendor)

   find_package(ament_cmake REQUIRED)
   find_package(ament_cmake_vendor_package REQUIRED)

   find_package(foo 1.2 QUIET)

   ament_vendor(foo_vendor
     SATISFIED ${foo_FOUND}
     VCS_URL https://github.com/example/foo.git
     VCS_VERSION 0123456789abcdef0123456789abcdef01234567  # v1.2.3
     PATCHES patches
   )

   ament_package()

When you write your own:

* Set ``VCS_VERSION`` to a commit hash, or to a release tag that will not move.
  Never use a branch.
* Always pass ``SATISFIED``, even if no platform has a suitable package today.
  It lets the build skip vendoring when a suitable copy is found, which other distributors of ROS also rely on.
* Leave out ``PATCHES`` if you have none.
  Otherwise, keep patches few and submit them to the upstream project.
* Leave out ``GLOBAL_HOOK`` unless downstream packages cannot call ``find_package`` on the vendor package.
  It exposes the vendored software to every downstream CMake project.

In ``package.xml``:

* Add ``<buildtool_depend>ament_cmake_vendor_package</buildtool_depend>``.
* Depend on the rosdep key of the third-party software, if it provides a suitable version on any platform.
* Declare the dependencies of the third-party software.
  If its build downloads more software, turn that off where possible.
* List the license of the vendor package and the license of the third-party software.

In the README, explain why the package exists and what would allow it to be removed.

For all of the options, see the `ament_vendor source <https://github.com/ament/ament_cmake/blob/{REPOS_FILE_BRANCH}/ament_cmake_vendor_package/cmake/ament_vendor.cmake>`__.

Software that does not use CMake
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

``ament_vendor`` only builds CMake projects.
For other build systems, use CMake's `ExternalProject_Add <https://cmake.org/cmake/help/latest/module/ExternalProject.html>`__ and follow the same guidance.

Install the software to a staging directory inside the build directory, then copy it to ``opt/<package name>`` with ``install(DIRECTORY ...)``.
Also set ``UPDATE_DISCONNECTED TRUE``.
Otherwise, the install step can fetch and build the project a second time, which breaks Debian and RPM packages.

Avoid vendoring Python packages.
A vendored Python module hides the system module of the same name from every program in the ROS environment.

Prebuilt binaries
^^^^^^^^^^^^^^^^^

Build from source whenever it is practical.
If it is not, a vendor package can repackage binaries that the upstream project publishes, provided that:

* The license allows the binaries to be redistributed, including any third-party code inside them.
* Each download is checked against a hash stored in the vendor package.
  ``ament_vendor`` cannot do this, so use ``URL_HASH`` with ``FetchContent`` or ``ExternalProject_Add``.
* The binaries work on every platform the package is released for.
  On an architecture with no binary, fail at configure time with a clear message.

.. _vendoring-conflicts:

Check for conflicts with system packages
----------------------------------------

A separate install directory prevents file conflicts, but not conflicts when building or running.
If the library also exists as a system package, check both.

**When running**, the ROS environment puts the vendored libraries ahead of the system ones.
A vendored library with the same soname as a system library is normally loaded in its place, by any program started from that environment.
Make sure that one of these is true:

* The vendored library is ABI compatible with the system one, and at least as new.
* The sonames differ, and either the symbols differ too or the two libraries are never loaded into the same process.
* The vendored library is linked statically, with its symbols hidden.

**When building**, no target should see the headers of both versions.
Packages that use the vendored library should not include its headers from their own public headers, unless the include paths and namespaces differ from those of the system version.

If you cannot avoid a conflict, do not release the vendor package into the ROS distribution.
See also the `rosdistro rules for packages that overlay system dependencies <https://github.com/ros/rosdistro/blob/master/CONTRIBUTING.md#releasing-third-party-system-packages-into-a-ros-distribution>`__.

Use the vendor package
----------------------

Depend on the vendor package in ``package.xml``, find it first, and then use the third-party package as its own documentation describes:

.. code-block:: cmake

   find_package(foo_vendor REQUIRED)
   find_package(foo REQUIRED)

   target_link_libraries(my_library PRIVATE foo::foo)

If ``foo`` is part of the public interface of your package, export both, with the vendor package first:

.. code-block:: cmake

   ament_export_dependencies(foo_vendor foo)

Maintain and retire the vendor package
--------------------------------------

In stable ROS distributions, keep updates API and ABI compatible.
If a security fix is only available in an incompatible version, prefer to backport it as a patch.

Review the vendor package whenever a new ROS distribution moves to new platform versions.
Once every platform that the build farm supports has a suitable system package:

#. Add a ``<deprecated>`` tag to its ``package.xml`` in Rolling, naming the rosdep key to use instead.
#. Move dependent packages to the rosdep key.
#. Remove the vendor package from Rolling before the next stable distribution is created.

Related content
---------------

Related articles:

* :doc:`Releasing a Package <Releasing-a-Package>`
* :doc:`ament_cmake user documentation <../Ament-CMake-Documentation>`

.. ros-related-articles::
