.. meta::
   :contentType: how-to
   :experience: intermediate
   :area: builds, tools
   :distribution: {DISTRO}
   :product: {PRODUCT}

Check package build status on the build farm
============================================

.. short-description::
   Package maintainers need to monitor whether their released packages build successfully on supported platforms.
   This guide explains how to locate packages on the ROS 2 build farm and inspect their build and test results.
   After following this guide, you can investigate failed jobs and identify where to look for further information.

.. showmeta::
   :order: area, contentType, experience
   :labels: area=Area, contentType=Content type, experience=Level

The `ROS 2 build farm <https://build.ros2.org/>`_ builds source and binary packages for released ROS packages.
Binary packages are made available to users through package management systems such as APT on Ubuntu and DNF on supported RPM-based platforms.

Email notifications
-------------------

When maintainer notifications are enabled in the build farm configuration, recipient addresses are collected from the latest released package metadata.
These addresses are defined by the ``maintainer`` elements in the package's ``package.xml`` file.

A package can list multiple maintainers, for example:

.. code-block:: xml

   <maintainer email="first@example.com">First Maintainer</maintainer>
   <maintainer email="second@example.com">Second Maintainer</maintainer>

Each distinct maintainer email address is included in the recipient list when maintainer notifications are enabled.

Keep these addresses up to date and include changes in a subsequent package release.
Notification settings can differ between build targets, so maintainers should also consult the package status pages.

Find your package
-----------------

Start with the `ROS 2 package status pages <https://repo.ros2.org/status_page/>`_ rather than browsing the complete list of Jenkins jobs.
The index contains automatically generated reports for different ROS distributions and build targets.

ROS package release status pages use the following naming convention:

.. code-block:: text

   ros_<ROS_DISTRO>_<TARGET>.html

``ROS_DISTRO`` identifies the ROS distribution.
``TARGET`` identifies a release build configuration.

For example, ROS 2 Jazzy provides these status pages:

.. list-table::
   :header-rows: 1

   * - Platform
     - Target
     - Status page
   * - Ubuntu Noble AMD64
     - ``default``
     - `Jazzy AMD64 status page <https://repo.ros2.org/status_page/ros_jazzy_default.html>`_
   * - Ubuntu Noble ARM64
     - ``unv8``
     - `Jazzy ARM64 status page <https://repo.ros2.org/status_page/ros_jazzy_unv8.html>`_

In the ARM64 example, ``u`` represents Ubuntu, ``n`` represents Noble, and ``v8`` represents ARM64.
Other identifiers include ``j`` for Jammy and ``64`` for AMD64.

Target identifiers can vary between distributions.
Consult the status page index and the `build farm configuration <https://github.com/ros2/ros_buildfarm_config>`_ rather than constructing a URL from an assumed target name.

Read the status page
--------------------

For example, to investigate ``rclcpp`` on ROS 2 Jazzy for Ubuntu Noble AMD64:

#. Open the Jazzy AMD64 status page.
#. Use your browser's search function to find the row named ``rclcpp``.
#. Check the ``Repo`` column to identify the associated repository.
#. Locate the ``Nsource`` and ``N64`` columns for source and AMD64 binary packages.
#. Locate the corresponding release job in Jenkins using the job naming conventions described below.
#. Select the relevant completed build and inspect its result.

On the ARM64 status page, the corresponding binary column is ``Nv8``.

The status pages display package versions in three repositories:

* ``B``: Building.
* ``T``: Testing.
* ``M``: Main.

These versions indicate the progress of a release through the package repositories.
Use the legend on the status page to interpret version differences and missing packages.
The ``Status`` column describes the repository's maintenance status, not the result of its latest build.

.. note::

   The presence of a binary package in the testing or main repository does not, by itself, establish that all package tests have passed.

Check build and test results
----------------------------

The information you need determines which type of job to inspect.

.. mermaid::

   flowchart TD
      A["Open the package status page"] --> B["Find the package and repository"]
      B --> C["Find the release job"]
      B --> D["Find the development or pull request job"]
      C --> E["Inspect the build result and console output"]
      D --> F["Inspect the test results and console output"]

Release jobs generate source and binary packages.
Whether tests run during a release build depends on its configuration.

Development jobs build and test packages from source repositories.
A source repository may contain several ROS packages, so the development job name may use a repository name instead of an individual package name.

Pull request jobs validate proposed changes where configured.

Jenkins job names encode their purpose and target platform.
The following patterns can help locate the relevant job:

.. list-table::
   :header-rows: 1

   * - Job type
     - Naming pattern
   * - Source release
     - ``<distro>src_<platform-code>__<package>__<platform>__source``
   * - Binary release
     - ``<distro>bin_<platform-code>__<package>__<platform>__binary``
   * - Development
     - ``<distro>dev__<repository>__<platform>``
   * - Pull request
     - ``<distro>pr__<repository>__<platform>``

Use the repository name from the status page when looking for a development or pull request job.

The platform code in a Jenkins job name is not necessarily the target identifier used in the status page URL.

For example, the following jobs are available for ``rclcpp`` on Jazzy for Ubuntu Noble AMD64:

* Binary release: `Jbin_uN64__rclcpp__ubuntu_noble_amd64__binary <https://build.ros2.org/job/Jbin_uN64__rclcpp__ubuntu_noble_amd64__binary/>`_.
* Development: `Jdev__rclcpp__ubuntu_noble_amd64 <https://build.ros2.org/job/Jdev__rclcpp__ubuntu_noble_amd64/>`_.


To check test results:

#. Identify the appropriate repository, ROS distribution, and target platform.
#. Locate the corresponding development or pull request job on the build farm, if configured.
#. Open the build associated with the relevant source revision.
#. Inspect the test result report, when available.
#. Check the console output for additional information about failures.

On the development job page, select *Latest Test Result* to inspect the most recent published test results.
The test result trend shows how the number of passing, skipped, and failing tests changes between builds.

A build can be marked unstable when tests fail even though compilation succeeds.
The *Last successful build* and *Last stable build* links may therefore refer to different builds.

If no test results are available, do not interpret their absence as a successful test run.

The `ROS 2 CI server <https://ci.ros2.org/>`_ also provides continuous integration jobs that can build and test multiple repositories together.
For individual package release status, start with the package status pages.

Investigate a failed build
--------------------------

When a build fails:

#. Open the failing Jenkins build.
#. Confirm that the distribution, platform, and revision match the intended build.
#. Inspect the console output to identify the first relevant error.
#. Examine the test results if available.
#. Determine whether the issue concerns the package, its dependencies, or the build environment.

Related content
---------------

Related articles:

* :doc:`Build farms <../../../The-ROS2-Project/Contributing/Contributing-to-code/Build-Farms>`
* :doc:`Subsequent releases <Subsequent-Releases>`

.. ros-related-articles::
