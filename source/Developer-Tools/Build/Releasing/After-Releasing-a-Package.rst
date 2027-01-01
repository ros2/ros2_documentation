.. meta::
   :contentType: about
   :experience: beginner, intermediate
   :area: builds, tools
   :distribution: {DISTRO}
   :product: {PRODUCT}

.. _AfterReleasing:

What happens after you release a package
========================================

.. short-description::
   After you run Bloom, a package goes through several steps before users can install it.
   This article describes each step, how long it usually takes, and how to see where your package is.
   It also explains why a change that was merged can still be missing from the binary packages.

.. showmeta::
   :order: area, contentType, experience
   :labels: area=Area, contentType=Content type, experience=Level

.. contents:: Contents
   :depth: 2
   :local:

Summary
-------

.. list-table::
   :header-rows: 1
   :widths: 25 50 25

   * - Step
     - What happens
     - Usual time
   * - `Pull request <The rosdistro pull request_>`_
     - A maintainer reviews and merges the pull request that Bloom opened.
     - One or two days
   * - `Build <The build farm_>`_
     - The build farm builds packages for each platform.
     - Hours to two days
   * - `Testing <The testing repository_>`_
     - The packages are in the testing repository, where you can try them.
     - Until the next sync
   * - `Sync <The sync to the main repository_>`_
     - The release manager copies the testing repository to the main repository, and everyone can install the packages.
     - About once a month, sometimes more than two months apart

The rosdistro pull request
--------------------------

Bloom opens a pull request in `ros/rosdistro <https://github.com/ros/rosdistro/pulls>`__.
New versions of a package are usually merged quickly.
New packages take longer, because a reviewer checks things such as the license and the package names.
See the `review guidelines <https://github.com/ros/rosdistro/blob/master/REVIEW_GUIDELINES.md>`__.

Before a sync, the distribution is frozen for a few days.
During the freeze your pull request stays open, and it is merged after the sync.

The build farm
--------------

After the merge, the `build farm <https://build.ros2.org/>`__ builds your packages.
It also builds the packages that depend on them again.

If an Ubuntu build fails, the maintainers listed in ``package.xml`` get an email.
There are no emails for RHEL and Fedora builds, so check the `status page <See where your package is_>`_ for those.
To fix a failed build, release a new version.

The testing repository
----------------------

When all builds for a platform are finished, the new packages are copied to the testing repository automatically.
This is the time to find problems, before the packages reach all users.
See :doc:`Testing pre-release binaries <../../Debugging/Testing/Testing>`.

The sync to the main repository
-------------------------------

A sync copies all packages from the testing repository to the main repository.
It is started by hand by the release manager of the distribution, also called the ROS Boss.
There is no fixed schedule, and each distribution has its own syncs.

* Syncs are announced a few days before, in the `Packaging and Release Management category on Open Robotics Discourse <https://discourse.openrobotics.org/c/ros/release/16>`__.
  If you need a sync, or know about a problem that should delay one, reply there.
* Past syncs are listed as `tags in ros/rosdistro <https://github.com/ros/rosdistro/tags>`__, such as ``jazzy/2026-12-22``.

.. note::

   Rolling has not been synced to the main repository for Ubuntu Resolute yet.
   Until it is, users install Rolling from the testing repository, as described in :doc:`the Ubuntu installation instructions <../../../Get-Started/Installation/Ubuntu-Install-Debs>`.

.. warning::

   The main repository only keeps the packages that are in the testing repository.
   If your package stops building, for example because a dependency changed, a sync can **remove** it, and users can no longer install the old version.

Patch releases
--------------

Some syncs are announced as a *sync and patch release*.
A patch release also updates the `binary archives and the tag of ros2/ros2 <https://github.com/ros2/ros2/releases>`__, which only contain the ROS 2 core packages.
If your package isn't one of them, only the sync matters to you.

See where your package is
-------------------------

Open the `status page <https://repo.ros2.org/status_page/ros_{DISTRO}_default.html>`__ of the distribution, and search for your package.
For each platform, it shows three boxes:

#. **Building**: the package was built.
#. **Testing**: the package is in the testing repository.
#. **Main**: everyone can install the package.

The color of a box shows whether that repository has the released version, an older one, or none.
The legend is at the top of the page.

On Ubuntu, you can also check which version is available on your computer:

.. code-block:: console

   $ sudo apt update
   $ apt-cache policy ros-{DISTRO}-my-package

`ROS Index <https://index.ros.org>`__ shows the version that was released last, even if it isn't in the main repository yet.

A merged change isn't in the binary packages
--------------------------------------------

Merging a pull request, or a backport, doesn't create a new binary package.
A change only reaches users after the maintainers release a new version, and that version is synced.
A sync alone doesn't help if there was no release.

To find out whether a change was released, run this in a clone of the source repository, with the commit from the distribution's branch:

.. code-block:: console

   $ git fetch --tags
   $ git tag --contains <commit>

* If no version is listed, the change wasn't released.
  Ask the maintainers for a release in the pull request or in a new issue.
* If a version is listed, compare it with the version on the status page.
  If the status page shows an older version, the new one may not have been released for this distribution.

Related content
---------------

Related articles:

.. ros-related-articles::
