.. redirect-from::

    Releasing-a-ROS-2-package-with-bloom
    Guides/Releasing-a-ROS-2-package-with-bloom
    Tutorials/Releasing-a-ROS-2-package-with-bloom
    How-To-Guides/Releasing-a-ROS-2-package-with-bloom
    How-To-Guides/Releasing/Releasing-a-Package

.. meta::
   :contentType: about
   :experience: intermediate
   :area: builds, tools
   :distribution: {DISTRO}
   :product: {PRODUCT}

Releasing a Package
===================

.. short-description::
   Releasing a package makes it available on the public ROS build farm, so that users can install it with their package manager.
   This article explains what a release gives you and which release guide to follow.

.. showmeta::
   :order: area, contentType, experience
   :labels: area=Area, contentType=Content type, experience=Level

.. toctree::
   :hidden:

   Index-Your-Packages
   First-Time-Release
   Subsequent-Releases
   Release-Team-Repository
   Release-Track
   Vendoring-a-Dependency

**Releasing a package makes your package available on the public ROS 2 buildfarm.**
This will:

* Make your package available to be installed via package managers (e.g. ``apt`` on Ubuntu) for all supported Linux platforms in a ROS distribution as described in `REP 2000 <https://reps.openrobotics.org/rep-2000/>`_.
* Allow your package to have API documentation automatically generated.
* Make your package part of the `ROS Index <https://index.ros.org>`_.
* (Optionally) Allow you to have automatic CI run for pull requests in your repository.

**Follow one of the guides below to get your package released:**

* :doc:`Index Your Packages <Index-Your-Packages>` - if this is the first release for the package
* :doc:`First Time Release <First-Time-Release>` - if this is the first release for the package, but it is already indexed
* :doc:`Subsequent Releases <Subsequent-Releases>` - if you are releasing a new version of a package that has already been released

If your package needs third-party software that is not available as a system package, see :doc:`Vendoring a Third-Party Dependency <Vendoring-a-Dependency>`.
This is generally discouraged and should only be a last resort.

After successfully following the instructions, your package will be released into the ROS ecosystem on the next distro synchronization!

Related content
---------------

Related articles:

.. ros-related-articles::
