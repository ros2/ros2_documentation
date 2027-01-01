.. redirect-from::

  Guides/Using-Python-Packages
  Tutorials/Using-Python-Packages
  How-To-Guides/Using-Python-Packages

.. _PythonPackages:

.. meta::
   :contentType: how-to
   :experience: intermediate
   :area: builds, tools
   :distribution: {DISTRO}
   :product: {PRODUCT}

Using Python Packages with ROS 2 - how-to
=========================================

.. short-description::
   Python packages can extend ROS applications with existing third-party libraries.
   This article describes how to install and use Python packages through ``rosdep``, a package manager, or a virtual environment.
   After you follow these steps, you can choose an installation method that works for your ROS workspace.

.. showmeta::
   :order: area, contentType, experience
   :labels: area=Area, contentType=Content type, experience=Level

**Goal:** Explain how to interoperate with other Python packages from the ROS 2 ecosystem.

.. contents:: Contents
    :depth: 2
    :local:

Summary
-------

Use ``rosdep`` keys in your ``package.xml`` when they are available.
Install all workspace dependencies with:

.. code-block:: console

    $ rosdep install -yr --from-paths ./path/to/your/workspace

You can also install Python packages with a system package manager, pip, or pip --user.

For virtual environments, create the environment inside a Colcon workspace, activate it, and add ``COLCON_IGNORE`` so Colcon does not try to build it.
Then install the required packages, source ROS, and run ``colcon build``.

.. note::

    A cautionary note, if you intended to use pre-packaged binaries (either ``deb`` files, or the binary archive distributions), the Python interpreter must match what was used to build the original binaries.
    If you intend to use something like ``virtualenv`` or ``pipenv``\, make sure to use the system interpreter.
    If you use something like ``conda``, it is very likely that the interpreter will not match the system interpreter and will be incompatible with ROS 2 binaries.

Installing via ``rosdep``
-------------------------

The fastest way to include third-party python packages is to use their corresponding rosdep keys, if available.
``rosdep`` keys can be checked via:

* https://github.com/ros/rosdistro/blob/master/rosdep/base.yaml
* https://github.com/ros/rosdistro/blob/master/rosdep/python.yaml

These ``rosdep`` keys can be added to your ``package.xml`` file, which indicates to the build system that your package (and dependent packages) depend on those keys.
In a new workspace, you can also quickly install all rosdep keys with:

.. code-block:: console

    $ rosdep install -yr --from-paths ./path/to/your/workspace

If there aren't currently ``rosdep`` keys for the package that you are interested in, it is possible to add them by following the `rosdep key contribution guide`_.

To learn more about the ``rosdep`` tool and how it works, consult the `rosdep documentation`_.

Installing via a package manager
--------------------------------

If you don't want to make a rosdep key, but the package is available in your system package manager (eg ``apt``), you can install and use the package that way:

.. code-block:: console

    $ sudo apt install python3-serial

If the package is available on `The Python Package Index (PyPI) <https://pypi.org/>`_ and you want to install globally on your system:

.. code-block:: console

    $ python3 -m pip install -U pyserial

If the package is available on PyPI and you want to install locally to your user:

.. code-block:: console

    $ python3 -m pip install -U --user pyserial

Installing via a virtual environment
------------------------------------

First, create a Colcon workspace:

.. code-block:: console

    $ mkdir -p ~/colcon_venv/src
    $ cd ~/colcon_venv/

Then setup your virtual environment:

.. code-block:: console

    $ virtualenv -p python3 ./venv # Make a virtual env and activate it
    $ source ./venv/bin/activate
    $ touch ./venv/COLCON_IGNORE # Make sure that colcon does not try to build the venv

Next, install the Python packages that you want in your virtual environment:

.. code-block:: console

    $ python3 -m pip install gtsam pyserial… etc

Now you can build your workspace and run your python node that depends on packages installed in your virtual environment.

.. code-block:: console

    $ source /opt/ros/{DISTRO}/setup.bash # Source {DISTRO_TITLE} and build
    $ colcon build

Running nodes with the virtual environment
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Sourcing the ROS 2 setup file puts the ROS 2 Python packages on ``PYTHONPATH``, but it does not include the packages installed in the virtual environment.
A node that starts without the virtual environment, for example from a launch file started in another terminal, therefore cannot import those packages.

Add the virtual environment's ``site-packages`` directory to ``PYTHONPATH`` so that the interpreter that runs the node can import them.
The directory name depends on the Python version that created the environment, so ask the environment's interpreter for it instead of hard-coding it:

.. code-block:: console

    $ source /opt/ros/{DISTRO}/setup.bash
    $ VENV="$HOME/colcon_venv/venv"
    $ export PYTHONPATH="$PYTHONPATH:$("$VENV/bin/python" -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')"

Activating the virtual environment before starting the node does not replace this step.
``colcon build`` writes the shebang of the interpreter that runs it into the package entry points, which is the system interpreter when ``colcon`` is installed outside the environment.
Activation only changes ``PATH``, so those entry points keep using the system interpreter and still need the ``PYTHONPATH`` entry above.

.. note::

    If you want to release your package using Bloom, you should add the packages you require to ``rosdep``, see the `rosdep key contribution guide`_.

.. _rosdep key contribution guide: http://docs.ros.org/en/independent/api/rosdep/html/contributing_rules.html

.. _rosdep documentation: http://docs.ros.org/en/independent/api/rosdep/html/

Related content
---------------

Related articles:

.. ros-related-articles::
