Non-DDS-Implementations
=======================

* :doc:`Working with Zenoh <Non-DDS-Implementations/Working-with-Zenoh>` explains how to utilize Zenoh.
* `rmw_unix_socket_cpp <https://github.com/benaliabderrahmane/rmw_unix_socket_cpp>`_ is a community implementation for nodes on one Linux host, over Unix domain sockets and shared memory.

.. toctree::
   :hidden:
   :glob:

   Non-DDS-Implementations/*

If you would like to use one of the other vendors you will need to install their software separately before building.
The ROS 2 build will automatically build support for vendors that have been installed and sourced correctly.

Once you've installed a new RMW vendor, you can change the vendor used at runtime: :doc:`Working with Multiple RMW Implementations <../../How-To-Guides/Working-with-multiple-RMW-implementations>`.
