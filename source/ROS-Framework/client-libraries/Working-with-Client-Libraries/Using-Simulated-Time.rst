.. meta::
   :contentType: tutorial
   :experience: intermediate
   :area: client-libraries, framework
   :distribution: {DISTRO}
   :product: {PRODUCT}

.. _UsingSimulatedTime:

Using simulated time — tutorial
===============================

.. short-description::
   A node that takes its time from the computer's clock gives wrong results when a simulation or recording runs at a different speed.
   This tutorial shows the problem with a recorded turtle, then fixes it by using ROS time.
   After following it, you will be able to write nodes that keep working when time runs faster, stops, or jumps back.

.. showmeta::
   :order: area, contentType, experience
   :labels: area=Area, contentType=Content type, experience=Level

**Goal:** Write a node that gives the same results at any playback speed.

**Tutorial level:** Intermediate

**Time:** 20 minutes

.. contents:: Contents
   :depth: 2
   :local:

Background
----------

Every node has a clock that reports ROS time.
ROS time normally matches the computer's clock, but a simulator or a bag player can take control of it through the ``/clock`` topic.
For an explanation of how this works, see :doc:`../../About-Time`.

In this tutorial, you write a node that estimates how fast a turtle is moving.
You test it by playing back a recording at different speeds.
The turtle in the recording always moves at a speed of 2.0, so the node should report a value close to 2.0 at any playback speed.

Prerequisites
-------------

You should have :doc:`installed ROS 2 <../../../Get-Started/Installation>` and ``turtlesim``.

You should know how to :doc:`create a workspace <Creating-A-Workspace/Creating-A-Workspace>` and :doc:`create a package <Creating-Your-First-ROS2-Package>`, and how to :doc:`record and play back data <../../interfaces/Working-with-interfaces/Recording-And-Playing-Back-Data/Recording-And-Playing-Back-Data>`.

In each new terminal, remember to :doc:`source your ROS 2 installation <../../../Get-Started/Configuring-ROS2-Environment>`.

Tasks
-----

1 Record a moving turtle
^^^^^^^^^^^^^^^^^^^^^^^^

Start turtlesim:

.. code-block:: console

   $ ros2 run turtlesim turtlesim_node

In a second terminal, drive the turtle in a circle at a speed of 2.0:

.. code-block:: console

   $ ros2 topic pub --rate 10 /turtle1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 2.0}, angular: {z: 1.8}}"

In a third terminal, go to the root of your workspace, ``ros2_ws``, and record the position of the turtle:

.. code-block:: console

   $ ros2 bag record -o turtle_bag --topics /turtle1/pose

After about 20 seconds, press :kbd:`Ctrl+C` in all three terminals.
Turtlesim must not be running in the next steps, because the recording takes its place.

2 Write the node
^^^^^^^^^^^^^^^^

2.1 Create a package
~~~~~~~~~~~~~~~~~~~~

In the ``ros2_ws/src`` directory, create a package:

.. tabs::

   .. group-tab:: C++

      .. code-block:: console

         $ ros2 pkg create --build-type ament_cmake --license Apache-2.0 speed_estimator --dependencies rclcpp turtlesim_msgs

   .. group-tab:: Python

      .. code-block:: console

         $ ros2 pkg create --build-type ament_python --license Apache-2.0 speed_estimator --dependencies rclpy turtlesim_msgs

2.2 Add the code
~~~~~~~~~~~~~~~~

.. tabs::

   .. group-tab:: C++

      Create the file ``speed_estimator/src/speed_estimator.cpp`` with this content:

      .. code-block:: C++

         #include <chrono>
         #include <cmath>
         #include <memory>
         #include <optional>

         #include "rclcpp/rclcpp.hpp"
         #include "turtlesim_msgs/msg/pose.hpp"

         using namespace std::chrono_literals;

         class SpeedEstimator : public rclcpp::Node
         {
         public:
           SpeedEstimator()
           : Node("speed_estimator")
           {
             clock_ = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
             subscription_ = this->create_subscription<turtlesim_msgs::msg::Pose>(
               "/turtle1/pose", 10,
               [this](const turtlesim_msgs::msg::Pose & msg) {on_pose(msg);});
             timer_ = rclcpp::create_timer(this, clock_, 1s, [this]() {on_timer();});
           }

         private:
           void on_pose(const turtlesim_msgs::msg::Pose & msg)
           {
             if (!last_pose_) {
               start_time_ = clock_->now();
             } else {
               distance_ += std::hypot(msg.x - last_pose_->x, msg.y - last_pose_->y);
             }
             last_pose_ = msg;
           }

           void on_timer()
           {
             if (!last_pose_) {
               return;
             }
             const rclcpp::Time now = clock_->now();
             const double elapsed = (now - start_time_).seconds();
             if (elapsed == 0.0) {
               return;
             }
             RCLCPP_INFO(
               this->get_logger(), "Speed: %.2f (measured over %.2f s)", distance_ / elapsed, elapsed);
             start_time_ = now;
             distance_ = 0.0;
           }

           rclcpp::Clock::SharedPtr clock_;
           rclcpp::Subscription<turtlesim_msgs::msg::Pose>::SharedPtr subscription_;
           rclcpp::TimerBase::SharedPtr timer_;
           std::optional<turtlesim_msgs::msg::Pose> last_pose_;
           rclcpp::Time start_time_;
           double distance_ = 0.0;
         };

         int main(int argc, char ** argv)
         {
           rclcpp::init(argc, argv);
           rclcpp::spin(std::make_shared<SpeedEstimator>());
           rclcpp::shutdown();
           return 0;
         }

      .. include:: ../../../_internal/Rclcpp-Convenience-Header-Note.rst

   .. group-tab:: Python

      Create the file ``speed_estimator/speed_estimator/speed_estimator.py`` with this content:

      .. code-block:: python

         import math

         import rclpy
         from rclpy.clock import Clock, ClockType
         from rclpy.executors import ExternalShutdownException
         from rclpy.node import Node
         from turtlesim_msgs.msg import Pose


         class SpeedEstimator(Node):

             def __init__(self):
                 super().__init__('speed_estimator')
                 self.clock = Clock(clock_type=ClockType.STEADY_TIME)
                 self.reset()
                 self.subscription = self.create_subscription(
                     Pose, '/turtle1/pose', self.on_pose, 10)
                 self.timer = self.create_timer(1.0, self.on_timer, clock=self.clock)

             def reset(self):
                 self.last_pose = None
                 self.start_time = None
                 self.distance = 0.0

             def on_pose(self, msg):
                 if self.last_pose is None:
                     self.start_time = self.clock.now()
                 else:
                     self.distance += math.hypot(
                         msg.x - self.last_pose.x, msg.y - self.last_pose.y)
                 self.last_pose = msg

             def on_timer(self):
                 if self.last_pose is None:
                     return
                 now = self.clock.now()
                 elapsed = (now - self.start_time).nanoseconds * 1e-9
                 if elapsed == 0.0:
                     return
                 self.get_logger().info(
                     f'Speed: {self.distance / elapsed:.2f} (measured over {elapsed:.2f} s)')
                 self.start_time = now
                 self.distance = 0.0


         def main(args=None):
             try:
                 with rclpy.init(args=args):
                     rclpy.spin(SpeedEstimator())
             except (KeyboardInterrupt, ExternalShutdownException):
                 pass


         if __name__ == '__main__':
             main()

The node adds up the distance between the positions that it receives.
Once per second, it divides that distance by the time that has passed, and starts again from zero.

The important part is the clock.
Both the timer and the time measurement use the same clock, and for now it is a steady clock, which follows the computer:

.. tabs::

   .. group-tab:: C++

      .. code-block:: C++

         clock_ = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);

   .. group-tab:: Python

      .. code-block:: python

         self.clock = Clock(clock_type=ClockType.STEADY_TIME)

.. note::

   This node uses the time at which each message arrives, because the turtlesim position message has no timestamp.
   If your messages have a header, use its timestamp instead, which is more accurate.
   See :doc:`../../About-Time` for an example.

2.3 Add the executable
~~~~~~~~~~~~~~~~~~~~~~

.. tabs::

   .. group-tab:: C++

      In ``CMakeLists.txt``, add these lines below the ``find_package`` lines:

      .. code-block:: cmake

         add_executable(speed_estimator src/speed_estimator.cpp)
         target_link_libraries(speed_estimator PUBLIC rclcpp::rclcpp turtlesim_msgs::turtlesim_msgs)

         install(TARGETS
           speed_estimator
           DESTINATION lib/${PROJECT_NAME}
         )

   .. group-tab:: Python

      In ``setup.py``, add the entry point:

      .. code-block:: python

         entry_points={
             'console_scripts': [
                 'speed_estimator = speed_estimator.speed_estimator:main',
             ],
         },

2.4 Build the package
~~~~~~~~~~~~~~~~~~~~~

From the root of your workspace, build the package:

.. tabs::

   .. group-tab:: Linux

      .. code-block:: console

         $ colcon build --packages-select speed_estimator

   .. group-tab:: macOS

      .. code-block:: console

         $ colcon build --packages-select speed_estimator

   .. group-tab:: Windows

      .. code-block:: console

         $ colcon build --merge-install --packages-select speed_estimator

You need two terminals for the rest of this tutorial: one for the node and one for the recording.
In both, go to the root of your workspace, and in the terminal for the node, source the workspace:

.. tabs::

   .. group-tab:: Linux

      .. code-block:: console

         $ source install/setup.bash

   .. group-tab:: macOS

      .. code-block:: console

         $ source install/setup.bash

   .. group-tab:: Windows

      .. code-block:: console

         $ call install/setup.bat

3 See the problem
^^^^^^^^^^^^^^^^^

Start the node:

.. code-block:: console

   $ ros2 run speed_estimator speed_estimator

In the other terminal, play the recording:

.. code-block:: console

   $ ros2 bag play turtle_bag

The node reports a speed close to 2.0, which is correct:

.. code-block:: text

   [INFO] [1798655966.589164749] [speed_estimator]: Speed: 1.98 (measured over 1.00 s)
   [INFO] [1798655967.589044666] [speed_estimator]: Speed: 2.02 (measured over 1.00 s)

The values are not exactly 2.0, because some seconds contain one more position message than others.
The first line can be further off, because it covers less than a second.
The last line can be too low, because the recording ends partway through that second.

Now play the same recording at twice the speed:

.. code-block:: console

   $ ros2 bag play turtle_bag --rate 2

.. code-block:: text

   [INFO] [1798655966.623413300] [speed_estimator]: Speed: 4.00 (measured over 1.00 s)
   [INFO] [1798655967.623402446] [speed_estimator]: Speed: 4.00 (measured over 1.00 s)

The turtle did not move any faster when it was recorded, but the node reports twice the speed.
Two seconds of recorded movement now arrive in one second of the computer's time.

A simulator that runs faster or slower than real time causes the same error.

4 Use ROS time
^^^^^^^^^^^^^^

Stop the node with :kbd:`Ctrl+C`.
Change the clock to the node's own clock, which reports ROS time:

.. tabs::

   .. group-tab:: C++

      .. code-block:: C++

         clock_ = this->get_clock();

   .. group-tab:: Python

      .. code-block:: python

         self.clock = self.get_clock()

      You can also remove the ``from rclpy.clock import Clock, ClockType`` line, because it is no longer used.

Build the package again, and start the node with the ``use_sim_time`` parameter set to ``true``:

.. code-block:: console

   $ ros2 run speed_estimator speed_estimator --ros-args -p use_sim_time:=true

The node prints nothing, because no time source is running yet.

Play the recording with the ``--clock`` option, which publishes the recorded time on the ``/clock`` topic:

.. code-block:: console

   $ ros2 bag play turtle_bag --clock --rate 2

.. code-block:: text

   [INFO] [1798655965.275898087] [speed_estimator]: Speed: 0.00 (measured over 1798655941.43 s)
   [INFO] [1798655965.575819891] [speed_estimator]: Speed: 1.97 (measured over 0.60 s)
   [INFO] [1798655966.075854662] [speed_estimator]: Speed: 2.02 (measured over 1.00 s)
   [INFO] [1798655966.575804696] [speed_estimator]: Speed: 1.98 (measured over 1.00 s)

The speed is now correct, and the lines appear twice per second, because the timer also follows ROS time.
Try other values for ``--rate``.
For now, restart the node before each playback, because time jumps back when the recording starts again.
You remove this limitation in step 7.

You might see a strange first line like the one above.
You fix that in the next step.

.. note::

   Both parts are necessary:

   * Without ``use_sim_time``, ROS time follows the computer's clock, and the node reports 4.0 again.
   * Without ``--clock``, time stays at zero, and the node prints nothing.

5 Wait for the first time
^^^^^^^^^^^^^^^^^^^^^^^^^

The clock reports zero until the first ``/clock`` message arrives.
If a position arrives before that, the node uses zero as the start time, and the first measurement appears to last for decades.

To ignore positions until the time is known, replace the pose callback:

.. tabs::

   .. group-tab:: C++

      .. code-block:: C++

         void on_pose(const turtlesim_msgs::msg::Pose & msg)
         {
           const rclcpp::Time now = clock_->now();
           if (now.nanoseconds() == 0) {
             return;  // No /clock message yet
           }
           if (!last_pose_) {
             start_time_ = now;
           } else {
             distance_ += std::hypot(msg.x - last_pose_->x, msg.y - last_pose_->y);
           }
           last_pose_ = msg;
         }

   .. group-tab:: Python

      .. code-block:: python

         def on_pose(self, msg):
             now = self.clock.now()
             if now.nanoseconds == 0:
                 return  # No /clock message yet
             if self.last_pose is None:
                 self.start_time = now
             else:
                 self.distance += math.hypot(
                     msg.x - self.last_pose.x, msg.y - self.last_pose.y)
             self.last_pose = msg

Build the package again.
When you repeat step 4, the strange first line no longer appears.

6 Pause time
^^^^^^^^^^^^

Restart the node:

.. code-block:: console

   $ ros2 run speed_estimator speed_estimator --ros-args -p use_sim_time:=true

Play the recording at normal speed:

.. code-block:: console

   $ ros2 bag play turtle_bag --clock

While it is playing, press :kbd:`Space` in the terminal of the bag player to pause, and press it again to continue.

While playback is paused, the node prints nothing.
ROS time has stopped, so the timer has stopped too.
When playback continues, the reported speed is still correct, because the pause does not count as elapsed time.

With the steady clock from step 3, the timer would keep running during the pause and report a speed of 0.0.

7 Handle time jumps
^^^^^^^^^^^^^^^^^^^

Restart the node:

.. code-block:: console

   $ ros2 run speed_estimator speed_estimator --ros-args -p use_sim_time:=true

Play the recording in a loop:

.. code-block:: console

   $ ros2 bag play turtle_bag --clock --rate 2 --loop

When the recording starts again from the beginning, the node reports nonsense:

.. code-block:: text

   [INFO] [1798655984.487727856] [speed_estimator]: Speed: 2.02 (measured over 1.00 s)
   [INFO] [1798655985.498123737] [speed_estimator]: Speed: -0.25 (measured over -18.55 s)
   [INFO] [1798655985.998277213] [speed_estimator]: Speed: 2.02 (measured over 1.00 s)

Time went backwards, but the node still remembers a start time and a position from the end of the recording.
The same happens when you reset a simulation.

To fix this, register a callback that clears the stored values when time moves backwards:

.. tabs::

   .. group-tab:: C++

      Add this function before ``on_pose``:

      .. code-block:: C++

         void reset()
         {
           last_pose_.reset();
           distance_ = 0.0;
         }

      Add this to the end of the constructor:

      .. code-block:: C++

         rcl_jump_threshold_t threshold;
         threshold.on_clock_change = true;
         threshold.min_forward.nanoseconds = 0;    // Zero disables this check
         threshold.min_backward.nanoseconds = -1;  // Any backwards jump
         jump_handler_ = clock_->create_jump_callback(
           nullptr,
           [this](const rcl_time_jump_t &) {
             RCLCPP_INFO(this->get_logger(), "Time jumped, starting again");
             reset();
           },
           threshold);

      Add this member variable after ``timer_``.
      The callback is removed when the handler is destroyed, so the node must keep it.

      .. code-block:: C++

         rclcpp::JumpHandler::SharedPtr jump_handler_;

   .. group-tab:: Python

      Add these imports:

      .. code-block:: python

         from rclpy.clock import JumpThreshold
         from rclpy.duration import Duration

      Add this to the end of the ``__init__`` method:

      .. code-block:: python

         threshold = JumpThreshold(
             min_forward=None,
             min_backward=Duration(nanoseconds=-1),
             on_clock_change=True)
         self.jump_handle = self.clock.create_jump_callback(
             threshold, post_callback=self.on_jump)

      Add this method to the class:

      .. code-block:: python

         def on_jump(self, jump):
             self.get_logger().info('Time jumped, starting again')
             self.reset()

Build the package again, and restart the node:

.. code-block:: console

   $ ros2 run speed_estimator speed_estimator --ros-args -p use_sim_time:=true

Play the recording in a loop again:

.. code-block:: console

   $ ros2 bag play turtle_bag --clock --rate 2 --loop

.. code-block:: text

   [INFO] [1798655984.487569069] [speed_estimator]: Speed: 2.02 (measured over 1.00 s)
   [INFO] [1798655984.972767753] [speed_estimator]: Time jumped, starting again
   [INFO] [1798655985.498100820] [speed_estimator]: Speed: 1.95 (measured over 1.05 s)
   [INFO] [1798655985.998005641] [speed_estimator]: Speed: 2.02 (measured over 1.00 s)

The node now starts a new measurement each time the recording starts again, and the negative value is gone.
You also no longer need to restart the node before each playback.

Summary
-------

You wrote a node that measures speed, and saw it give a wrong answer when the recording ran at a different speed.
You fixed it by taking all of the node's time from its own clock, and by handling time that is unknown, paused, or moving backwards.

The same node works on a real robot without changes.
Leave ``use_sim_time`` at its default value of ``false``, and ROS time follows the computer's clock.

Related content
---------------

Related articles
^^^^^^^^^^^^^^^^

* :doc:`../../About-Time`
* :doc:`../../interfaces/Working-with-interfaces/Recording-And-Playing-Back-Data/Recording-And-Playing-Back-Data`
* :doc:`Tf2/Learning-About-Tf2-And-Time-Cpp`
