^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package hsrb_robot_hardware
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.0.0 (2026-06-29)
-------------------
* Migration to ROS2 jazzy
* Contributors: Katsushi Fukuoka, Shigeo Tsuduki, Tomohiro Ono, masahiro_kagi, Ryu Nishimori, Keisuke Takeshita, Hiroaki Yaguchi

^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package hsrb_robot_hardware
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.2.0 (2025-12-04)
-------------------
* Revert "Add LimitJointVelocityCommand"
* Contributors: Keisuke Takeshita

2.1.0 (2025-04-22)
-------------------
* Fix the issue where the gripper's error status was not being updated
* Fix uninitialized variables
* Adapt to the package name change
* add launch, launch_ros, launch_testing to test_depend
* remove old version depend, modify lint errors
* add depend action_msgs
* update desciption, refactor branch, remove python version check
* remove redundunt codes, refactor value/command_value conbination
* ros2 version hsrb_angle_sensors_alignment, update hsrb_robot_hardware to apply init pose on start, read/write amp params, gripper integration
* Contributors: Hiroaki Yaguchi, Keisuke Takeshita

2.0.0 (2024-10-15)
-------------------
* Initial release
* Contributors: Akiyoshi Ochiai, Keisuke Takeshita, Koji Terada, Masayuki Masuda, Tamaki Nishino, Yoshimi Iyoda, Yusuke Ota, Yutaka Takaoka

