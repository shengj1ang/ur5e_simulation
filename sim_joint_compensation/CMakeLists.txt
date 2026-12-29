cmake_minimum_required(VERSION 3.0.2)
project(sim_joint_compensation)

find_package(catkin REQUIRED)
catkin_python_setup()
catkin_package()

catkin_install_python(PROGRAMS scripts/joint_compensator_node.py scripts/evaluate_hold.py
  scripts/realistic_base_motion.py scripts/degraded_base_odometry.py scripts/evaluate_rocking.py
  scripts/demo_stage.py scripts/rocking_markers.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config worlds
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test)
endif()
