cmake_minimum_required(VERSION 3.0.2)
project(rr100_navigation)

## Ships YAML config, launch, map and rviz files, plus one small Python utility
## node (scripts/restamp_cloud.py). It only needs catkin so it can be found in
## the workspace and so its files are installed correctly.
find_package(catkin REQUIRED)

catkin_package()

## Install the Python node so it is runnable via
##   roslaunch rr100_navigation ... (type="restamp_cloud.py")
## catkin_install_python also marks the installed copy executable, so the source
## file's permission bit does not matter.
catkin_install_python(PROGRAMS
  scripts/restamp_cloud.py
  scripts/point_goal.py
  scripts/publish_bag_static_tf.py
  scripts/rr100_launcher.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

## Install the resource directories so they are found via
## $(find rr100_navigation)/... from launch files, both from the devel space
## and after an install. Directories that do not exist yet are simply skipped.
install(
  DIRECTORY config launch maps rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  OPTIONAL
)
