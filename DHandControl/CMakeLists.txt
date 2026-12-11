cmake_minimum_required(VERSION 3.0.2)
project(dhand_ros)

find_package(catkin REQUIRED COMPONENTS message_generation)
add_service_files(FILES MoveFingers.srv MovePalms.srv)
generate_messages()
catkin_package(CATKIN_DEPENDS message_runtime)

# Preserve /usr/bin/env python3 so the node uses the activated driver environment.
install(PROGRAMS ros1/dhand_service_node.py ros1/hand_arm_sequence.py
        ros1/test00 ros1/test001 ros1/test002 ros1/test005 ros1/test01 ros1/test02 ros1/test03 ros1/test04 ros1/test05 ros1/test06
        ros1/demo02_01 ros1/failed02 ros1/failed03
        DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(FILES scripts/modbus_dev.py scripts/mh6_hardware_config.py
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/scripts)
install(FILES config/mh6_hardware.json DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config)
