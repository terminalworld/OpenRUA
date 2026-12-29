## Before reading the live cameras

Use a fresh ROS shell on the robot network. Review discovery.yaml and any
fastdds.xml with the operator. They may contain private addresses. Confirm
the current robot, network and ROS_DOMAIN_ID before subscribing. If the
addresses have changed, update the client settings first.

Set ROS_DOMAIN_ID to the confirmed value and apply the variables listed in
discovery.yaml in this shell. If a profile is listed, use the absolute path
to the included fastdds.xml. These files describe the client at export time.
The camera programs use the current shell settings and leave drivers alone.
