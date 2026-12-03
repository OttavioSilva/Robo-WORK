source /opt/ros/jazzy/setup.bash
source /home/marcos/robo_jazzy_ws/install/setup.bash
source /home/marcos/Robo-WORK/install_retirada_fita_20261113/robo_virtual_wall/share/robo_virtual_wall/package.bash
export ROS_DOMAIN_ID=0
v4l2-ctl -d /dev/v4l/by-id/usb-XIFT_Web_Camera_20250904.1549-video-index0 --set-ctrl=focus_automatic_continuous=0 || exit 1
ros2 run robo_virtual_wall virtual_wall --ros-args -r __node:=virtual_wall --params-file /home/marcos/logs/reabertura_20261116_100105/camera_params_102406.yaml -p device:=/dev/v4l/by-id/usb-XIFT_Web_Camera_20250904.1549-video-index0
