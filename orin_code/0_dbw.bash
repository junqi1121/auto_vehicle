echo "Starting Vehicle Base..."
echo "sudo permissions required for CAN access: 123456"

sudo ip link set can0 type can bitrate 500000 
sudo ip link set can0 up

source /home/paper/auto_vehicle/devel/setup.bash

roslaunch /home/paper/launch/0_dbw.launch
