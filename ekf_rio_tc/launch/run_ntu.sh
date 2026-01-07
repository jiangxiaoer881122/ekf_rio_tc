#!/usr/bin/env bash
set -e

wspath="/home/lucas/jjl/ekf_rio_tc"

# 0) roscore
gnome-terminal -x bash -c "roscore" & sleep 3

# 1) launch EKF-RIO-TC nodes (your original launch)
gnome-terminal -x bash -c "
source $wspath/devel/setup.bash
roslaunch ekf_rio_tc ntu.launch
" & sleep 2

# 2) PointCloud -> PointCloud2 converter
#    /radar_enhanced_pcl (PointCloud)  --> /radar_ntu (PointCloud2)
gnome-terminal -x bash -c "
source $wspath/devel/setup.bash
rosrun ekf_rio_tc pc_to_pc2_xyzdir.py \
  _in_topic:=/radar_enhanced_pcl \
  _out_topic:=/radar_ntu \
  _force_frame_id:=radar
" & sleep 1

# 3) msg_convert: read PC2 from /radar_ntu, output to /ekf_radar + imu remap
gnome-terminal -x bash -c "
source activate radar_env
python3 $wspath/src/ekf_rio_tc/scripts/msg_convert.py \
  --config $wspath/src/ekf_rio_tc/scripts/msg_convert_cfg.yaml \
  --profile ntu \
  --pc2-in /radar_ntu \
  --pc2-out /ekf_radar \
  --imu-in /vectornav/imu \
  --imu-out /imu/data/ekf
" & sleep 2

# 4) play bag
gnome-terminal -x bash -c "
rosbag play /media/lucas/KINGSTON/wbl/data/NTU4DRadLM/cp/cp_2022-02-26.bag -s 0 -r 1
" &
