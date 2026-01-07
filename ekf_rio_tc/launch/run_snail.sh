wspath="/home/lucas/jjl/ekf_rio_tc"

gnome-terminal -x bash -c "roscore" & sleep 3

gnome-terminal -x bash -c "
source $wspath/devel/setup.bash
roslaunch ekf_rio_tc Snail.launch
" & sleep 2

gnome-terminal -x bash -c "
source activate radar_env
python $wspath/src/EKF-RIO-TC/ekf_rio_tc/scripts/msg_convert.py \
    --config $wspath/src/EKF-RIO-TC/ekf_rio_tc/scripts/msg_convert_cfg.yaml \
    --profile snail_radar \
    --pc2-in /ars548 \
    --pc2-out /snail_radar \
    --imu-in /imu/data \
    --imu-out /imu/data/snail
" & sleep 2

# gnome-terminal -x bash -c "
# rosrun topic_tools relay /imu/data /imu/data_raw
# " & sleep 2

gnome-terminal -x bash -c "
rosbag play /media/lucas/KINGSTON/wbl/data/snail_radar/20240113/data1_aligned.bag  -s 0 -r 1 
" &
