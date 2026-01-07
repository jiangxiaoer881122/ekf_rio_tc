wspath="/home/lucas/jjl/ekf_rio_tc"

gnome-terminal -x bash -c "roscore" & sleep 3

gnome-terminal -x bash -c "
source $wspath/devel/setup.bash
roslaunch ekf_rio_tc msc.launch
" & sleep 2

gnome-terminal -x bash -c "
source activate radar_env
python $wspath/src/EKF-RIO-TC/ekf_rio_tc/scripts/msg_convert.py \
    --config $wspath/src/EKF-RIO-TC/ekf_rio_tc/scripts/msg_convert_cfg.yaml \
    --profile msc \
    --pc2-in /oculii_radar/point_cloud \
    --pc2-out /ekf_radar \
    --imu-in /imu/data \
    --imu-out /imu/data/ekf
" & sleep 2

# gnome-terminal -x bash -c "
# rosrun topic_tools relay /imu/data /imu/data_raw
# " & sleep 2

gnome-terminal -x bash -c "
rosbag play /media/lucas/KINGSTON/wbl/data/msc/RURAL_A0.bag  -s 5 -r 0.5 
" &
