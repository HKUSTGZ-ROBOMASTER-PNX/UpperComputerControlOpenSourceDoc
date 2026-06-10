ros2 launch position_speed_sender position_speed_sender.launch.py \
  work_mode:=position_sine_speed_fixed \
  amplitude:=-1.0 \
  frequency:=0.5 \
  offset:=-1.0 \
  phase:=0.0 \
  fixed_speed:=5.0 \
  fixed_position:=0.0 \
  publish_frequency:=100.0 \
  topic_name:=/pitch_position_controller/speed_position_command

ros2 launch position_speed_sender position_speed_sender.launch.py \
  work_mode:=position_sine_speed_fixed \
  amplitude:=2.0 \
  frequency:=0.5 \
  offset:=0.0 \
  phase:=0.0 \
  fixed_speed:=5.0 \
  fixed_position:=0.0 \
  publish_frequency:=100.0 \
  topic_name:=/roll_position_controller/speed_position_command