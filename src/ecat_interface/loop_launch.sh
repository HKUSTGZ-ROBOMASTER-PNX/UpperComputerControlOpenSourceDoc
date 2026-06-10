sudo bash -c "source /opt/ros/jazzy/setup.bash; source ./install/setup.bash; install/loop_test/bin/loop_test_1 --ros-args \
  -p measurement_duration_sec:=30.0 \
  -p warmup_cycles:=200 \
  -p rate_hz:=2000.0 \
  -p output_directory:=/tmp/loop_test_results \
  -p bus_name:=enp2s0 \
  -p slave_address:=1"