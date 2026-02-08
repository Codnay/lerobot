bash ../piper_sdk/piper_sdk/can_activate.sh can_left 1000000 "3-3:1.0"
bash ../piper_sdk/piper_sdk/can_activate.sh can_right 1000000 "3-2:1.0"

lerobot-teleoperate \
  --robot.type=bi_piper --robot.left_can=can_left --robot.right_can=can_right --robot.id=bimanual_piper \
  --teleop.type=bi_so101_leader --teleop.left_arm_port=/dev/ttyACM0 --teleop.right_arm_port=/dev/ttyACM1 --teleop.id=bimanual_leader \
  --robot.cameras='{}'
