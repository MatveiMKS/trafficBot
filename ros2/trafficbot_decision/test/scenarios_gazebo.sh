#!/bin/bash
# Scénarios du behavior tree de décision dans Gazebo, sans fenêtre (~3 min).
# Le robot est posé devant chaque situation et ne bouge pas (pas encore de
# /cmd_vel) : on vérifie les actions choisies dans les logs de décision.
#   ./scenarios_gazebo.sh      (workspace compilé dans ~/ros2_ws)
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
OUT=~/ros2_ws/logs/fsm_tests
mkdir -p $OUT

stop_all() {
  pkill -INT -f "ros2 launch trafficbot" ; sleep 4
  pkill -9 -f "ign gazebo" ; pkill -9 -f "trafficbot_gazebo/lib" ; pkill -9 -f "decision_node"
  pkill -9 -f parameter_bridge ; pkill -9 -f robot_state_publisher ; sleep 2
}

# nom x y yaw duree intersection_apres(s, 0 = jamais)
run() {
  local name=$1 x=$2 y=$3 yaw=$4 dur=$5 inter=$6 ouv=$7
  echo "=== $name (x=$x y=$y yaw=$yaw) ==="
  stop_all
  ros2 launch trafficbot_gazebo circuit.launch.py gui:=false x:=$x y:=$y yaw:=$yaw > $OUT/$name.sim.log 2>&1 &
  sleep 12
  if [ -n "$ouv" ]; then
    ros2 topic pub -r 5 /traffic/openings std_msgs/msg/String "{data: '${ouv#-}'}" >/dev/null 2>&1 & sleep 3
  fi
  ros2 launch trafficbot_decision decision.launch.py > $OUT/$name.fsm.log 2>&1 &
  ros2 topic echo /traffic/forbidden_branches std_msgs/msg/String > $OUT/$name.forbidden.log 2>&1 &
  ros2 topic echo /traffic/branch_choice std_msgs/msg/String > $OUT/$name.branch.log 2>&1 &
  ros2 topic echo /traffic/detections --field detections > $OUT/$name.det.log 2>&1 &
  if [ "$inter" != "0" ]; then
    sleep $inter
    timeout 6 ros2 topic pub -r 5 /traffic/at_intersection std_msgs/msg/Bool "{data: true}" >/dev/null 2>&1
    timeout 3 ros2 topic pub -r 5 /traffic/at_intersection std_msgs/msg/Bool "{data: false}" >/dev/null 2>&1
    sleep $((dur - inter - 9))
  else
    sleep $dur
  fi
  python3 -c "import rclpy,math;from rclpy.node import Node;from sensor_msgs.msg import LaserScan;from rclpy.qos import qos_profile_sensor_data as q;rclpy.init();n=Node(\"chk\");m=[];n.create_subscription(LaserScan,\"/scan\",lambda s:m.append(min([r for i,r in enumerate(s.ranges) if abs(math.atan2(math.sin(s.angle_min+i*s.angle_increment),math.cos(s.angle_min+i*s.angle_increment)))<0.35 and s.range_min<r<s.range_max] or [-1])),q);[rclpy.spin_once(n,timeout_sec=1) for _ in range(5)];print(\"-- distance devant (scan):\",m)"
  pkill -f "ros2 topic echo"; pkill -f "ros2 topic pub"
  echo "-- transitions :"; grep -oE "\] (.* -> .*|Branche choisie.*)" $OUT/$name.fsm.log
  echo "-- demi-tours demandés : $(grep -c "Pas de serveur" $OUT/$name.fsm.log)"
  echo "-- branches interdites publiées :"; grep data: $OUT/$name.forbidden.log | sort -u | tr '\n' ' '; echo
  echo "-- branche choisie :"; grep data: $OUT/$name.branch.log | sort -u | tr '\n' ' '; echo
  echo "-- classes détectées :"; grep -oE "class_id=.[a-z_]+" $OUT/$name.det.log | sort | uniq -c | tr '\n' ' '; echo
}

run stop_J1        1.0 0.0 0.0     40 25
run feu_J2         2.8 2.4 3.1416  40 0
run sens_interdit  2.0 1.9 -1.5708 35 15
run mur_demi_tour  2.75 1.2 0.0    25 0
run mur_virage     2.75 1.2 0.0    25 0 gauche
stop_all
echo FIN
