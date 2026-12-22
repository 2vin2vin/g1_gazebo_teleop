#!/usr/bin/env python3
"""Send one command to the manual bolt drive (screw_controller.py) and print its status.

  python3 screw_cmd.py BOLT 2                # select bolt 2 (the one beside ArUco marker 2)
  python3 screw_cmd.py MOVE IN               # tighten the selected bolt (until it is tight)
  python3 screw_cmd.py MOVE OUT              # loosen it (until the end of its travel)
  python3 screw_cmd.py ROTATE CLOCKWISE
  python3 screw_cmd.py ROTATE ANTICLOCKWISE
  python3 screw_cmd.py STOP
  python3 screw_cmd.py SET POSITION -0.005   # metres; 0 = tight, - = head that far out (-0.020 .. 0)
  python3 screw_cmd.py BOLT 4 SET POSITION 0 # select and command at once
  python3 screw_cmd.py STATUS                # just print the status

Same as: ros2 topic pub --once /screw/command std_msgs/msg/String "data: 'BOLT 2 MOVE IN'"
"""
import sys
import time

import rclpy
from std_msgs.msg import String


def main():
    text = " ".join(sys.argv[1:]).strip()
    if not text:
        print(__doc__)
        return 1
    rclpy.init()
    node = rclpy.create_node("screw_cmd")
    state = []
    node.create_subscription(String, "/screw/state", lambda m: state.append(m.data), 10)
    if text.upper() != "STATUS":
        pub = node.create_publisher(String, "/screw/command", 10)
        t0 = time.time()
        while pub.get_subscription_count() == 0 and time.time() - t0 < 5.0:  # wait for the controller
            rclpy.spin_once(node, timeout_sec=0.1)
        if pub.get_subscription_count() == 0:
            print("screw_controller is not running (is the simulation launched?)")
            return 1
        pub.publish(String(data=text))
        print(f"sent: {text}")
    t0 = time.time()
    while not state and time.time() - t0 < 3.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    print(state[-1] if state else "no status yet")
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
