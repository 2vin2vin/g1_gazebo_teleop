#!/usr/bin/env python3
"""Send one command to the power-tool task (scripts/power_tool_task.py) and print its state.

  python3 task_cmd.py START TASK            # the whole sequence: walk, pick up, align, engage, screw in/out, release
  python3 task_cmd.py WALK TO TABLE
  python3 task_cmd.py PICK UP POWER TOOL
  python3 task_cmd.py ALIGN WITH SCREW
  python3 task_cmd.py ENGAGE TOOL
  python3 task_cmd.py SCREW IN [rev/s]      # clockwise; drives the screw in
  python3 task_cmd.py SCREW OUT [rev/s]     # anticlockwise; drives it out
  python3 task_cmd.py SET TOOL SPEED 1.5    # rev/s
  python3 task_cmd.py STOP TOOL
  python3 task_cmd.py RELEASE TOOL
  python3 task_cmd.py ABORT
  python3 task_cmd.py STATUS                # just print the state

Same as: ros2 topic pub --once /task/command std_msgs/msg/String "data: 'START TASK'"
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
    node = rclpy.create_node("task_cmd")
    state = []
    node.create_subscription(String, "/task/state", lambda m: state.append(m.data), 10)
    if text.upper() != "STATUS":
        pub = node.create_publisher(String, "/task/command", 10)
        t0 = time.time()
        while pub.get_subscription_count() == 0 and time.time() - t0 < 5.0:
            rclpy.spin_once(node, timeout_sec=0.1)
        if pub.get_subscription_count() == 0:
            print("power_tool_task is not running (is the simulation launched?)")
            return 1
        pub.publish(String(data=text))
        print(f"sent: {text}")
        time.sleep(0.3)
        state.clear()
    t0 = time.time()
    while not state and time.time() - t0 < 3.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    print(state[-1] if state else "no state yet")
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
