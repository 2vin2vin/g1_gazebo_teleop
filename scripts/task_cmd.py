#!/usr/bin/env python3
"""Send one command to the power-tool task (scripts/power_tool_task.py) and print its state.

  python3 task_cmd.py TIGHTEN 2             # find marker 2, tighten the bolt beside it (pick up / put back the tool)
  python3 task_cmd.py TIGHTEN 0 2 4         # several, in this order
  python3 task_cmd.py TIGHTEN ALL           # every bolt whose marker is found
  python3 task_cmd.py LOOSEN 3              # loosen bolt 3 by loosen_turns (default 3 turns)
  python3 task_cmd.py START TASK            # find the bolts, tighten every loose one
  python3 task_cmd.py LOCATE BOLTS          # turn / lean the torso, find the markers, report the bolts
  python3 task_cmd.py WALK TO TABLE
  python3 task_cmd.py PICK UP POWER TOOL
  python3 task_cmd.py SELECT BOLT 2         # the bolt ALIGN / ENGAGE / SCREW work on
  python3 task_cmd.py ALIGN WITH BOLT
  python3 task_cmd.py ENGAGE TOOL
  python3 task_cmd.py SCREW IN [rev/s]      # tighten the selected bolt (until tight)
  python3 task_cmd.py SCREW OUT [rev/s]     # loosen it
  python3 task_cmd.py SET TOOL SPEED 1.5    # rev/s
  python3 task_cmd.py STOP TOOL
  python3 task_cmd.py RELEASE TOOL
  python3 task_cmd.py ABORT
  python3 task_cmd.py STATUS                # just print the state

One job at a time: a command that starts a job while another is running is REFUSED (the answer says which job is
busy); wait for "<job> done" / "TASK COMPLETE" or send ABORT first.

Same as: ros2 topic pub --once /task/command std_msgs/msg/String "data: 'TIGHTEN 2'"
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
    # wait for the task's answer to this command (its state carries reply="ACCEPTED ..." / "REFUSED ...")
    t0 = time.time()
    while time.time() - t0 < 3.0:
        rclpy.spin_once(node, timeout_sec=0.1)
        if state and (text.upper() == "STATUS" or text in state[-1].split('reply="', 1)[-1]):
            break
    if not state:
        print("no state yet")
    else:
        s = state[-1]
        reply = s.split('reply="', 1)[1].split('"', 1)[0] if 'reply="' in s else ""
        if reply and text.upper() != "STATUS":
            print(reply)
        print(s)
        if reply.startswith("ACCEPTED") and text.upper() != "STATUS":
            print("progress: printed in the launch terminal; or: python3 scripts/task_cmd.py STATUS")
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
