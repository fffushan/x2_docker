#!/usr/bin/env python3
"""Automatic native-mode markers for a running capture.

Polls the read-only `GetMcAction` service and republishes every *change* of
`info.action_desc` as a `std_msgs/String` marker on `/x2_capture/event`, so a capture
can be attributed to native modes without the operator sending markers by hand.

Read-only with respect to robot motion: it calls one read-only service and publishes
only on our own marker topic. It never issues a mode command.

Run it while a capture is running (in the same environment as `x2_capture.sh`):

    ./mode_automarker.py                     # until interrupted
    timeout 600 ./mode_automarker.py         # bounded

Markers are written as `native:auto:<ACTION_DESC>`. `analyze_bag.py` reads the same
topic, so these segments work exactly like hand-sent markers.
"""

from __future__ import annotations

import argparse
import sys
import time

ACTION_SRV = "/aimdk_5Fmsgs/srv/GetMcAction"
MARKER_TOPIC = "/x2_capture/event"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--service", default=ACTION_SRV)
    ap.add_argument("--marker-topic", default=MARKER_TOPIC)
    ap.add_argument("--period", type=float, default=0.5, help="poll period in seconds")
    ap.add_argument("--timeout", type=float, default=1.0, help="per-call timeout in seconds")
    args = ap.parse_args()

    import rclpy
    from aimdk_msgs.srv import GetMcAction
    from rclpy.node import Node
    from std_msgs.msg import String

    rclpy.init()
    node = Node("x2_capture_automarker")
    pub = node.create_publisher(String, args.marker_topic, 10)
    client = node.create_client(GetMcAction, args.service)
    if not client.wait_for_service(timeout_sec=10.0):
        print(f"error: {args.service} not available", file=sys.stderr)
        return 1

    # The recorder must be matched before the first marker, or the opening marker is lost to
    # the discovery race (a publish before matching goes nowhere). Wait for a subscriber, and
    # give up after a bounded wait so the tool can never block a capture.
    deadline = time.time() + 20.0
    while time.time() < deadline:
        if pub.get_subscription_count() > 0:
            break
        time.sleep(0.2)
    if pub.get_subscription_count() == 0:
        print("warning: no marker subscriber matched after 20 s; markers may be dropped",
              file=sys.stderr, flush=True)
    else:
        print(f"marker subscriber matched ({pub.get_subscription_count()} subscription(s))",
              flush=True)

    last: str | None = None
    published = 0
    try:
        while True:
            future = client.call_async(GetMcAction.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=args.timeout)
            response = future.result()
            if response is not None:
                desc = str(getattr(getattr(response, "info", None), "action_desc", "") or "")
                if desc and desc != last:
                    msg = String()
                    msg.data = f"native:auto:{desc}"
                    for _ in range(3):  # the recorder's queue is shallow; be redundant
                        pub.publish(msg)
                        time.sleep(0.05)
                    published += 1
                    print(
                        f"{time.strftime('%H:%M:%S')} marker {msg.data}",
                        flush=True,
                    )
                    last = desc
            time.sleep(args.period)
    except KeyboardInterrupt:
        pass
    finally:
        print(f"stopped after {published} marker(s)", flush=True)
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
