#!/usr/bin/env python3
import rclpy

from .flight_state import FlightState
from .flight_target_node import FlightTargetNode


def main(args=None):
    rclpy.init(args=args)
    node = FlightTargetNode()
    try:
        while rclpy.ok() and node.state != FlightState.FINISHED:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
