"""Obstacle motion process for the mixed8 scenario.

This process has no robot sensor subscriptions. It only reads simulation time
and moves the obstacles through Gazebo services (see simulation/mixed_motion.py).
"""
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

GOAL_X = 15.0
RESET_TOPIC = '/scenario/trial_collision'


def main():
    from simulation.mixed_motion import run

    rclpy.init()
    node = Node('obstacle_motion', parameter_overrides=[Parameter('use_sim_time', value=True)])
    try:
        run(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
