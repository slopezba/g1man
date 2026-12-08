#!/usr/bin/env python3
"""Set the typed empty base-DOF array on Humble and configure TPIK inactive."""

import rclpy
from controller_manager.controller_manager_services import configure_controller, service_caller
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.node import Node


def main():
    rclpy.init()
    node = Node('configure_g1_tpik')
    try:
        # ROS 2 static typing requires INTEGER_ARRAY even when the value is empty.
        parameter = Parameter(
            name='active_base_dofs',
            value=ParameterValue(type=ParameterType.PARAMETER_INTEGER_ARRAY),
        )
        response = service_caller(
            node, '/task_priority_controller/set_parameters_atomically', SetParametersAtomically,
            SetParametersAtomically.Request(parameters=[parameter]), service_timeout=10.0,
        )
        if not response.result.successful:
            raise RuntimeError(f'Could not disable base DOFs: {response.result.reason}')
        if not configure_controller(node, '/controller_manager', 'task_priority_controller').ok:
            raise RuntimeError('Could not configure task_priority_controller')
        node.get_logger().info('Configured task_priority_controller (inactive, arms only)')
        return 0
    except (RuntimeError, KeyboardInterrupt) as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
