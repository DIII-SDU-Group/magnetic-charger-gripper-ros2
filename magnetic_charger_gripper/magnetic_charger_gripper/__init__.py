"""ROS 2 driver of the magnetic charger/gripper board.

- ``protocol``: the board's serial protocol (no ROS);
- ``gripper_safety``: the command state and the OPEN gate (no ROS);
- ``bench_interlock``: the integrator's hook into the bench override;
- ``node``: the lifecycle node (``charger_gripper_node.py``);
- ``testing``: a fake board on a pseudo-terminal, for tests.
"""
