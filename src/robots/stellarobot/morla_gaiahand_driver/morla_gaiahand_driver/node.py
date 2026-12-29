"""Single-device ROS entry point backed by the common runtime gateway."""
def main(args=None):
    from morla_runtime.ros_bridge import main as run
    return run(args, node_name='gaiahand_driver', required_plugin='morla.stellarobot.gaiahand20',
               publish_joint_states=True)
