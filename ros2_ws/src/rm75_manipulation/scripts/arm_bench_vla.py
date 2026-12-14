#!/usr/bin/env python3
"""Run a locally fine-tuned RM75 SmolVLA policy through collision-checked MoveIt."""
import argparse
from pathlib import Path
import sys
import time


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--checkpoint',type=Path,required=True)
    parser.add_argument('--instruction',required=True)
    parser.add_argument('--urdf',type=Path,default=Path('/tmp/arm_bench_moveit.urdf'))
    parser.add_argument('--device',default='cpu')
    parser.add_argument('--steps',type=int,default=50)
    args=parser.parse_args()
    if not 1<=args.steps<=1000: parser.error('--steps must be 1..1000')
    from arm_bench.policy import SmolVLAAdapter, urdf_limits, validate_action
    policy=SmolVLAAdapter(args.checkpoint,args.device)
    limits=urdf_limits(args.urdf)
    import rclpy
    from rclpy.parameter import Parameter
    from arm_bench.grasp import VisualGrasp
    from arm_bench.capture import ObservationCache
    from arm_bench.grippers import PROFILES
    rclpy.init(args=[])
    node=VisualGrasp(parameter_overrides=[Parameter('scan_only',value=True),
                                         Parameter('use_table_prior',value=False),
                                         Parameter('gripper_profile',value=policy.tool_profile)])
    cache=ObservationCache(node,policy.tool_profile)
    try:
        # Start with a visual scene, not an empty collision world. This is a
        # planned slow-control evaluation adapter, not a high-rate servo.
        node.tool=PROFILES[policy.tool_profile];node.open_q=node.tool.travel
        node.skills.open_q=node.open_q
        if node.run()!=0: raise RuntimeError('initial visual scene scan failed')
        for _ in range(args.steps):
            _,rgb,_,state,_=cache.wait()
            started=time.monotonic()
            action=policy.predict(rgb,state,args.instruction)
            if time.monotonic()-started>10.: raise TimeoutError('policy inference exceeded 10 seconds')
            # Revalidate against fresh feedback after inference, never old state.
            _,_,_,current,_=cache.wait()
            action=validate_action(action,current,limits,
                                   max_aperture=node.tool.maximum_gap,
                                   min_aperture=node.tool.minimum_gap)
            if not node.skills.move_to_joint(action[:7]): raise RuntimeError('policy motion planning/execution failed')
            if not node.skills.grip_to(node.tool.joint_position(action[7])): raise RuntimeError('policy gripper failed')
        print('policy evaluation ended at step limit; task success is not inferred from step count')
        return 0
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node();rclpy.shutdown()

if __name__=='__main__': sys.exit(main())
