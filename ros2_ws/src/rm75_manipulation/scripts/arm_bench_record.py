#!/usr/bin/env python3
"""Record synchronized RGB/depth/state/controller targets during demonstrations."""
import argparse
from pathlib import Path
import sys
import time


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--instruction',required=True)
    parser.add_argument('--seconds',type=float,default=60.)
    parser.add_argument('--fps',type=int,default=10)
    parser.add_argument('--gripper-profile',choices=['legacy','parallel_85'],default='parallel_85')
    args=parser.parse_args()
    if not 1<=args.fps<=30 or not 0<args.seconds<=3600: parser.error('fps 1..30 and seconds (0,3600] required')
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from arm_bench.capture import ObservationCache
    from arm_bench.policy import EpisodeWriter
    rclpy.init(args=[])
    node=Node('rm75_demonstration_recorder',parameter_overrides=[Parameter('use_sim_time',value=True)])
    cache=ObservationCache(node,args.gripper_profile)
    writer=None
    try:
        cache.wait(commands=True)
        writer=EpisodeWriter(args.output,args.instruction,args.gripper_profile,args.fps)
        deadline=time.monotonic()+args.seconds
        next_sample=-float('inf')
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.02)
            sample=cache.sample(commands=True)
            if sample and sample[0]>=next_sample:
                writer.append(*sample)
                next_sample=sample[0]+1./args.fps
        print('recorded %d samples: %s' % (writer.index,args.output))
        return 0 if writer.index else 1
    except KeyboardInterrupt:
        print('recording stopped; saved %d samples' % (writer.index if writer else 0))
        return 130
    finally:
        node.destroy_node();rclpy.shutdown()

if __name__=='__main__': sys.exit(main())
