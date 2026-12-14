#!/usr/bin/env python3
"""Export raw RM75 episode folders into a local LeRobot dataset (optional extra)."""
import argparse
import json
from pathlib import Path
import sys
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'ros2_ws/src/rm75_manipulation/scripts'))
from arm_bench.policy import STATE_NAMES, resample_indices


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--episodes',type=Path,nargs='+',required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--repo-id',required=True)
    args=parser.parse_args()
    manifests=[json.loads((d/'manifest.json').read_text()) for d in args.episodes]
    fps=manifests[0]['fps']
    if any(m['fps']!=fps or m['state_names']!=STATE_NAMES or m['gripper_profile']!=manifests[0]['gripper_profile'] for m in manifests):
        parser.error('all episodes must share FPS, joint names and gripper profile')
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    first=np.load(sorted(args.episodes[0].glob('*.npz'))[0])
    image_key='observation.images.camera1'
    dataset=LeRobotDataset.create(repo_id=args.repo_id,root=args.output,fps=fps,
        robot_type='rm75',use_videos=False,features={
            'observation.state':{'dtype':'float32','shape':(8,),'names':STATE_NAMES},
            'action':{'dtype':'float32','shape':(8,),'names':STATE_NAMES},
            image_key:{'dtype':'image','shape':first['rgb'].shape,'names':['height','width','channels']}})
    for directory,manifest in zip(args.episodes,manifests):
        paths=sorted(directory.glob('*.npz'))
        stamps=[]
        for path in paths:
            with np.load(path) as sample: stamps.append(float(sample['timestamp']))
        for index in resample_indices(stamps,fps):
            with np.load(paths[index]) as sample:
                dataset.add_frame({'observation.state':sample['state'],'action':sample['action'],
                                   image_key:sample['rgb'],'task':manifest['instruction']})
        dataset.save_episode()
    dataset.finalize()
    contract={'state_names':STATE_NAMES,'action_units':'absolute_radians_aperture_metres',
              'gripper_profile':manifests[0]['gripper_profile'],'image_key':image_key}
    (args.output/'rm75_contract.json').write_text(json.dumps(contract,indent=2))
    print('exported locally; no data uploaded: %s' % args.output)

if __name__=='__main__': main()
