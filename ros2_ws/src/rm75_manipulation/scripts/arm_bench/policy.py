"""Optional learned VLA adapter and dataset format. Does not import ROS/torch eagerly."""
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from arm_bench.constants import ARM_JOINTS

STATE_NAMES = ARM_JOINTS + ['gripper_aperture_m']


def validate_action(action, state, limits, max_joint_delta=.12, max_aperture=.085, min_aperture=0.):
    a, s = np.asarray(action, dtype=float), np.asarray(state, dtype=float)
    bounds = np.asarray(limits, dtype=float)
    if a.shape != (8,) or s.shape != (8,) or bounds.shape != (7,2):
        raise ValueError('expected 7 absolute joint radians + aperture metres')
    if not np.isfinite(a).all() or not np.isfinite(s).all() or not np.isfinite(bounds).all():
        raise ValueError('non-finite policy action/state/limits')
    if np.any(a[:7] < bounds[:,0]) or np.any(a[:7] > bounds[:,1]):
        raise ValueError('policy joint limit violation')
    if np.any(np.abs(a[:7]-s[:7]) > max_joint_delta):
        raise ValueError('policy joint step exceeds %.3f rad' % max_joint_delta)
    if not min_aperture <= a[7] <= max_aperture:
        raise ValueError('policy aperture outside tool range')
    return a.tolist()


def urdf_limits(path):
    root = ET.parse(path).getroot()
    limits = []
    for name in ARM_JOINTS:
        joint = root.find("joint[@name='%s']" % name)
        limit = joint.find('limit') if joint is not None else None
        if limit is None or 'lower' not in limit.attrib or 'upper' not in limit.attrib:
            raise ValueError('missing bounded URDF joint: ' + name)
        limits.append((float(limit.get('lower')), float(limit.get('upper'))))
    return limits


class SmolVLAAdapter:
    """Load a locally fine-tuned RM75 checkpoint plus saved normalization processors.

    A separate rm75_contract.json prevents accidental execution of a checkpoint
    trained on different action units or a different robot.
    """
    def __init__(self, checkpoint, device='cpu'):
        checkpoint = Path(checkpoint)
        contract = json.loads((checkpoint/'rm75_contract.json').read_text())
        if contract.get('state_names') != STATE_NAMES or contract.get('action_units') != 'absolute_radians_aperture_metres':
            raise ValueError('checkpoint is not calibrated for the RM75 action contract')
        self.image_key = contract['image_key']
        self.tool_profile = contract['gripper_profile']
        import torch
        from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy
        from lerobot.policies.factory import make_pre_post_processors
        self.torch = torch
        self.model = SmolVLAPolicy.from_pretrained(str(checkpoint)).to(device).eval()
        if tuple(self.model.config.output_features['action'].shape) != (8,):
            raise ValueError('checkpoint output must contain eight actions')
        self.pre, self.post = make_pre_post_processors(
            self.model.config, pretrained_path=str(checkpoint),
            preprocessor_overrides={'device_processor': {'device': device}})

    def predict(self, rgb, state, instruction):
        torch = self.torch
        # MoveIt execution is slower than the training control period. Always
        # re-observe and discard the previous action chunk after each motion.
        self.model.reset()
        observation = {
            self.image_key: torch.from_numpy(np.ascontiguousarray(rgb)).permute(2,0,1).float()/255.,
            'observation.state': torch.tensor(state, dtype=torch.float32),
            'task': instruction,
        }
        with torch.inference_mode():
            action = self.post(self.model.select_action(self.pre(observation)))
        return action.detach().cpu().numpy().reshape(-1).tolist()


class EpisodeWriter:
    """Lossless raw demonstrations; actions are controller desired states, not observations."""
    def __init__(self, directory, instruction, gripper_profile='parallel_85', fps=10):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=False)
        if not instruction.strip() or not math.isfinite(fps) or fps <= 0:
            raise ValueError('instruction and positive FPS required')
        self.index = 0
        self.last_stamp = -math.inf
        manifest = {'schema_version': 1, 'instruction': instruction, 'state_names': STATE_NAMES,
                    'action_units': 'absolute_radians_aperture_metres', 'gripper_profile': gripper_profile,
                    'fps': fps, 'image_key': 'observation.images.wrist', 'depth_unit': 'metres',
                    'action_source': 'joint_trajectory_controller.desired.positions'}
        (self.directory/'manifest.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2))

    def append(self, stamp, rgb, depth, state, action):
        state, action = np.asarray(state, np.float32), np.asarray(action, np.float32)
        if not math.isfinite(stamp) or stamp <= self.last_stamp:
            raise ValueError('episode timestamps must increase')
        if state.shape != (8,) or action.shape != (8,) or not np.isfinite(state).all() or not np.isfinite(action).all():
            raise ValueError('episode state/action must be eight finite values')
        if rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3 or depth.shape != rgb.shape[:2]:
            raise ValueError('RGB/depth shape or encoding mismatch')
        np.savez_compressed(self.directory/('%06d.npz' % self.index),
                            timestamp=stamp, rgb=rgb, depth=depth, state=state, action=action)
        self.last_stamp = stamp
        self.index += 1


def resample_indices(stamps, fps):
    stamps=np.asarray(stamps,dtype=float)
    if stamps.ndim!=1 or len(stamps)<2 or not np.isfinite(stamps).all() or fps<=0:
        raise ValueError('episode needs at least two finite timestamps and positive FPS')
    if np.any(np.diff(stamps)<=0) or np.any(np.diff(stamps)>2.5/fps):
        raise ValueError('episode has non-increasing timestamps or a recording gap')
    grid=np.arange(stamps[0],stamps[-1]+1e-8,1./fps)
    return [int(np.argmin(abs(stamps-t))) for t in grid]
