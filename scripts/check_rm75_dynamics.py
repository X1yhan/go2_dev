"""Headless MuJoCo 3.8 benchmark. No hardware interface."""
import json
import sys
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np


def load(path):
    root = ET.parse(path).getroot()
    ET.SubElement(ET.SubElement(root, 'mujoco'), 'compiler', strippath='false',
                  inertiafromgeom='false', fusestatic='false')
    for mesh in root.iter('mesh'):
        mesh.set('filename', str((path.parents[1] / mesh.get('filename').split('rm75_description/')[1]).resolve()))
    spec = mj.MjSpec.from_string(ET.tostring(root, encoding='unicode'))
    return root, spec


def compile_scene(path):
    root, spec = load(path)
    spec.compile()
    scene = ET.fromstring(spec.to_xml())
    equality = ET.SubElement(scene, 'equality')
    for joint in root.findall('joint'):
        mimic = joint.find('mimic')
        if mimic is not None:
            ET.SubElement(equality, 'joint', joint1=joint.get('name'), joint2=mimic.get('joint'),
                          polycoef='0 '+mimic.get('multiplier', '1')+' 0 0 0', solref='.004 1')
    contact = ET.SubElement(scene, 'contact')
    # Closed linkage pin pairs and side-by-side parallel bars (convex STL hulls).
    for a, b in [(5, 2), (3, 6), (1, 2), (3, 4)]:
        ET.SubElement(contact, 'exclude', body1=f'4C2_Link{a}', body2=f'4C2_Link{b}')
    ET.SubElement(contact, 'exclude', body1='base_link',
                  body2=next(j.find("child").get("link") for j in root.findall("joint")
                             if j.find("parent").get("link") == "base_link"))
    world = scene.find('worldbody')
    ET.SubElement(world, 'geom', name='table', type='plane', pos='0 0 -0.002', size='1 1 .1')
    probe = ET.SubElement(world, 'body', name='probe', mocap='true', pos='3 3 3')
    ET.SubElement(probe, 'geom', type='sphere', size='.008')
    m = mj.MjModel.from_xml_string(ET.tostring(scene, encoding='unicode'))
    m.opt.timestep = .001
    assert m.ngeom == 21 and m.neq == 5 and m.nq == 13
    assert np.all(m.body_mass[1:] > 0) and np.all(m.body_inertia[1:] > 0)
    return m, root


def pairs(m, d):
    return {tuple(sorted(m.body(m.geom_bodyid[g]).name for g in c.geom))
            for c in d.contact if c.dist < -1e-6}


def run(path):
    m, root = compile_scene(path)
    d = mj.MjData(m)
    assert np.allclose(m.opt.gravity, [0, 0, -9.81])
    joints = [m.joint(i).name for i in range(m.nq)]
    signs = np.array([-1 if name in ('4C2_Joint3', '4C2_Joint4') else 1 for name in joints[7:]])
    limits = np.array([[float(root.find(f"joint[@name='{name}']/limit").get(key))
                        for name in joints] for key in ('effort', 'velocity')])
    start = np.r_[np.zeros(7), signs*.01]
    end = np.r_[[.2,.35,.12,1.32,-.15,1.33,.3], signs*.85]
    # Unpowered gravity response from the bent posture.
    d.qpos[:] = end
    for _ in range(50):
        mj.mj_step(m,d)
    drift = float(np.linalg.norm(d.qpos[:7] - end[:7]))
    assert drift > .001 and not any(d.warning.number)
    mj.mj_resetData(m,d)
    d.qpos[:] = start
    # Rest to rest with inverse dynamics feedforward and feedback in gravity.
    peak = np.zeros((2, m.nq))
    err = np.zeros(m.nq)
    coupling = 0.
    for k in range(9000):
        t = min(k*.001, 8)
        w = np.pi/4
        delta = (end-start)/2
        ref = start + delta*(1-np.cos(w*t))
        vel = delta*w*np.sin(w*t)
        acc = delta*w*w*np.cos(w*t) if t < 8 else np.zeros(m.nq)
        mj.mj_forward(m, d)
        assert not pairs(m,d), (k,pairs(m,d))
        force = np.empty(m.nq)
        mj.mj_mulM(m, d, force, acc + 80*(vel-d.qvel) + 1600*(ref-d.qpos))
        force += d.qfrc_bias
        # Reduce the six ideal linkage torques to the one driven coordinate.
        force[7] = force[7:] @ signs
        force[8:] = 0
        peak = np.maximum(peak, np.abs([force,d.qvel]))
        err = np.maximum(err, abs(ref-d.qpos))
        coupling = max(coupling, np.max(abs(d.qpos[7:]-signs*d.qpos[7])))
        d.qfrc_applied[:] = force
        mj.mj_step(m,d)
        assert np.all(d.qpos >= m.jnt_range[:,0]) and np.all(d.qpos <= m.jnt_range[:,1]), k

    assert not any(d.warning.number) and abs(d.time-9)<1e-6
    assert np.all(peak <= limits) and max(err)<.01 and coupling<.005
    # Small sphere centered on each exposed surface, then removed.
    mj.mj_resetData(m,d)
    d.qpos[:] = end
    mj.mj_forward(m,d)
    probe_forces = {}
    for name in ('astra_s_body','wrist_plate','4C2_Link5','4C2_Link6'):
        g = np.flatnonzero(m.geom_bodyid == m.body(name).id)[-1]
        if name.startswith('4C2'):
            side = 1 if name.endswith('5') else -1
            d.mocap_pos[0] = d.body(name).xpos + d.body(name).xmat.reshape(3,3) @ [side*.020,.006,.022]
        else:
            d.mocap_pos[0] = d.geom_xpos[g] + d.geom_xmat[g].reshape(3,3) @ [0,0,m.geom_size[g,2]+.004]
        mj.mj_forward(m,d)
        assert tuple(sorted(('probe',name))) in pairs(m,d), (name,pairs(m,d))
        wrench = np.empty(6)
        force_n = 0.
        for idx, contact in enumerate(d.contact):
            if {m.body(m.geom_bodyid[g]).name for g in contact.geom} == {'probe',name}:
                mj.mj_contactForce(m, d, idx, wrench)
                force_n += wrench[0]
        assert force_n > 0, name
        probe_forces[name] = float(force_n)
    d.mocap_pos[0] = 3
    mj.mj_forward(m,d)
    assert not pairs(m,d)
    rng = np.random.default_rng(1218)
    hits = dict(table=0, self_collision=0, camera_arm=0, clear=0)
    example = None
    for _ in range(2000):
        d.qpos[:7] = rng.uniform(*m.jnt_range[:7].T)
        d.qpos[7:] = signs*rng.uniform(.01,.87)
        mj.mj_forward(m,d)
        contacts = pairs(m,d)
        table = any('world' in p for p in contacts)
        internal = any('world' not in p for p in contacts)
        camera = any('astra_s_body' in p and any(n.startswith('Link') for n in p) for p in contacts)
        hits['table'] += table
        hits['self_collision'] += internal
        hits['camera_arm'] += camera
        hits['clear'] += not contacts
        if camera and not table and example is None:
            example = [d.qpos.tolist(),sorted(contacts)]
    assert min(hits.values()) > 0 and example
    return dict(file=path.name, mass_kg=float(m.body_mass[1:-1].sum()), gravity_drift=drift, probe_N=probe_forces, peak_Nm=peak[0].tolist(),
                peak_rad_s=peak[1].tolist(), error_rad=err.tolist(), mimic_rad=float(coupling),
                samples=hits, camera_example=example)


if __name__ == '__main__':
    for file in sys.argv[1:]:
        print(json.dumps(run(Path(file))), flush=True)
