"""Serve a trained shape_v0 policy to eval.py over a local socket. Same file for both kinds:

    conda activate lerobot_env      # ACT / Diffusion: a LeRobot pretrained_model folder
    python train_pipeline/shape_v0/policy_server.py --checkpoint outputs/shape_v0/act/checkpoints/last/pretrained_model
    conda activate pocketdp3        # DP3 / PocketDP3: a train_dp3.py .ckpt
    python train_pipeline/shape_v0/policy_server.py --checkpoint outputs/shape_v0/pdp3/last.ckpt

Request (length-prefixed pickle): state (8), head_mask / head_depth / wrist_mask / wrist_depth (already noisy: eval.py
applies perturb.py, the same way the converter did), head_K / wrist_K, head_pose / wrist_pose (4x4), reset (first step of
a trial). Reply: action (8) + 'predicted' (true when this step ran the network) + 'ms' (network time).
LeRobot policies get perturb.encode_image pictures; DP3 / PocketDP3 get the fused labelled cloud (pcl.fps_batch, 1024
points, 256 for the target), made only for the observations used when it predicts.
"""
import argparse
import json
import os
import pickle
import socket
import struct
import sys
import time
from pathlib import Path

import numpy as np
import torch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import perturb as PT  # noqa: E402


def _exact(conn, n):
    buf = b''
    while len(buf) < n:
        part = conn.recv(n - len(buf))
        if not part:
            return None
        buf += part
    return buf


def recv(conn):
    head = _exact(conn, 4)
    return None if head is None else pickle.loads(_exact(conn, struct.unpack('>I', head)[0]))


def send(conn, obj):
    data = pickle.dumps(obj, protocol=4)
    conn.sendall(struct.pack('>I', len(data)) + data)


class LeRobotPolicy:
    def __init__(self, ck, n_action_steps=None, gripper=False, tcp=False):
        self.ex = dict(gripper=gripper, tcp=tcp)
        try:
            from lerobot.utils.import_utils import register_third_party_plugins
            register_third_party_plugins()
        except Exception as ex:                                     # a stale plugin entry must not stop the server
            print('plugins:', ex)
        from lerobot.configs.policies import PreTrainedConfig
        from lerobot.policies.factory import get_policy_class
        from lerobot.processor import PolicyProcessorPipeline
        typ = json.load(open(os.path.join(ck, 'config.json')))['type']
        cfg = PreTrainedConfig.from_pretrained(ck)
        if n_action_steps:
            cfg.n_action_steps = n_action_steps
        self.policy = get_policy_class(typ).from_pretrained(ck, config=cfg).eval().to('cuda')
        self.pre = PolicyProcessorPipeline.from_pretrained(ck, config_filename='policy_preprocessor.json')
        self.post = PolicyProcessorPipeline.from_pretrained(ck, config_filename='policy_postprocessor.json')
        self.name = f'{typ} (executes {getattr(cfg, "n_action_steps", "?")})'

    def reset(self):
        self.policy.reset()

    def __call__(self, req):
        b = {'observation.state': torch.tensor(req['state'], dtype=torch.float32)[None].cuda(), 'task': ['pick the target and pull it out']}
        for cam in ('head', 'wrist'):
            im = PT.encode(cam, req[f'{cam}_mask'], req[f'{cam}_depth'], req['state'], req[f'{cam}_pose'], req[f'{cam}_K'], **self.ex)
            b[f'observation.images.{cam}'] = torch.from_numpy(im).permute(2, 0, 1).float().div(255.0)[None].cuda()
        q = getattr(self.policy, '_action_queue', None)
        if q is None and hasattr(self.policy, '_queues'):
            q = self.policy._queues.get('action')
        predicted = q is None or len(q) == 0
        a = self.policy.select_action(self.pre(b))
        a = self.post({'action': a}) if not isinstance(a, dict) else self.post(a)
        a = a['action'] if isinstance(a, dict) else a
        return a.squeeze(0).float().cpu().numpy(), predicted


class DP3Policy:
    def __init__(self, ck, n_action_steps=None):
        import train_dp3 as T
        from omegaconf import OmegaConf
        d = torch.load(ck, map_location='cpu', weights_only=False)
        self.cfg = OmegaConf.create(d['cfg'])
        self.policy = T.build(self.cfg)
        self.policy.load_state_dict(d['state_dict'])
        self.policy.to('cuda').eval()
        self.n_obs = self.cfg.n_obs_steps
        self.n_exec = n_action_steps or self.cfg.n_action_steps
        self.N = self.cfg.shape_meta['obs']['point_cloud']['shape'][0]
        self.rng = np.random.default_rng(0)
        self.name = f'{d.get("model", "dp3")} step {d.get("step")} (executes {self.n_exec})'
        self.reset()

    def reset(self):
        self.hist, self.queue = [], []

    def _cloud(self, r):
        from pcl import fps_batch
        c = PT.crop(np.concatenate([PT.backproject(r['head_mask'], r['head_depth'], np.asarray(r['head_K']), np.asarray(r['head_pose']), 0.0),
                                    PT.backproject(r['wrist_mask'], r['wrist_depth'], np.asarray(r['wrist_K']), np.asarray(r['wrist_pose']), 1.0)]))
        return fps_batch([c[c[:, 3] > 0.5]], [c[c[:, 3] <= 0.5]], self.N, 256, 'cuda', self.rng)[0]

    def __call__(self, req):
        self.hist.append([req, None, np.asarray(req['state'], np.float32)])
        self.hist = self.hist[-self.n_obs:]
        while len(self.hist) < self.n_obs:
            self.hist.insert(0, self.hist[0])
        predicted = not self.queue
        if predicted:
            for h in self.hist:
                if h[1] is None:
                    h[1] = self._cloud(h[0])
            obs = {'point_cloud': torch.as_tensor(np.stack([h[1] for h in self.hist]))[None].cuda(),
                   'agent_pos': torch.as_tensor(np.stack([h[2] for h in self.hist]))[None].cuda()}
            self.queue = list(self.policy.predict_action(obs)['action'][0].cpu().numpy()[:self.n_exec])
        for h in self.hist:                                         # drop pictures no longer needed
            if h[1] is not None:
                h[0] = None
        return self.queue.pop(0), predicted


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--checkpoint', required=True)
    ap.add_argument('--port', type=int, default=9990)
    ap.add_argument('--n_action_steps', type=int, default=None)
    ap.add_argument('--gripper', action='store_true', help='draw the gripper into the masks (models trained on convert --gripper data)')
    ap.add_argument('--tcp', action='store_true', help='picture channel 1 around the jaws (convert --tcp data)')
    args = ap.parse_args()
    ck = args.checkpoint
    pol = DP3Policy(ck, args.n_action_steps) if ck.endswith('.ckpt') else LeRobotPolicy(ck, args.n_action_steps, args.gripper, args.tcp)
    print('policy', pol.name, flush=True)
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(('127.0.0.1', args.port)); srv.listen(1)
    print(f'READY 127.0.0.1:{args.port}', flush=True)
    conn, _ = srv.accept()
    n = 0
    with torch.inference_mode():
        while True:
            req = recv(conn)
            if req is None:
                break
            if req.get('reset'):
                pol.reset()
            t = time.time()
            a, pr = pol(req)
            torch.cuda.synchronize()
            send(conn, {'action': [float(x) for x in a], 'predicted': bool(pr), 'ms': (time.time() - t) * 1000})
            n += 1
    print(f'client left after {n} requests', flush=True)


if __name__ == '__main__':
    main()
