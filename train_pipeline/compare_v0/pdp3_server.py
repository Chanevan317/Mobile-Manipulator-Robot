"""Serve a PocketDP3 checkpoint (train_pdp3.py) for compare_v0/eval_cmp.py. Runs in the pocketdp3 env.

    python train_pipeline/compare_v0/pdp3_server.py --checkpoint <run>/last.ckpt --port 9990

Each request: depth + camera pose -> point cloud in the robot frame (pointcloud.py, the converter's code) -> 1024 points
(farthest-point sampling); the last 2 observations (point cloud + the 7 joint values) -> 16 predicted actions, the
first 8 after the current step are executed (one per request), then it predicts again. Protocol: see eval_cmp.py.
"""
import argparse, io, os, pickle, socket, struct, sys
from pathlib import Path

import numpy as np
import torch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import pointcloud as PC                                                    # noqa: E402
import train_pdp3 as T                                                     # noqa: E402  (PocketDP3 on sys.path)
from to_pointcloud_zarr import fps_batch, PRE                             # noqa: E402

DEBUG = os.environ.get('PDP3_DEBUG')         # a .npz path: print cloud stats, save the first cloud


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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--checkpoint', required=True)
    ap.add_argument('--port', type=int, default=9990)
    ap.add_argument('--n_action_steps', type=int, default=None)
    args = ap.parse_args()
    ck = torch.load(args.checkpoint, map_location='cpu', weights_only=False)
    from omegaconf import OmegaConf
    cfg = OmegaConf.create(ck['cfg'])
    policy = T.build(cfg)
    policy.load_state_dict(ck['state_dict'])
    dev = torch.device('cuda')
    policy.to(dev).eval()
    n_obs = cfg.n_obs_steps; n_exec = args.n_action_steps or cfg.n_action_steps
    N = cfg.shape_meta['obs']['point_cloud']['shape'][0]
    print(f'PocketDP3 step {ck.get("step")}: horizon {cfg.horizon}, {n_obs} obs steps, executes {n_exec}', flush=True)
    rng = np.random.default_rng(0)
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(('127.0.0.1', args.port)); srv.listen(1)
    print(f'READY 127.0.0.1:{args.port}', flush=True)
    conn, _ = srv.accept()
    hist, queue, n = [], [], 0
    with torch.inference_mode():
        while True:
            req = recv(conn)
            if req is None:
                break
            if req.get('reset'):
                hist, queue = [], []
            h, w, raw = req['depth']
            depth = np.frombuffer(raw, np.uint16).reshape(h, w)
            ih, iw, rraw = req['images']['observation.images.scene']
            rgb = np.frombuffer(rraw, np.uint8).reshape(ih, iw, 3)
            K = np.asarray(req['K']).reshape(3, 3)
            raw_obs = dict(depth=depth.copy(), rgb=rgb.copy(), K=K, T=np.asarray(req['cam_pose']).reshape(4, 4),
                           base0=req['base0'], pc=None)
            hist.append([raw_obs, np.asarray(req['state'], np.float32)])
            hist = hist[-n_obs:]
            while len(hist) < n_obs:
                hist.insert(0, hist[0])
            if not queue:                                  # clouds only when predicting (FPS is the slow part)
                todo = [o for o, _ in hist if o['pc'] is None]
                cl = []
                for o in todo:
                    c = PC.cloud(o['depth'], o['rgb'], o['K'], o['T'], o['base0'])
                    cl.append(c[rng.choice(len(c), PRE, replace=False)] if len(c) > PRE else c)
                for o, pc in zip(todo, fps_batch(cl, N, dev) if cl else []):
                    o['pc'] = pc
                if DEBUG and n < 80:
                    print(f'  [{n}] crop pts {[len(c) for c in cl]}, cloud mean {hist[-1][0]["pc"][:, :3].mean(0).round(3)}, '
                          f'state {np.round(hist[-1][1], 3)}', flush=True)
                    if n == 0:
                        np.savez(DEBUG, pc=hist[-1][0]['pc'], depth=depth, rgb=rgb, K=K, T=hist[-1][0]['T'],
                                 base0=np.asarray(req['base0']), state=hist[-1][1])
                obs = {'point_cloud': torch.as_tensor(np.stack([x[0]['pc'] for x in hist]))[None].to(dev),
                       'agent_pos': torch.as_tensor(np.stack([x[1] for x in hist]))[None].to(dev)}
                act = policy.predict_action(obs)['action'][0].cpu().numpy()
                queue = list(act[:n_exec])
            send(conn, {'action': [float(x) for x in queue.pop(0)]})
            n += 1
    print(f'client left after {n} requests', flush=True)


if __name__ == '__main__':
    main()
