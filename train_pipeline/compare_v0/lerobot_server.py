"""Serve a LeRobot checkpoint (ACT, SmolVLA, ...) for compare_v0/eval_cmp.py. Runs in lerobot_env.

    python train_pipeline/compare_v0/lerobot_server.py --checkpoint <.../pretrained_model> [--n_action_steps N] --port 9990

The policy type comes from the checkpoint's config.json. Inputs it was trained with are filled from the request:
observation.state, observation.images.scene / .wrist (RGB), observation.images.scene_depth (common.depth_to_rgb of the
depth, the same picture the converter made), observation.pointcloud (act_pc: made from the depth + scene picture with
pointcloud.py and the crop stored in the checkpoint, only when the policy is about to predict; every step for
diffusion_pc). The depth-aware variants (act_rgbd, act_pc, diffusion_pc) come from the act_depth plugin. Protocol: see eval_cmp.py.
"""
import argparse, json, os, pickle, socket, struct, sys

import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, HERE)
import common as C                                                       # noqa: E402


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
    ap.add_argument('--set', action='append', default=[], help='KEY=VALUE on the policy config (e.g. off_wrist=true)')
    args = ap.parse_args()
    from lerobot.utils.import_utils import register_third_party_plugins
    register_third_party_plugins()                  # act_rgbd / act_pc (compare_v0/act_depth)
    from lerobot.policies.factory import get_policy_class
    from lerobot.processor import PolicyProcessorPipeline
    typ = json.load(open(os.path.join(args.checkpoint, 'config.json')))['type']
    cls = get_policy_class(typ)
    from lerobot.configs.policies import PreTrainedConfig
    cfg = PreTrainedConfig.from_pretrained(args.checkpoint)
    if args.n_action_steps:                         # a keyword to from_pretrained is silently ignored: set it on the config
        cfg.n_action_steps = args.n_action_steps
    for kv in args.set:
        k, v = kv.split('=', 1)
        if not hasattr(cfg, k): sys.exit(f'--set: the config has no {k}')
        setattr(cfg, k, json.loads(v.lower()) if v.lower() in ('true', 'false') else type(getattr(cfg, k))(v))
        print(f'config {k} = {getattr(cfg, k)}', flush=True)
    policy = cls.from_pretrained(args.checkpoint, config=cfg)
    dev = 'cuda'
    policy.eval().to(dev)
    pre = PolicyProcessorPipeline.from_pretrained(args.checkpoint, config_filename='policy_preprocessor.json')
    post = PolicyProcessorPipeline.from_pretrained(args.checkpoint, config_filename='policy_postprocessor.json')
    feats = list(policy.config.input_features)
    ren = {}                                         # SmolVLA: our camera keys -> camera1..3, renamed by the preprocessor
    for st in json.load(open(os.path.join(args.checkpoint, 'policy_preprocessor.json')))['steps']:
        ren.update(st.get('config', {}).get('rename_map', {}) or {})
    feats = feats + [k for k, v in ren.items() if v in feats]
    print(f'policy {typ}: inputs {feats}, chunk {getattr(policy.config, "chunk_size", "?")}, '
          f'executes {getattr(policy.config, "n_action_steps", "?")}', flush=True)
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
                policy.reset()
            batch = {'observation.state': torch.tensor(req['state'], dtype=torch.float32)[None].to(dev)}
            for key, (h, w, raw) in req['images'].items():
                if key in feats:
                    im = np.frombuffer(raw, np.uint8).reshape(h, w, 3)
                    batch[key] = torch.from_numpy(im.copy()).permute(2, 0, 1).float().div(255.0)[None].to(dev)
            if C.DEPTH_KEY in feats:
                h, w, raw = req['depth']
                im = C.depth_to_rgb(np.frombuffer(raw, np.uint16).reshape(h, w))
                batch[C.DEPTH_KEY] = torch.from_numpy(im).permute(2, 0, 1).float().div(255.0)[None].to(dev)
            pc_key = getattr(policy.config, 'pc_key', None)
            if pc_key:                                   # the cloud costs ~0.1 s: make it only when the chunk runs out
                # (ACT); Diffusion Policy keeps the last n_obs_steps observations, so it needs one every step
                if req.get('reset') or hasattr(policy, '_queues') or len(getattr(policy, '_action_queue', [])) == 0:
                    import pointcloud as PC
                    h, w, raw = req['depth']
                    sh, sw, sraw = req['images']['observation.images.scene']
                    c = PC.cloud(np.frombuffer(raw, np.uint16).reshape(h, w), np.frombuffer(sraw, np.uint8).reshape(sh, sw, 3),
                                 np.asarray(req['K']).reshape(3, 3), np.asarray(req['cam_pose']).reshape(4, 4), req['base0'],
                                 crop=policy.config.pc_crop)
                    if len(c) > PC.PRE:
                        c = c[np.random.default_rng(n).choice(len(c), PC.PRE, replace=False)]
                    pc = PC.fps_batch([c], policy.config.input_features[pc_key].shape[0], dev)[0]
                else:                                    # not used: the next action comes from the queue
                    pc = np.zeros(policy.config.input_features[pc_key].shape, np.float32)
                batch[pc_key] = torch.from_numpy(pc)[None].float().to(dev)
                wkey = getattr(policy.config, 'wpc_key', None)
                if wkey in feats:                        # wrist RGB-D cloud (Gemini 305), made at the same moments
                    if req.get('reset') or len(getattr(policy, '_action_queue', [])) == 0:
                        h, w, raw = req['wrist_depth']
                        wh, ww, wraw = req['images']['observation.images.wrist']
                        c = PC.cloud(np.frombuffer(raw, np.uint16).reshape(h, w), np.frombuffer(wraw, np.uint8).reshape(wh, ww, 3),
                                     np.asarray(req['wrist_K']).reshape(3, 3), np.asarray(req['wrist_cam_pose']).reshape(4, 4),
                                     req['base0'], crop=policy.config.pc_crop)
                        if len(c) > PC.PRE:
                            c = c[np.random.default_rng(n + 1).choice(len(c), PC.PRE, replace=False)]
                        wpc = PC.fps_batch([c], policy.config.input_features[wkey].shape[0], dev)[0]
                    else:
                        wpc = np.zeros(policy.config.input_features[wkey].shape, np.float32)
                    batch[wkey] = torch.from_numpy(wpc)[None].float().to(dev)
            batch['task'] = [req.get('task', '')]
            act = policy.select_action(pre(batch))
            act = post({'action': act}) if not isinstance(act, dict) else post(act)
            act = act['action'] if isinstance(act, dict) else act
            send(conn, {'action': [float(x) for x in act.squeeze(0).float().cpu()]})
            n += 1
    print(f'client left after {n} requests', flush=True)


if __name__ == '__main__':
    main()
