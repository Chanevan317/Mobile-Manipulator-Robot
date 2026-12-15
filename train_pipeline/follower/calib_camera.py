"""Measure the real wrist camera's lens with a printed checkerboard -> calibration/wrist_camera.json. Run in lerobot_env.

    python train_pipeline/follower/calib_camera.py --camera /dev/v4l/by-id/<wrist cam>

Print a checkerboard (default: 10 x 7 squares = 9 x 6 inner corners, 25 mm squares; measure a printed square and give
--square in metres if it came out different) and tape it FLAT on a board. The arm can stay off: hold the board in front
of the camera. A window shows the picture; when the corners are found they are drawn in colour.
    SPACE (in the window or the terminal)   take this view        Q   finish: calibrate and save
Take about 20 views: near and far, tilted left / right / up / down, the board in every part of the picture (corners
too, that is where the lens bends most). Keep the board still when you press SPACE.

The calibration is done on the SAME 640 x 360 picture the policies get (real_common.Camera), so it fits both the real
datasets and the sim: scripts/common/cameras.py reads the file and renders the sim's wrist camera with this focal
length, centre and lens distortion (OpenCV pinhole model) instead of the rough 87 deg guess.
"""
import argparse, datetime, json, math, os, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
OUT = os.path.join(HERE, 'calibration', 'wrist_camera.json')


def calibrate(views, board, square, size):
    """views: list of N x 1 x 2 corner arrays (pixels) -> (rms, K, dist). board = inner corners (cols, rows)."""
    import cv2
    import numpy as np
    obj = np.zeros((board[0] * board[1], 3), np.float32)
    obj[:, :2] = np.mgrid[0:board[0], 0:board[1]].T.reshape(-1, 2) * square
    rms, K, dist, _, _ = cv2.calibrateCamera([obj] * len(views), views, size, None, None)
    return rms, K, dist.reshape(-1)


def result(rms, K, dist, size, n, board, square):
    fx = float(K[0, 0])
    return dict(res=list(size), fx=fx, fy=float(K[1, 1]), cx=float(K[0, 2]), cy=float(K[1, 2]),
                dist=[float(d) for d in dist[:5]], rms=float(rms), views=n,
                hfov=2 * math.degrees(math.atan(size[0] / 2 / fx)), vfov=2 * math.degrees(math.atan(size[1] / 2 / K[1, 1])),
                board=list(board), square_m=square, date=datetime.date.today().isoformat(),
                camera='HD USB Camera (wrist), real_common.Camera 1920 x 1080 -> 640 x 360')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--camera', default=os.environ.get('WRIST_CAM'), required=not os.environ.get('WRIST_CAM'))
    ap.add_argument('--board', default='9x6', help='INNER corners, columns x rows (10 x 7 squares -> 9x6)')
    ap.add_argument('--square', type=float, default=0.025, help='printed square size, m')
    ap.add_argument('--out', default=OUT)
    a = ap.parse_args()
    board = tuple(int(v) for v in a.board.lower().split('x'))

    import cv2
    import real_common as RC
    cam = RC.Camera(a.camera, name='wrist camera')
    win = RC.Window('calibration: SPACE = take view, Q = finish')
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    views, last_n = [], -1
    print('SPACE = take a view (corners must show in colour), Q = finish', flush=True)
    try:
        with RC.Keys() as keys:
            while not win.closed:
                rgb, _ = cam.latest()
                gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
                ok, corners = cv2.findChessboardCorners(gray, board, cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE
                                                        + cv2.CALIB_CB_FAST_CHECK)
                show = rgb.copy()
                if ok:
                    corners = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1), crit)
                    cv2.drawChessboardCorners(show, board, corners, ok)
                cv2.putText(show, f'views {len(views)}  {"FOUND" if ok else "no board"}', (8, 24),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0) if ok else (255, 80, 80), 2)
                win.show(show)
                k = keys.get() or win.key()
                if k == 'q':
                    break
                if k in (' ', 'space'):
                    if ok:
                        views.append(corners); print(f'  view {len(views)} taken', flush=True)
                    else:
                        print('  no board found in this view: not taken', flush=True)
                time.sleep(0.03)
    finally:
        cam.close(); win.close()
    if len(views) < 8:
        sys.exit(f'only {len(views)} views: take at least 8 (about 20 is better). Nothing saved.')
    size = (RC.IMG_W, RC.IMG_H)
    rms, K, dist = calibrate(views, board, a.square, size)
    r = result(rms, K, dist, size, len(views), board, a.square)
    print(f'rms {rms:.2f} px (good: under 0.5; over 1: retake with a flat board, still shots)')
    print(f'fx {r["fx"]:.1f} fy {r["fy"]:.1f} cx {r["cx"]:.1f} cy {r["cy"]:.1f}  view {r["hfov"]:.1f} x {r["vfov"]:.1f} deg  '
          f'distortion {[round(d, 3) for d in r["dist"]]}')
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    json.dump(r, open(a.out, 'w'), indent=1)
    print(f'saved {a.out}  (the sim uses it from now on; commit it: it belongs to this camera)')


if __name__ == '__main__':
    main()
