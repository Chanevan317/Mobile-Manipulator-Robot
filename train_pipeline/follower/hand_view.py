"""Camera-only test of the hand-following perception (no arm motion). Run in lerobot_env.

    python train_pipeline/follower/hand_view.py --camera /dev/v4l/by-id/usb-HD_Camera_Manufacturer_USB_2.0_Camera-video-index0

A window shows the wrist picture with the hand's 21 points, the palm centre (red dot), the picture centre (cross) and
a status line: OPEN HAND / CLOSED HAND / HAND + OBJECT, the rough distance and the palm offset from the centre (what
the arm will try to zero). A box marks the object OWLv2 finds in the hand. Q quits.
    ... --no_object     hand only (no OWLv2: no GPU, starts faster)
    ... --save DIR      also save a picture every second (to check the detections afterwards)
    ... --seconds N     stop after N s (default: until Q)
"""
import argparse, os, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import real_common as RC                                                  # noqa: E402
import hand_track as HT                                                   # noqa: E402

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('--camera', default=os.environ.get('WRIST_CAM', '/dev/v4l/by-id/usb-HD_Camera_Manufacturer_USB_2.0_Camera-video-index0'))
ap.add_argument('--no_object', action='store_true')
ap.add_argument('--save', default=None)
ap.add_argument('--seconds', type=float, default=0)
ap.add_argument('--headless', action='store_true', help='no window (with --save)')
args = ap.parse_args()

import cv2                                                                # noqa: E402
cam = RC.Camera(args.camera)
win = None if args.headless else RC.Window('hand view (Q quits)')
trk = HT.HandTracker()
obj = None if args.no_object else HT.ObjectInHand()
if args.save:
    os.makedirs(args.save, exist_ok=True)
t0, t_save, n, fps, last, tprev = time.time(), 0.0, 0, 30.0, -1, time.time()
try:
    while True:
        if args.seconds and time.time() - t0 > args.seconds:
            break
        if cam.n == last:
            time.sleep(0.003); continue
        last = cam.n
        rgb, _ = cam.latest()
        tic = time.time(); hand = trk(rgb); dt = time.time() - tic
        if obj is not None:
            obj.update(rgb, hand)
        n += 1; now = time.time(); fps = 0.9 * fps + 0.1 / max(now - tprev, 1e-3); tprev = now
        if hand is None:
            txt = 'NO HAND'
        else:
            state = 'HAND + OBJECT' if (obj and obj.holding) else ('OPEN HAND' if hand.open else 'CLOSED HAND')
            txt = (f'{state}  ~{hand.dist_m * 100:.0f} cm  off x {hand.offset[0]:+.2f} y {hand.offset[1]:+.2f}  '
                   f'fingers {hand.fingers_out}/4')
        txt += f'   {fps:4.1f} fps, hand {dt * 1000:.0f} ms' + (f', object {obj.hz:.1f}/s' if obj else '')
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        HT.draw(bgr, hand, obj, txt)
        if args.save and time.time() - t_save > 1.0:
            t_save = time.time(); cv2.imwrite(os.path.join(args.save, f'hand_{int(t_save - t0):03d}.jpg'), bgr)
            print(txt, flush=True)
        if win is not None:
            win.show(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
            if win.key() == 'q' or win.closed:
                break
finally:
    cam.close()
    if obj:
        obj.close()
    if win is not None:
        win.close()
