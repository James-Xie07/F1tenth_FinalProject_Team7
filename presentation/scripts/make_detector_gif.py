import sys, json, math
sys.path.insert(0, '/home/aniruddah/roboracer_ws/src/F1tenth_FinalProject_Team7/ball_dribble')
import cv2, numpy as np
from PIL import Image
from ball_dribble.ball_vision import detect
out = sys.argv[1]
frames = []
for b, i0, n in (('cam_dbg', 326, 120), ('cam_dbg_3', 40, 120)):
    idx = json.load(open(f'frames/{b}/index.json')); K = idx['K']; K = (K[0], K[4], K[2], K[5])
    for f in idx['frames'][i0:i0 + n:4]:
        c = cv2.imread(f"frames/{b}/{f['name']}_c.png"); d = cv2.imread(f"frames/{b}/{f['name']}_d.png", -1).astype(np.float32) * 0.001
        old = detect(c, d, K, dict(detector='core', pitch_rad=math.radians(19), cam_z=0.175, plane_ratio_lo=0.33, plane_ratio_hi=3.0))
        new = detect(c, d, K, dict(pitch_rad=math.radians(15.5), roll_rad=math.radians(4.3), cam_z=0.189))
        A, B = c.copy(), c.copy()
        for img, det, col, lab in ((A, old, (40, 40, 235), 'Old detector (HSV + core circle)'), (B, new, (60, 200, 60), 'New robust detector')):
            if det and det['z_surface'] is not None:
                cv2.circle(img, (det['cx'], det['cy']), int(round(det['r'])) + 3, col, 4, cv2.LINE_AA)
            cv2.rectangle(img, (0, 0), (640, 44), (30, 30, 30), -1)
            cv2.putText(img, lab, (12, 31), cv2.FONT_HERSHEY_SIMPLEX, 0.9, col, 2, cv2.LINE_AA)
        im = np.hstack([A, np.full((480, 12, 3), 250, np.uint8), B])
        im = cv2.resize(im, (im.shape[1] * 3 // 4, im.shape[0] * 3 // 4), interpolation=cv2.INTER_AREA)
        frames.append(Image.fromarray(im[:, :, ::-1]))
pal = frames[0].quantize(colors=64, method=Image.Quantize.MEDIANCUT)
q = [f.quantize(palette=pal, dither=Image.Dither.NONE) for f in frames]
q[0].save(out, save_all=True, append_images=q[1:], duration=220, loop=0, optimize=True)
frames[len(frames) // 4].save(out.replace('.gif', '_still.png'))
print(len(frames), frames[0].size)
