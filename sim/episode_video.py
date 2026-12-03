"""Side-by-side MP4 of sim teacher episodes: third-person overview (left) and wrist camera (right), for people.

    python3 sim/episode_video.py RUN_DIR [OUT.mp4]     # RUN_DIR made by sim/can_teacher.py --overview
"""
import json
import subprocess
import sys
import tempfile
from pathlib import Path

import cv2
import numpy as np


def main():
    run = Path(sys.argv[1])
    out = Path(sys.argv[2]) if len(sys.argv) > 2 else run / 'episodes.mp4'
    with tempfile.TemporaryDirectory() as tmp:
        n = 0
        for ep in sorted((run / 'episodes').glob('ep_*')):
            meta = json.loads((ep / 'meta.json').read_text())
            label = f"{meta.get('object', 'can')} ep {meta['episode']}: {'OK' if meta['success'] else 'FAIL'}" \
                    f" lift {meta['lifted_m'] * 100:.1f} cm"
            for f in sorted((ep / 'rgb').glob('*.jpg')):
                wrist = cv2.imread(str(f))
                o = ep / 'overview' / f.name
                over = cv2.imread(str(o)) if o.exists() else np.zeros_like(wrist)
                frame = np.hstack([over, wrist])
                cv2.putText(frame, label, (12, 30), cv2.FONT_HERSHEY_SIMPLEX, .8, (255, 255, 255), 2, cv2.LINE_AA)
                cv2.putText(frame, 'wrist camera (policy input)', (652, 30), cv2.FONT_HERSHEY_SIMPLEX, .6,
                            (255, 255, 255), 1, cv2.LINE_AA)
                cv2.imwrite(f'{tmp}/{n:05d}.jpg', frame)
                n += 1
        if not n:
            raise SystemExit(f'no frames under {run}/episodes')
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', '10', '-i', f'{tmp}/%05d.jpg',
                        '-c:v', 'libx264', '-pix_fmt', 'yuv420p', str(out)], check=True)
    print(out)


if __name__ == '__main__':
    main()
