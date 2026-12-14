"""Render a reviewed PX4 diagnostic video with a static whole-flight telemetry panel."""
import argparse
import hashlib
import json
import math
import subprocess
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

W, H = 1920, 1080
SOURCE_HASH = '7bed7907ab92cafdbf591b2a84adcf8a5ebc94f4d54d2959f69199852e3a300f'
TELEMETRY_HASH = 'fb2e20ec889df90b1182c7a1f1e3ab821ff35a7a202386781be61c0f10691abc'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def render(source, telemetry, output):
    if digest(source) != SOURCE_HASH or digest(telemetry) != TELEMETRY_HASH:
        raise ValueError('Expected exact reviewed diagnostic artifact 16794671127')
    rows = [json.loads(line) for line in telemetry.read_text().splitlines()]
    states = [r for r in rows if r['topic'] == 'state']
    arm = next(r for r in states if r['armed'])
    disarm = next(r for r in states if not r['armed'] and r['receipt_s'] > arm['receipt_s'])
    start, end = arm['receipt_s'], disarm['receipt_s']
    elapsed = end - start
    states = [r for r in states if start <= r['receipt_s'] <= end]
    battery = [r for r in rows if r['topic'] == 'battery' and start <= r['receipt_s'] <= end and r['soc'] is not None]
    recovery = next(r for r in rows if r['topic'] == 'decision' and r['recovery_action'])
    maxd = max(r['distance_to_home'] for r in states)
    maxz = max(r['z'] for r in states)
    image = Image.new('RGB', (W, H), '#101923')
    d = ImageDraw.Draw(image)
    fontdir = Path('/usr/share/fonts/truetype/dejavu')

    def label(x, y, string, size=21, color='#e5edf5', bold=False):
        font = ImageFont.truetype(str(fontdir / ('DejaVuSans-Bold.ttf' if bold else 'DejaVuSans.ttf')), size)
        d.text((x, y), string, font=font, fill=color)

    def panel(x, y, w, h):
        d.rounded_rectangle((x, y, x + w, y + h), radius=13, fill='#192635', outline='#304355', width=2)

    label(26, 19, 'RISK-AWARE UAV  /  FLIGHT EVIDENCE', 31, bold=True)
    label(28, 62, 'PX4 SITL  ·  ROS 2 Jazzy  ·  Gazebo Harmonic', 20, '#a6bfd3')
    d.rounded_rectangle((1495, 25, 1890, 75), radius=10, fill='#502d2b')
    label(1511, 37, 'DIAGNOSTIC  /  RTH FAILED', 21, '#ffc9b8', True)
    panel(22, 104, 1152, 925)
    label(36, 112, 'ACTUAL GAZEBO VIEW  ·  38 s excerpt', 18, '#b8cedf', True)
    panel(1190, 104, 706, 925)
    label(1210, 116, 'RECORDED FLIGHT TELEMETRY', 23, bold=True)
    label(1210, 150, 'Whole-flight summary · not frame-synchronized', 17, '#a6bfd3')
    for i, (value, subtitle) in enumerate(((f'{maxd:.2f} m', 'maximum distance'), (f'{maxz:.2f} m', 'maximum altitude'), (f'{elapsed:.1f} s', 'armed interval'))):
        x = 1208 + i * 227
        d.rounded_rectangle((x, 188, x + 215, 260), radius=8, fill='#223449')
        label(x + 10, 196, value, 26, '#d7efff', True)
        label(x + 10, 231, subtitle, 15, '#a6bfd3')

    def chart(y, title, samples, field, lo, hi, color, suffix, scale=1):
        label(1210, y, title, 19, bold=True)
        x0, x1, y0, y1 = 1270, 1867, y + 34, y + 126
        for i in range(3):
            v = lo + (hi - lo) * i / 2
            py = y1 - (y1 - y0) * i / 2
            d.line((x0, py, x1, py), fill='#34495b', width=1)
            label(1210, py - 10, f'{v:g}{suffix}', 13, '#a6bfd3')
        def xy(row):
            return (x0 + (row['receipt_s'] - start) / elapsed * (x1 - x0), y1 - (row[field] * scale - lo) / (hi - lo) * (y1 - y0))
        pts = [(r, xy(r)) for r in samples if isinstance(r.get(field), (int, float)) and math.isfinite(r[field])]
        for (r, a), (s, b) in zip(pts, pts[1:]):
            if s['receipt_s'] - r['receipt_s'] <= 3:
                d.line((a, b), fill=color, width=3)
        if field == 'soc':
            for _, (x, py) in pts:
                d.ellipse((x - 2, py - 2, x + 2, py + 2), fill=color)
        rx = x0 + (recovery['receipt_s'] - start) / elapsed * (x1 - x0)
        d.line((rx, y0, rx, y1), fill='#f4a087', width=2)
        label(x0, y1 + 6, '0', 13, '#a6bfd3')
        label(x1 - 52, y1 + 6, f'{elapsed:.1f} s', 13, '#a6bfd3')

    chart(280, 'Distance from home', states, 'distance_to_home', 0, 250, '#58c5dd', 'm')
    chart(444, 'Altitude above origin', states, 'z', -1, 11, '#7fd5ba', 'm')
    chart(608, 'PX4 simulated battery indicator', battery, 'soc', 0, 100, '#eab879', '%', 100)
    label(1210, 775, f'Orange line: emergency-land decision at {recovery["receipt_s"] - start:.1f} s after arm', 16, '#ffc9b8')
    d.line((1210, 808, 1875, 808), fill='#34495b', width=2)
    label(1210, 823, 'OBSERVED RESULT', 18, '#a6bfd3', True)
    label(1210, 855, f'Disarmed {disarm["distance_to_home"]:.1f} m from home', 23, '#ffc9b8', True)
    label(1210, 892, 'Airborne SLAM: tracking lost; 41 cloud points max.', 17)
    label(1210, 920, 'No successful home return or physical-aircraft test.', 17)
    label(1210, 956, 'Source: Actions run 49354838521 / recorder time', 16, '#a6bfd3')
    label(1210, 982, 'No fabricated readings or map.', 16, '#a6bfd3')
    label(26, 1043, 'Simulation evidence  /  Original unedited desktop recording retained separately  /  Gazebo viewport cropped only', 17, '#a6bfd3')
    output.mkdir(parents=True, exist_ok=True)
    backdrop = output / 'px4_flight_dashboard_panel.png'
    image.save(backdrop)
    video = output / 'px4_flight_dashboard.mp4'
    subprocess.run(['ffmpeg', '-y', '-nostdin', '-v', 'error', '-ss', '32', '-i', str(source), '-loop', '1', '-framerate', '15', '-i', str(backdrop), '-filter_complex', '[0:v]crop=1140:960:0:70,scale=1036:872[scene];[1:v][scene]overlay=80:146:shortest=1[out]', '-map', '[out]', '-t', '38', '-an', '-c:v', 'libx264', '-preset', 'fast', '-crf', '20', '-threads', '2', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(video)], check=True)
    poster = output / 'px4_flight_dashboard.png'
    subprocess.run(['ffmpeg', '-y', '-nostdin', '-v', 'error', '-ss', '10', '-i', str(video), '-frames:v', '1', str(poster)], check=True)
    backdrop.unlink()
    manifest = {'source_run': 49354838521, 'source_artifact': 16794671127, 'source_sha256': SOURCE_HASH, 'telemetry_sha256': TELEMETRY_HASH, 'scope': 'Diagnostic simulated flight; failed RTH and airborne SLAM.', 'video_source_interval_s': [32, 70], 'telemetry_receipt_interval_s': [start, end], 'synchronized': False, 'viewport_crop': [1140, 960, 0, 70], 'files': {p.name: {'sha256': digest(p), 'bytes': p.stat().st_size} for p in (video, poster)}}
    (output / 'px4_flight_dashboard_manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('telemetry', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    render(args.source, args.telemetry, args.output)
