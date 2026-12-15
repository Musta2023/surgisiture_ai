from pathlib import Path
import argparse
import json
import sys
import cv2
import numpy as np
from PIL import Image
import torch
from model import NeedleThreadNet
from strand import consistent_components

ROOT = Path(__file__).resolve().parent

def resolve_metal_arcs(mask, frame):
    """Reconcile labels only on thin, connected, metal-colored elliptical arcs."""
    count, ids, stats, _ = cv2.connectedComponentsWithStats(np.uint8(mask != 0))
    result = mask.copy()
    for ident in range(1, count):
        x, y, width, height, area = stats[ident]
        if area < 100 or min(width, height) < 12:
            continue
        region = np.s_[y:y+height, x:x+width]
        part = ids[region] == ident
        labels = mask[region][part]
        if not np.any(labels == 2) or np.mean(labels == 1) < 0.60:
            continue
        # Protect purple suture dye, including at a contact with the metal.
        b, g, r = frame[region][part].astype(np.int16).T
        dye = (b-g > 8) & (r-g > 4)
        if dye.mean() > 0.035 or dye[labels == 2].mean() > 0.10:
            continue
        yy, xx = np.nonzero(part)
        points = np.column_stack((xx, yy)).astype(np.float32)
        center, diameters, angle = cv2.fitEllipse(points)
        if min(diameters) < 12 or max(diameters) > 3 * max(width, height):
            continue
        theta = np.deg2rad(angle)
        dx, dy = (points - center).T
        u = (dx*np.cos(theta) + dy*np.sin(theta)) / (diameters[0]/2)
        v = (-dx*np.sin(theta) + dy*np.cos(theta)) / (diameters[1]/2)
        radial_error = np.abs(np.hypot(u, v) - 1)
        angles = np.sort(np.arctan2(v,u))
        arc_span = 2*np.pi - np.diff(np.r_[angles,angles[0]+2*np.pi]).max()
        if 0.9 <= arc_span <= 4.8 and np.percentile(radial_error, 95) <= 0.065:
            result[region][part] = 1
    return result
def predict(forward, frame, config):
    h, w = frame.shape[:2]
    height, width = config["height"], config["width"]
    scale = min(width / w, height / h)
    rw, rh = max(1, round(w * scale)), max(1, round(h * scale))
    x, y = (width - rw) // 2, (height - rh) // 2
    image = Image.fromarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
    canvas = Image.new("RGB", (width, height))
    canvas.paste(image.resize((rw, rh), Image.Resampling.BILINEAR), (x, y))
    norm = config["normalization"]
    blob = np.asarray(canvas, dtype=np.float32) / 255
    blob = (blob - np.asarray(norm["mean"], np.float32)) / np.asarray(norm["std"], np.float32)
    logits = forward(np.ascontiguousarray(blob.transpose(2, 0, 1)[None]))[0, :, y:y+rh, x:x+rw]
    scores = cv2.resize(logits.transpose(1, 2, 0), (w, h), interpolation=cv2.INTER_LINEAR)
    return scores.argmax(axis=2)


class NeedleThreadPredictor:
    def __init__(self, device="cpu"):
        self.device = torch.device(device)
        self.config = json.loads((ROOT / "needle_thread.json").read_text())
        self.net = NeedleThreadNet()
        self.net.load_state_dict(torch.load(ROOT / "needle_thread.pt", map_location="cpu", weights_only=True))
        self.net.to(self.device).eval()

    @torch.inference_mode()
    def forward(self, blob):
        return self.net(torch.from_numpy(blob).to(self.device)).float().cpu().numpy()

    def mask(self, frame_bgr):
        portrait = frame_bgr.shape[0] > frame_bgr.shape[1]
        work = cv2.rotate(frame_bgr, cv2.ROTATE_90_CLOCKWISE) if portrait else frame_bgr
        labels = predict(self.forward, work, self.config).astype(np.uint8)
        labels = consistent_components(resolve_metal_arcs(labels, work), work)
        return cv2.rotate(labels, cv2.ROTATE_90_COUNTERCLOCKWISE) if portrait else labels

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("device", nargs="?", default="cpu", choices=["cpu","cuda"])
    parser.add_argument("--input", type=Path, default=ROOT/"example.jpg")
    parser.add_argument("--output", type=Path, default=Path("predictions"))
    args = parser.parse_args()
    files = ([args.input] if not args.input.is_dir() else sorted(
        p for p in args.input.iterdir() if p.suffix.lower() in {".jpg",".jpeg",".png",".bmp"}))
    if not files:
        parser.error("No input images found")
    args.output.mkdir(parents=True, exist_ok=True)
    model = NeedleThreadPredictor(args.device)
    for path in files:
        frame = cv2.imread(str(path))
        if frame is None:
            raise ValueError(f"Unreadable image: {path}")
        mask = model.mask(frame)
        overlay = frame.copy()
        for label, color in [(1,(255,255,0)),(2,(255,0,255))]:
            selected = mask == label
            overlay[selected] = 0.4*frame[selected] + 0.6*np.array(color)
        for suffix,image in [("mask.png",mask),("overlay.jpg",overlay)]:
            if not cv2.imwrite(str(args.output/f"{path.name}.{suffix}"), image):
                raise IOError(f"Could not write output for {path}")
        print(path.name, "needle", int((mask==1).sum()), "thread", int((mask==2).sum()))
