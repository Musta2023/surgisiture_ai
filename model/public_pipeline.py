import sys, heapq, math
from pathlib import Path
import cv2
import numpy as np
import torch
from surgisuture_unet import UNet, CLASS_NAMES
from SurgiSuture_C4.inference import Segmenter as C4Segmenter
from SurgiSuture_C4 import refiner
sys.path.insert(0, str(Path(__file__).resolve().parent / "legacy_thread"))
from inference import NeedleThreadPredictor

def thinning_tables():
    # Zhang-Suen deletion tests indexed by the eight clockwise neighbors.
    bits = (np.arange(256)[:, None] >> np.arange(8)) & 1
    count = bits.sum(axis=1)
    transitions = ((bits == 0) & (np.roll(bits, -1, axis=1) == 1)).sum(axis=1)
    basic = (count >= 2) & (count <= 6) & (transitions == 1)
    n, e, s, w = bits[:, ::2].T
    return [basic & ((n*e*s + e*s*w) == 0), basic & ((n*e*w + n*s*w) == 0)]

_TABLES = thinning_tables()

_KERNEL = np.float32([[128, 1, 2], [64, 0, 4], [32, 16, 8]])

def centerline(region):
    skeleton = region.copy()
    while True:
        changed = False
        for table in _TABLES:
            indices = cv2.filter2D(skeleton, cv2.CV_16S, _KERNEL, borderType=cv2.BORDER_CONSTANT)
            remove = (skeleton != 0) & table[indices]
            if remove.any():
                skeleton[remove] = 0
                changed = True
        if not changed:
            break
    pixels = set(zip(*np.nonzero(skeleton)))
    if len(pixels) < 2:
        return None

    def farthest(start):
        distances = {start: 0}
        parents = {}
        queue = [(0, start)]
        while queue:
            distance, pixel = heapq.heappop(queue)
            if distance != distances[pixel]:
                continue
            y, x = pixel
            for dy, dx in ((0,1),(0,-1),(1,0),(-1,0),(1,1),(1,-1),(-1,1),(-1,-1)):
                other = (y+dy, x+dx)
                cost = distance + math.hypot(dx, dy)
                if other in pixels and cost < distances.get(other, math.inf):
                    distances[other] = cost
                    parents[other] = pixel
                    heapq.heappush(queue, (cost, other))
        return pixel, parents

    start, _ = farthest(min(pixels))
    end, parents = farthest(start)
    path = [end]
    while path[-1] != start:
        path.append(parents[path[-1]])
    xy = np.array(path, dtype=float)[:, ::-1]
    axis = np.argmax(np.abs(xy[-1] - xy[0]))
    return xy if xy[0, axis] <= xy[-1, axis] else xy[::-1]

def entry_exit_pairs(index_mask, min_distance=60):
    """Sample the main centerline by arc length and intersect its local normals with the rim."""
    if index_mask.ndim != 2 or not math.isfinite(min_distance) or min_distance <= 0:
        raise ValueError("Expected a class-index mask and positive finite spacing")
    rim = np.uint8(index_mask == 2)
    closed = cv2.morphologyEx(rim, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    contours, _ = cv2.findContours(closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return []
    contour = max(contours, key=cv2.contourArea)
    x, y, w, h = cv2.boundingRect(contour)
    region = np.zeros((h+2, w+2), np.uint8)
    cv2.drawContours(region, [contour], -1, 1, cv2.FILLED, offset=(1-x, 1-y))
    path = centerline(region)
    if path is None or len(path) < 2:
        return []
    arc = np.r_[0, np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
    window = min(12., arc[-1]/3)
    offsets = np.arange(0, math.hypot(w,h)+2, 0.5)

    def position(s):
        return np.array([np.interp(s, arc, values) for values in path.T])

    pairs = []
    count = int(arc[-1] // min_distance) + 1
    margin = (arc[-1] - (count-1)*min_distance)/2
    for station in margin + np.arange(count)*min_distance:
        center = position(station)
        tangent = position(station+window) - position(station-window)
        length = np.linalg.norm(tangent)
        if length < 1:
            continue
        normal = np.array([tangent[1], -tangent[0]])/length
        ends = []
        for sign in (1, -1):
            u, v = np.rint(center[:, None] + sign*normal[:, None]*offsets).astype(int)
            inside = region[v.clip(0,h+1), u.clip(0,w+1)]
            stop = np.flatnonzero(inside == 0)
            if not stop.size or stop[0] == 0:
                break
            px, py = u[:stop[0]]+x-1, v[:stop[0]]+y-1
            hits = np.flatnonzero(rim[py, px])
            if not hits.size:
                break
            ends.append([int(px[hits[-1]]), int(py[hits[-1]])])
        if len(ends) == 2 and ends[0] != ends[1]:
            pairs.append(dict(id=len(pairs)+1, entry_px=ends[0], exit_px=ends[1]))
    return pairs

def draw_pairs(image, pairs):
    """Draw in-place on either a BGR frame or its transparent BGRA overlay."""
    h, w = image.shape[:2]
    for pair in pairs:
        entry, exit_ = tuple(pair["entry_px"]), tuple(pair["exit_px"])
        cv2.line(image, entry, exit_, (255, 255, 255, 255), 1)
        for point, letter, color, dy in ((entry, "E", (0, 0, 255, 255), -7),
                                         (exit_, "X", (255, 0, 0, 255), 15)):
            cv2.circle(image, point, 4, color, -1)
            label = f"{letter}{pair['id']}"
            (width, height), baseline = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.42, 1)
            origin = (max(0, min(point[0] + 4, w - width - 1)),
                      max(height, min(point[1] + dy, h - baseline - 1)))
            cv2.putText(image, label, origin, cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 0, 0, 255), 3)
            cv2.putText(image, label, origin, cv2.FONT_HERSHEY_SIMPLEX, 0.42, color, 1)

def needle_center(mask):
    """Centroid of all pixels classified as needle, in the input image frame."""
    ys, xs = np.nonzero(mask == 1)
    if not len(xs):
        return None
    return {"x": int(round(float(xs.mean()))), "y": int(round(float(ys.mean())))}

def draw_needle_center(image, center):
    if center is None:
        return
    x, y = center["x"], center["y"]
    cv2.circle(image, (x, y), 6, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.circle(image, (x, y), 4, (0, 255, 255), -1, cv2.LINE_AA)
    label = f"N ({x}, {y})"
    height, width = image.shape[:2]
    text_width = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, .42, 1)[0][0]
    origin = (max(0, min(x + 8, width - text_width - 1)), max(12, min(y - 8, height - 2)))
    cv2.putText(image, label, origin, cv2.FONT_HERSHEY_SIMPLEX, .42, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(image, label, origin, cv2.FONT_HERSHEY_SIMPLEX, .42, (0, 255, 255), 1, cv2.LINE_AA)

class MemoryBoundedC4(C4Segmenter):
    def forward(self,index,x):
        if index != 1 or self.backend != "pt":
            return super().forward(index,x)
        # Refiner is fully convolutional. A 32-row halo covers its 20-pixel
        # receptive-field radius, preserving full-frame predictions while
        # keeping intermediate feature maps small on the 8 GB Jetson.
        h=x.shape[2];chunks=[];step=180;halo=32
        with torch.inference_mode():
            for y in range(0,h,step):
                end=min(h,y+step);top=max(0,y-halo);bottom=min(h,end+halo)
                tile=torch.from_numpy(np.ascontiguousarray(x[:,:,top:bottom,:])).to(self.device)
                scores=refiner.refine(self.models[1],tile)
                chunks.append(scores[:,:,y-top:end-top,:].cpu().numpy())
                del tile,scores
        return np.concatenate(chunks,axis=2)


class PublicPipeline:
    def __init__(self, device, bf16=False):
        self.device=torch.device(device);self.bf16=bf16
        state=torch.load('runs/exported/best.pt',map_location='cpu',weights_only=True)
        if state.get('smoke') or tuple(state.get('classes',())) not in (tuple(CLASS_NAMES),('background','inner rim','external rim')):
            raise ValueError('Invalid wound model checkpoint')
        self.wound=UNet();self.wound.load_state_dict(state['model'],strict=True);self.wound.to(self.device).eval()
        self.needle=MemoryBoundedC4('pt',device,bf16=bf16)
        self.thread=NeedleThreadPredictor(device)

    @torch.inference_mode()
    def predict(self,frame):
        if frame is None or frame.dtype!=np.uint8 or frame.ndim!=3 or frame.shape[2]!=3:raise ValueError('Invalid camera image')
        h,w=frame.shape[:2]
        if h*w>1920*1080:raise ValueError('Camera frame exceeds 1920 x 1080')
        scale=512/max(h,w);nh,nw=max(1,round(h*scale)),max(1,round(w*scale))
        small=cv2.resize(frame,(nw,nh),interpolation=cv2.INTER_AREA if scale<1 else cv2.INTER_LINEAR)
        top,left=(512-nh)//2,(512-nw)//2
        padded=cv2.copyMakeBorder(small,top,512-nh-top,left,512-nw-left,cv2.BORDER_REPLICATE)
        x=torch.from_numpy(cv2.cvtColor(padded,cv2.COLOR_BGR2RGB)).permute(2,0,1)[None].to(self.device,torch.float32).div_(255)
        index=self.wound(x).argmax(1)[0].byte().cpu().numpy()[top:top+nh,left:left+nw]
        index=cv2.resize(index,(w,h),interpolation=cv2.INTER_NEAREST)
        color=np.array([[0,0,0],[0,32,255],[50,255,0]],np.uint8)[index]
        overlay=np.where(index[...,None]!=0,cv2.addWeighted(frame,.35,color,.65,0),frame)
        c4_scale=min(1280/w,720/h);c4_w,c4_h=max(1,min(1280,round(w*c4_scale))),max(1,min(720,round(h*c4_scale)))
        c4_left,c4_top=(1280-c4_w)//2,(720-c4_h)//2
        c4_image=cv2.resize(frame,(c4_w,c4_h),interpolation=cv2.INTER_AREA if c4_scale<1 else cv2.INTER_LINEAR)
        c4_input=np.zeros((720,1280,3),dtype=np.uint8);c4_input[c4_top:c4_top+c4_h,c4_left:c4_left+c4_w]=c4_image
        if self.device.type=='cuda':torch.cuda.empty_cache()
        c4_needle,_=self.needle.predict(c4_input)
        needle=cv2.resize(c4_needle[c4_top:c4_top+c4_h,c4_left:c4_left+c4_w],(w,h),interpolation=cv2.INTER_NEAREST)
        # The Orin shares 8 GB with the CPU. Releasing unused CUDA cache between models reduces peak memory.
        if self.device.type=='cuda':torch.cuda.empty_cache()
        with torch.autocast('cuda',dtype=torch.bfloat16,enabled=self.bf16):
            legacy=self.thread.mask(frame)
        if self.device.type=='cuda':torch.cuda.empty_cache()
        if legacy.shape!=(h,w):raise ValueError('Thread mask size mismatch')
        thread=legacy==2; tools=np.zeros((h,w),dtype=np.uint8);tools[thread]=2;tools[needle==1]=1
        for label,bgr in ((1,(255,255,0)),(2,(255,0,255))):
            selected=tools==label
            if selected.any():overlay[selected]=(0.4*overlay[selected]+0.6*np.array(bgr,dtype=np.float32)).astype(np.uint8)
        pairs=entry_exit_pairs(index,60);draw_pairs(overlay,pairs);center=needle_center(tools);draw_needle_center(overlay,center)
        record={'width':w,'height':h,'unit':'px','origin':'top_left','pairs':pairs,'needle_center':center,'needle_pixels':int((tools==1).sum()),'thread_pixels':int(thread.sum())}
        return overlay,record
