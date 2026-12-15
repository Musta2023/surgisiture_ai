import cv2
import numpy as np

def _bridge_metal_highlights(mask, bgr):
    """Join separated needle predictions only along a continuous, bright image ridge."""
    scale = max(mask.shape) / 1440
    max_gap = max(5, round(60 * scale))
    contours, _ = cv2.findContours(np.uint8(mask == 1), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    traces = []
    for contour in contours:
        x, y, w, h = cv2.boundingRect(contour)
        if max(w, h) >= 24 * scale and cv2.contourArea(contour) >= 40 * scale**2:
            traces.append((contour[:, 0], x, y, w, h))
    radius = max(2, round(7 * scale))
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2*radius+1, 2*radius+1))
    for index, (a, x, y, w, h) in enumerate(traces):
        for b, u, v, bw, bh in traces[:index]:
            if max(u-x-w, x-u-bw, v-y-h, y-v-bh) > max_gap:
                continue
            distances, neighbors = cv2.batchDistance(a.astype(np.float32), b.astype(np.float32),
                                                      cv2.CV_32F, normType=cv2.NORM_L2, K=1)
            k = int(distances.argmin())
            if not 3*scale < distances[k, 0] <= max_gap:
                continue
            ends = np.array([a[k], b[neighbors[k, 0]]])
            pad = 3*radius
            left, top = np.maximum(0, ends.min(axis=0)-pad)
            right, bottom = np.minimum(mask.shape[::-1], ends.max(axis=0)+pad+1)
            roi = mask[top:bottom, left:right]
            green = bgr[top:bottom, left:right, 1]
            highlight = cv2.morphologyEx(green, cv2.MORPH_TOPHAT, kernel)
            corridor = np.zeros(roi.shape, dtype=np.uint8)
            start, end = ends - [left, top]
            cv2.line(corridor, tuple(start), tuple(end), 1, 2*radius+1)
            _, ids = cv2.connectedComponents(np.uint8((highlight >= 15) & (roi != 2) & (corridor != 0)))
            touched = []
            for px, py in (start, end):
                yy, xx = np.ogrid[:roi.shape[0], :roi.shape[1]]
                touched.append(np.unique(ids[((xx-px)**2+(yy-py)**2 <= radius**2) & (roi == 1)]))
            for ridge in np.intersect1d(*touched):
                if ridge:
                    roi[(ids == ridge) & (roi == 0)] = 1


def _recover_dyed_strand(mask, bgr):
    """Compare narrow cyan segments to the dyed core of adjoining thread."""
    if not np.any(mask == 2):
        return
    count, ids, stats, _ = cv2.connectedComponentsWithStats(np.uint8(mask == 1))
    reach = max(5, round(max(mask.shape) / 60))
    window = 2 * max(3, reach // 2) + 1
    for ident in range(1, count):
        x, y, w, h, area = stats[ident]
        if area < 4:
            continue
        box = np.s_[max(0,y-reach):y+h+reach, max(0,x-reach):x+w+reach]
        roi = mask[box]
        nearby = roi == 2
        if nearby.sum() < 12:
            continue
        part = ids[box] == ident
        color = cv2.cvtColor(np.ascontiguousarray(bgr[box], dtype=np.float32)/255, cv2.COLOR_BGR2LAB)
        thread = color[nearby]
        # On thin strands the mask includes some warm pad. Compare the bluer
        # core of the strand and require dyed pixels along the candidate itself.
        ref = np.median(thread[thread[:,2] <= np.median(thread[:,2])], axis=0)
        if ref[2] > -5:
            continue
        dyed = (color[:,:,2] <= min(-3.,ref[2]+7)) & (abs(color[:,:,1]-ref[1]) <= 12)
        support = cv2.boxFilter(np.float32(part & dyed), -1, (window,window), normalize=False)
        size = cv2.boxFilter(np.float32(part), -1, (window,window), normalize=False)
        roi[part & (support >= .16 * size) & (support >= 2)] = 2


def consistent_components(mask,bgr=None):
    """Resolve mixed trace labels and reconnect short, image-supported breaks in metal."""
    fg=np.ascontiguousarray(mask!=0,dtype=np.uint8)
    radius=max(1,round(max(mask.shape)/720))
    kernel=cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(radius*2+1,radius*2+1))
    joined=cv2.morphologyEx(fg,cv2.MORPH_CLOSE,kernel)
    n,components=cv2.connectedComponents(joined,connectivity=8)
    needle=np.bincount(components[mask==1],minlength=n)
    thread=np.bincount(components[mask==2],minlength=n)
    area=needle+thread
    # Votes use only originally predicted pixels. Closing only establishes adjacency.
    labels=np.zeros(n,np.uint8)
    labels[(area>0)&(needle>=.70*area)]=1
    labels[(area>0)&(thread>=.70*area)]=2
    labels[0]=0
    result=mask.copy()
    if bgr is not None:
        # A crossing can connect two different materials. Preserve the original
        # labels if their colours differ within that same connected component.
        # Specks on a predominantly metal prediction take its class. A trace
        # with substantial evidence for both materials keeps the colour check.
        candidates=np.flatnonzero((needle>0)&(thread>0)&((labels==1)|(thread>needle))&~((labels==1)&(needle>=.90*area)))
        if len(candidates):
            y,x=np.nonzero(fg)
            ids=components[y,x]; cls=mask[y,x]
            colors=cv2.cvtColor(np.ascontiguousarray(bgr[y,x].reshape(-1,1,3),dtype=np.float32)/255,
                                cv2.COLOR_BGR2LAB).reshape(-1,3)
            fragments=None
            for ident in candidates:
                medians=[np.median(colors[(ids==ident)&(cls==c)],axis=0) for c in (1,2)]
                if thread[ident]>needle[ident]:
                    labels[ident]=0
                    # The strand can pass from shadow into light. Compare chroma
                    # independently of brightness. At a crossing, keep each
                    # needle-coloured fragment that differs from the thread.
                    ref=medians[1][1:]
                    if np.linalg.norm(ref)<8:
                        continue
                    if fragments is None:
                        _,fragments=cv2.connectedComponents(np.uint8(mask==1),connectivity=8)
                    indices=np.flatnonzero((ids==ident)&(cls==1))
                    part_ids=fragments[y[indices],x[indices]]
                    for part in np.unique(part_ids):
                        ii=indices[part_ids==part]
                        chroma=np.median(colors[ii,1:],axis=0)
                        if np.linalg.norm(chroma-ref)<=8:
                            result[y[ii],x[ii]]=2
                    # A highlight on a dyed strand can lose its chroma. Absorb
                    # residual specks only on strongly thread-dominant traces.
                    remaining=indices[result[y[indices],x[indices]]==1]
                    close_material_match=np.linalg.norm(medians[0]-medians[1])<=5
                    speck_fraction=.06 if close_material_match else .03
                    if (thread[ident]>=.70*area[ident] and len(remaining)<=speck_fraction*area[ident]
                            and np.linalg.norm(medians[0][1:]-ref)<=8):
                        result[y[remaining],x[remaining]]=2
                    continue
                if np.linalg.norm(medians[0]-medians[1])>6:
                    labels[ident]=0
    y,x=np.nonzero(fg)
    decision=labels[components[y,x]]
    decided=decision!=0
    result[y[decided],x[decided]]=decision[decided]
    if bgr is not None:
        _recover_dyed_strand(result,bgr)
        _bridge_metal_highlights(result,bgr)
    return result

