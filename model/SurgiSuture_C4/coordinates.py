"""Coordinate output in the original 1280 x 720 processing plane."""
import cv2
import numpy as np
if __package__:
    from .stable_tip import Tracker, WEIGHTS
else:
    from stable_tip import Tracker, WEIGHTS

def xy(p):
    return dict(x=round(float(p[0]),2),y=round(float(p[1]),2))

def points(p):
    if p is None:
        return None
    return dict(midpoint=xy(p[0]),endpoint_a=xy(p[1]),endpoint_b=xy(p[2]))

class Coordinates:
    def __init__(self):
        self.tracker=Tracker(WEIGHTS)

    def update(self,frame_id,bgr,labels,timestamp_ms=None):
        # Isolate class 1. The class 2 thread must never enter tip evidence.
        if bgr.shape!=(720,1280,3) or labels.shape!=(720,1280):
            raise ValueError("Expected 1280x720 BGR and corresponding labels")
        needle=np.uint8(labels==1)
        _,status,p,side,score,raw=self.tracker.update(bgr,needle)
        tip=xy(p[side]) if side else None
        return dict(frame_id=int(frame_id) if isinstance(frame_id,np.integer) else frame_id,
                    timestamp_ms=None if timestamp_ms is None else round(float(timestamp_ms),3),
                    width=1280,height=720,unit="px",origin="top_left",
                    status=status,track_age_frames=self.tracker.age,
                    smoothed=points(p),raw=points(raw),
                    tip_status="estimated" if side else ("uncertain" if p is not None else "unavailable"),
                    tip=tip,tip_endpoint=("a" if side==1 else "b") if side else None,
                    tip_evidence=round(float(score),5) if self.tracker.votes else None)

def annotate(overlay,record):
    """Paint on the display buffer only."""
    p=record["smoothed"]
    tip=record["tip"]
    gold=(80,202,251)
    green=(116,226,120)
    white=(243,243,242)
    ink=(39,32,24)
    def dot(q,color,r):
        pt=round(q["x"]),round(q["y"])
        cv2.circle(overlay,pt,r+2,ink,-1,cv2.LINE_AA)
        cv2.circle(overlay,pt,r,color,-1,cv2.LINE_AA)
    def fmt(q):
        return f'{q["x"]:.0f}, {q["y"]:.0f} px'
    left=fmt(p["midpoint"]) if p else record["status"].upper()
    right=fmt(tip) if tip else record["tip_status"].upper()
    if p:
        for key in ["endpoint_a","endpoint_b"]:
            dot(p[key],white,3)
        dot(p["midpoint"],gold,5)
        if tip:dot(tip,green,6)
    roi=overlay[12:59,14:590]
    cv2.addWeighted(roi,.1,np.full_like(roi,ink),.9,0,dst=roi)
    for x,title,value,color in [(30,"MID",left,gold),(290,"TIP EST.",right,green if tip else white)]:
        cv2.putText(overlay,title,(x,42),0,.54,color,1,cv2.LINE_AA)
        cv2.putText(overlay,value,(x+(86 if x==290 else 53),42),0,.57,white,1,cv2.LINE_AA)
    return overlay
