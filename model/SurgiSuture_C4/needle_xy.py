"""Candidate4 output adapter. Input 720p class map, coordinates in image pixels."""
import cv2
import numpy as np
from collections import deque

def lut(second):
    table=np.zeros(256,np.uint8)
    for k in range(256):
        b=[(k>>i)&1 for i in range(8)]
        n,e,s,w=b[::2]
        block=(n*e*w+s*w*n) if second else (n*e*s+e*s*w)
        changes=sum(b[i]>b[i-1] for i in range(8))
        table[k]=2<=sum(b)<=6 and changes==1 and not block
    return table

TABLES=[lut(False),lut(True)]
K=np.array([[128,1,2],[64,0,4],[32,16,8]],np.float32)
def centerline(mask):
    sk=mask.copy()
    while True:
        old=cv2.countNonZero(sk)
        for table in TABLES:
            code=cv2.filter2D(sk,-1,K,borderType=cv2.BORDER_CONSTANT)
            sk[cv2.LUT(code,table)>0]=0
        if cv2.countNonZero(sk)==old:break
    width=sk.shape[1]
    pixels=set(np.flatnonzero(sk).tolist())
    if len(pixels)<20:return None
    offsets=(-1,1,-width,width,-width-1,-width+1,width-1,width+1)
    def walk(start):
        q=deque([start]);prev={start:None}
        while q:
            u=q.popleft()
            for off in offsets:
                v=u+off
                if v in pixels and v not in prev:
                    prev[v]=u;q.append(v)
        return u,prev
    u,prev=walk(walk(min(pixels))[0])
    path=[]
    while u is not None:
        path.append((u%width,u//width));u=prev[u]
    if len(path)<28 or len(path)<.78*len(pixels):return None
    return np.array(path)

def locate(labels):
    """Returns thin binary mask, status, and [midpoint, endpoint A, endpoint B] or None."""
    raw=(labels==1).astype(np.uint8)
    out=np.zeros_like(raw)
    pts=cv2.findNonZero(raw)
    if pts is None:return out,'empty',None
    x,y,w,h=cv2.boundingRect(pts)
    _,ids,stats,_=cv2.connectedComponentsWithStats(raw[y:y+h,x:x+w])
    order=1+np.argsort(-stats[1:,4])
    for idx in order:
        u,v,a,b,area=stats[idx]
        m=np.pad((ids[v:v+b,u:u+a]==idx).astype(np.uint8),2)
        dist=cv2.distanceTransform(m,cv2.DIST_L2,5)
        # Remove a single boundary layer only around thick sections.
        thick=cv2.dilate((dist>=3.5).astype(np.uint8),cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(9,9)))
        thin=m.copy()
        thin[(dist<=1.01)&(thick>0)]=0
        if cv2.connectedComponents(thin)[0]!=2:thin=m
        out[y+v:y+v+b,x+u:x+u+a]|=thin[2:-2,2:-2]
    idx=order[0]
    u,v,a,b,area=stats[idx]
    if area<120 or max(a,b)<38 or area>5500:return out,'uncertain',None
    if len(order)>1 and stats[order[1],4]>.35*area:return out,'ambiguous',None
    path=centerline(np.pad((ids[v:v+b,u:u+a]==idx).astype(np.uint8),2))
    if path is None:return out,'uncertain',None
    path+=np.array([x+u-2,y+v-2])
    if tuple(path[0])>tuple(path[-1]):path=path[::-1]
    length=np.r_[0,np.cumsum(np.linalg.norm(np.diff(path,axis=0),axis=1))]
    points=path[[np.argmin(abs(length-length[-1]/2)),0,-1]]
    if not out[points[:,1],points[:,0]].all():return out,'uncertain',None
    return out,'candidate',points

