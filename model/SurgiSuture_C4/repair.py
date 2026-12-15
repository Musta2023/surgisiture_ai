"""Thread-only, causal postprocessing for BGR 1280x720 silicone-pad footage."""
import cv2
import numpy as np

def repair(im,n,t,previous=None):
    if not cv2.countNonZero(t):
        return t.copy()
    count,labels=cv2.connectedComponents(t)
    if count<=2:return t.copy()
    # Restrict the search to observed thread ends. Reject the needle at every stage.
    nearby=cv2.dilate(t,np.ones((35,35),np.uint8))
    b,g,r=cv2.split(im)
    dye=cv2.subtract(b,g)
    local=cv2.subtract(cv2.blur(g,(21,21)),g)
    chroma=cv2.subtract(dye,cv2.blur(dye,(29,29)))
    strong=(dye>=9)&((local>=4)|(chroma>=5))
    weak=(dye>=4)&(local>=9)&(chroma>=2)
    if previous is not None:
        weak |= (dye>=7)&(cv2.dilate(previous,np.ones((7,7),np.uint8))!=0)&(local>=3)
    support=np.uint8(strong|weak)&nearby
    support=cv2.morphologyEx(support,cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))
    support[n!=0]=0
    # Only bridge pixels reached by two separate original fragments.
    # Propagate the lowest and highest fragment ID through visible dye.
    added=np.zeros_like(t)
    kernel=np.ones((3,3),np.uint8)
    free=support & (1-t)
    if not cv2.countNonZero(free):return t.copy()
    hi=labels.astype(np.uint16)
    lo=np.where(t, count-labels,0).astype(np.uint16)
    window=np.ones((17,17),np.uint8)
    possible=np.uint8((cv2.dilate(hi,window)+cv2.dilate(lo,window))>count)&free
    for contour in cv2.findContours(possible,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[0]:
        x,y,w,h=cv2.boundingRect(contour)
        box=np.s_[max(0,y-9):y+h+9,max(0,x-9):x+w+9]
        a,b=hi[box],lo[box]
        gate=free[box]
        for _ in range(8):
            a=cv2.max(a,cv2.dilate(a,kernel)*gate)
            b=cv2.max(b,cv2.dilate(b,kernel)*gate)
        joins=np.uint8((a+b)>count)&gate
        if cv2.countNonZero(joins):
            for _ in range(7):
                joins=cv2.dilate(joins,kernel)&gate
            added[box]|=joins
    return t|added
