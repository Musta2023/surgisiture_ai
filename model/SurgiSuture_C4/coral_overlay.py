"""Display-only BGR overlay, needle class 1 and thread class 2."""
import cv2
import numpy as np

def paint(frame,needle,thread):
    result=frame.copy()
    for mask,color,opacity in [(thread,(65,85,235),.82),(needle,(171,157,16),.77)]:
        pts=cv2.findNonZero(mask)
        if pts is None:continue
        xy=pts.reshape(-1,2)
        x,y=xy[:,0],xy[:,1]
        result[y,x]=frame[y,x]*(1-opacity)+np.array(color,np.float32)*opacity
    return result


