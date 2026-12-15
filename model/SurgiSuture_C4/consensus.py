import cv2,numpy as np
def smooth(prev,cur,nxt):
 b,m,n,g,dye=cur
 # Apply consensus only at locations with low photometric change.
 static=(cv2.absdiff(prev[3],g)<18)&(cv2.absdiff(nxt[3],g)<18)
 stable=(prev[1]==nxt[1])&static
 add=stable&(prev[1]>0)&(dye>7)&(cv2.dilate(m,np.ones((9,9),np.uint8))>0)
 drop=stable&(prev[1]==0)&(dye<12)&(cv2.erode(m,np.ones((3,3),np.uint8))==0)
 a=m.copy();a[drop]=0;a[add]=1;a[n>0]=0
 return a
