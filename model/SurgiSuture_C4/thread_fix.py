import cv2,numpy as np
def fix(p,s,low=.025,high=.23,im=None):
 thread=np.uint8(p==2)
 core=cv2.erode(thread,cv2.getStructuringElement(cv2.MORPH_CROSS,(3,3)),borderValue=0)
 removable=(core==0)&(cv2.dilate(core,np.ones((3,3),np.uint8))>0)
 strong=cv2.dilate(np.uint8(s>.45),np.ones((5,5),np.uint8))
 trim=removable&(s<low)&(strong>0)
 m=((thread>0)&~trim)|(s>high)
 closed=cv2.morphologyEx(m.astype('uint8'),cv2.MORPH_CLOSE,cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(3,3)))
 m|=(closed>0)&((s>.1)|(thread>0))
 if im is not None:
  # Reconnect short gaps only along visible purple/dark filaments near detections.
  b,g,r=cv2.split(im)
  cue=(cv2.subtract(b,g)>9)&(cv2.subtract(cv2.blur(g,(13,13)),g)>7)
  near=cv2.dilate(thread,cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(33,33)))
  eligible=np.uint8(cue&(near>0)&(p!=1))
  linked=np.uint8(m)
  for _ in range(7):
   linked|=cv2.dilate(linked,np.ones((5,5),np.uint8))&eligible
  m|=linked>0
 out=np.where(p==1,1,2*m).astype('uint8')
 return out

