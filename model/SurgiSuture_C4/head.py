import cv2,numpy as np
def features(im,n,t):
 b,g,r=im.astype(np.int16).transpose(2,0,1)
 blue=b-g
 dye=(blue>12)&(r-g>1)
 local=cv2.dilate(dye.astype('uint8'),np.ones((7,7),np.uint8))
 near=cv2.dilate(t.astype('uint8'),np.ones((25,25),np.uint8))
 count,ids,stats,_=cv2.connectedComponentsWithStats(n.astype('uint8'))
 for j in range(1,count):
  m=ids==j
  col=blue[m]
  contrast=blue-cv2.blur(blue.astype(np.float32),(23,23))
  strong=cv2.dilate(((contrast>20)&(blue>0)&(r-g>0)).astype('uint8'),np.ones((7,7),np.uint8))
  feat=[dye[m].mean(),local[m].mean(),near[m].mean(),(col>5).mean(),(col>20).mean(),np.clip(col.mean()/40,-1,1),min(1,m.sum()/1200),strong[m].mean(),min(1,10*near[m].mean())*strong[m].mean()]
  yield m,np.array(feat)
def correct(im,n,t,weights):
 n=n.copy();t=t.copy()
 for m,x in features(im,n,t):
  threshold=-.2 if x[7]>.55 and x[2]>.15 else 0.
  if m.sum()>=40 and x[2]>.05 and max(x[1],x[7])>=.35 and x@weights[:-1]+weights[-1]>threshold:
   if (cv2.dilate(m.astype('uint8'),np.ones((51,51),np.uint8)).astype(bool)&n&~m).any():continue
   t[m]=True;n[m]=False
 return n,t
