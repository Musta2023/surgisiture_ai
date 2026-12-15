import numpy as np, cv2
class Stabilizer:
    def __init__(self):
        self.prev=None
        self.dis=cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_FAST)
        self.grid=np.stack(np.meshgrid(np.arange(1280),np.arange(720)),axis=-1).astype('float32')
    def step(self,im,base,n):
        small=cv2.resize(im,(640,360),interpolation=cv2.INTER_AREA)
        gray=cv2.cvtColor(small,cv2.COLOR_BGR2GRAY)
        out=base.copy()
        motion=0.
        if self.prev is not None and cv2.countNonZero(base):
            old,oldmask,oldbase=self.prev
            flow=self.dis.calc(gray,old,None)
            motion=float(np.percentile(np.linalg.norm(flow[::6,::6],axis=2),90))*2
            mapped=cv2.remap(old,self.grid[::2,::2]*.5+flow,None,cv2.INTER_LINEAR)
            error=cv2.absdiff(gray,mapped)
            reliable=(error<21)&(np.abs(flow).max(2)<20)
            if reliable.mean()>.65:
                coords=self.grid+cv2.resize(flow,(1280,720))*2
                def warp(x):return cv2.remap(x,coords,None,cv2.INTER_LINEAR)
                prev=warp(oldmask*255)
                hist=warp(oldbase*255)
                ok=cv2.resize(np.uint8(reliable),(1280,720),interpolation=0)>0
                b,g,r=cv2.split(im)
                dye=cv2.subtract(b,g)
                ridge=cv2.subtract(dye,cv2.blur(dye,(21,21)))
                visible=(dye>8)&((ridge>4)|(cv2.subtract(cv2.blur(g,(15,15)),g)>6))
                near=cv2.dilate(base,np.ones((3,3),np.uint8),iterations=8)>0
                # Limit persistence to one missing observation, with visible support.
                add=(prev>105)&(hist>90)&visible&ok&near&(n==0)
                candidate=np.uint8(add)|(base>0).astype('uint8')
                # Require physical contact with current thread.
                grow=base.copy()
                for _ in range(5):
                    grow|=cv2.dilate(grow,np.ones((3,3),np.uint8),iterations=2)&candidate
                # Suppress weak isolated detections that appear for one frame.
                count,ids,stats,_=cv2.connectedComponentsWithStats(grow)
                support=np.bincount(ids[(prev>64)|visible|~ok],minlength=count)
                keep=np.uint8((stats[:,4]>=160)|(support>=stats[:,4]*.16))
                keep[0]=0
                out=keep[ids]
        out[n>0]=0
        self.prev=gray,out.copy(),base.copy()
        return out,motion
