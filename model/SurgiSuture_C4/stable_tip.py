import numpy as np,cv2
if __package__:
    from .needle_xy import locate
else:
    from needle_xy import locate
def evidence(im,mask,pt):
    # Estimate local strand width and cross-section intensity in the unpainted image.
    x,y=pt
    if x<32 or y<32 or x+32>=im.shape[1] or y+32>=im.shape[0]:return None
    a=mask[y-32:y+33,x-32:x+33].astype(np.uint8)
    gray=cv2.cvtColor(im[y-32:y+33,x-32:x+33],cv2.COLOR_BGR2GRAY)
    yy,xx=np.nonzero(a)
    r=np.hypot(xx-32,yy-32)
    inner=(r>=4)&(r<=15)
    if inner.sum()<12:return None
    contrast=cv2.absdiff(gray,cv2.GaussianBlur(gray,(11,11),3))
    core=contrast[yy[inner],xx[inner]]
    col=im[y-32:y+33,x-32:x+33][yy[inner],xx[inner]].astype(float)
    spread=col.max(1)-col.min(1)
    return np.array([(spread<18).sum()/11,(spread<30).sum()/11,(col.mean(1)<125).sum()/11,inner.sum()/11, (r<6).sum()/6, (core>12).sum()/11,core.mean()/10, (core>25).sum()/11])

def features(im,m,p):
    a,b=[evidence(im,m,t) for t in p[1:]]
    if a is None or b is None:return None
    return (b-a)/(b+a+.15)

class Tracker:
    def __init__(self,weights):
        self.w=np.array(weights)
        self.reset()
    def reset(self):
        self.last=None;self.smooth=None;self.votes=[];self.side=0;self.age=0
    def update(self,im,mask):
        thin,status,p=locate(mask)
        if p is None:
            self.reset()
            return thin,status,None,None,0.,None
        p=p.astype(float)
        if self.last is not None:
            def cost(x):return np.linalg.norm(x-self.last[1:],axis=1).sum()
            if cost(p[1:])>cost(p[:0:-1]):p=p[[0,2,1]]
            if np.linalg.norm(p-self.last,axis=1).max()>26:self.reset()
        if self.last is None:self.smooth=p.copy()
        delta=p-self.smooth
        gain=np.clip(.18+np.linalg.norm(delta,axis=1)*.063,.18,.96)
        self.smooth+=gain[:,None]*delta
        self.last=p.copy();self.age+=1
        f=features(im,mask,p.astype(int))
        chord=np.linalg.norm(p[1]-p[2])
        sag=np.linalg.norm(p[0]-(p[1]+p[2])/2)
        if f is None or chord<65 or sag<.13*chord or sag>.9*chord:
            self.votes=[];self.side=0
        else:
            self.votes=(self.votes+[float(f@self.w)])[-9:]
        score=float(np.mean(self.votes)) if self.votes else 0.
        if len(self.votes)>=4 and abs(score)>.48 and np.mean(np.sign(self.votes)==np.sign(score))>=.75:
            self.side=1 if score>0 else 2
        elif abs(score)<.24 or (self.side and (self.side==1)!=(score>0)):self.side=0
        return thin,status,self.smooth.copy(),self.side,score,p
WEIGHTS=[1.0042680675234947,0.7116012187199957,1.1357010809561052,-0.011705523491896965,0.133075804760912,0.4101136594685652,0.324141084700993,0.05368284630213201]

