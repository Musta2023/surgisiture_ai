import numpy as np,cv2
def finish(im,thread,needle):
    # Bridge only where the original pixels support a coloured strand.
    b,g,r=cv2.split(im)
    purple=cv2.subtract(b,g)
    contrast=cv2.subtract(cv2.blur(g,(17,17)),g)
    valid=np.uint8((purple>=11)&(contrast>=5)&(needle==0))
    m=thread.copy()
    for _ in range(4):
        m|=cv2.dilate(m,np.ones((3,3),np.uint8),iterations=4)&valid
    # Follow a continuous dye path beyond the short gap window.
    excess=cv2.subtract(purple,cv2.blur(purple,(27,27)))
    ridge=np.uint8((purple>=10)&(excess>=7)&(needle==0))
    ridge=cv2.morphologyEx(ridge,cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))
    cnt,ids,st,_=cv2.connectedComponentsWithStats(ridge)
    hits=np.bincount(ids[m>0],minlength=cnt)
    use=np.uint8((hits>15)&(hits>.12*st[:,4])&(st[:,4]<55000))
    use[0]=0
    m|=use[ids] & np.uint8(needle==0)
    # Keep observed paths when they touch the refined mask, avoid speckles.
    n,labels,stats,_=cv2.connectedComponentsWithStats(m)
    ok=np.uint8(stats[:,4]>=48);ok[0]=0
    m=ok[labels]
    m|=cv2.morphologyEx(m,cv2.MORPH_CLOSE,cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(5,5)))&valid
    # Remove boundary pixels only in areas wide enough to have a solid core.
    dist=cv2.distanceTransform(m,cv2.DIST_L2,5)
    wide=cv2.dilate(np.uint8(dist>=4.2),cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(11,11)))
    trim=(wide>0)&(dist<=1.01)
    m[trim]=0
    m[needle>0]=0
    return m
