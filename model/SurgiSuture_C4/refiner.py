import torch,cv2,numpy as np
import torch.nn as nn
import torch.nn.functional as F
def net():
 layers=[]
 for a,b,d in [(5,16,1),(16,16,1),(16,16,2),(16,16,4),(16,16,2),(16,8,1)]:
  layers.extend([nn.Conv2d(a,b,3,padding=d,dilation=d),nn.ReLU()])
 return nn.Sequential(*layers,nn.Conv2d(8,1,1))
def features(x):
 b,g,r,m=x.float().split(1,1)
 intensity=(b+g+r)/3
 contrast=intensity-F.avg_pool2d(intensity,11,1,5,count_include_pad=False)
 local=F.max_pool2d(m,17,1,8)
 return torch.cat([((b-g)/30).clamp(-2,2),((r-g)/30).clamp(-2,2),(contrast/40).clamp(-3,3),m,local],1)
def refine(net,x):
 f=features(x)
 return net(f).sigmoid()*f[:,4:5]
def batch(im,p):
 return torch.from_numpy(np.dstack([im,p==2])).permute(2,0,1)[None].float()

