"""Candidate 4. Use a separate stream per camera. Input is 1280x720 BGR uint8."""
from pathlib import Path
import cv2
import numpy as np
if __package__:
    from .head import correct
else:
    from head import correct
if __package__:
    from .thread_fix import fix
else:
    from thread_fix import fix
if __package__:
    from .finish_b import finish
else:
    from finish_b import finish
if __package__:
    from .stabilize import Stabilizer
else:
    from stabilize import Stabilizer
if __package__:
    from .consensus import smooth
else:
    from consensus import smooth
if __package__:
    from .thread_overlay import ThreadOverlay
else:
    from thread_overlay import ThreadOverlay
ROOT=Path(__file__).resolve().parent

class Segmenter:
    def __init__(self, backend='pt', device='cpu', bf16=False):
        self.weights=np.load(ROOT/'weights.npy',allow_pickle=False)
        self.backend=backend
        if backend=='pt':
            import torch
            if __package__:
                from .model import NeedleThreadNet
            else:
                from model import NeedleThreadNet
            if __package__:
                from . import refiner
            else:
                import refiner
            self.device=torch.device(device)
            self.bf16=bf16
            if bf16 and self.device.type!='cuda':
                raise ValueError('bf16 replay mode requires CUDA')
            self.models=[NeedleThreadNet(),refiner.net()]
            for model,key in zip(self.models,['best','r600']):
                model.load_state_dict(torch.load(ROOT/(key+'.pt'),map_location='cpu',weights_only=True))
                model.eval().to(self.device)
        elif backend=='onnx':
            import onnxruntime as ort
            if bf16:raise ValueError('ONNX uses FP32')
            providers=['CPUExecutionProvider']
            if device=='cuda':
                if 'CUDAExecutionProvider' not in ort.get_available_providers():raise RuntimeError('Install onnxruntime-gpu for CUDA')
                providers.insert(0,'CUDAExecutionProvider')
            opts=ort.SessionOptions()
            opts.intra_op_num_threads=2
            self.models=[ort.InferenceSession(str(ROOT/(key+'.onnx')),opts,providers=providers) for key in ['best','r600']]
        else:raise ValueError(backend)

    def forward(self,index,x):
        model=self.models[index]
        if self.backend=='onnx':
            return model.run(None,{model.get_inputs()[0].name:x})[0]
        import torch
        if __package__:
            from . import refiner
        else:
            import refiner
        with torch.inference_mode():
            a=torch.from_numpy(x).to(self.device)
            if index==1:
                return refiner.refine(model,a).cpu().numpy()
            with torch.autocast('cuda',dtype=torch.bfloat16,enabled=self.bf16):
                return model(a).float().cpu().numpy()

    def predict(self,im):
        if im.shape!=(720,1280,3) or im.dtype!=np.uint8:raise ValueError('Expected 720x1280 BGR uint8')
        canvas=cv2.copyMakeBorder(im,8,8,0,0,cv2.BORDER_CONSTANT)
        rgb=canvas[:,:,::-1].astype(np.float32)/255
        x=(rgb-np.float32([.485,.456,.406]))/np.float32([.229,.224,.225])
        y=self.forward(0,np.ascontiguousarray(x.transpose(2,0,1)[None]))[0]
        n=y[1]>np.logaddexp(y[0],y[2])
        t=y.argmax(0)==2
        n,t=correct(canvas,n,t,self.weights)
        p=(np.uint8(n)+2*np.uint8(t))[8:-8]
        z=np.dstack([im,p==2]).transpose(2,0,1)[None].astype(np.float32)
        scores=self.forward(1,np.ascontiguousarray(z))[0,0]
        m=fix(p,scores,.02,.23,im)
        needle=np.uint8(p==1)
        assert np.array_equal(m==1,needle)
        return needle,finish(im,np.uint8(m==2),needle)

class Stream:
    """One-frame lookahead. push returns (frame_id, labels, overlay) or None."""
    def __init__(self,segmenter):
        self.segmenter=segmenter
        self.reset()

    def reset(self):
        self.tracker=Stabilizer()
        self.overlay=ThreadOverlay()
        self.prev=self.cur=None

    def push(self,frame_id,im):
        n,t=self.segmenter.predict(im)
        stable,_=self.tracker.step(im,t,n)
        g=im[:,:,1].copy()
        nxt=(None,stable,n,g,cv2.subtract(im[:,:,0],g))
        result=self._emit(nxt) if self.cur is not None else None
        self.prev=self.cur if self.cur is not None else nxt
        self.cur=nxt
        self.image=im.copy()
        self.frame_id=frame_id
        return result

    def _emit(self,nxt):
        a=smooth(self.prev,self.cur,nxt)
        labels,overlay=self.overlay.update(self.image,self.cur[2]+2*a)
        assert np.array_equal(labels==1,self.cur[2])
        return self.frame_id,labels,overlay

    def flush(self):
        result=self._emit(self.cur) if self.cur is not None else None
        self.reset()
        return result


if __package__:
    from .coordinates import Coordinates, annotate
else:
    from coordinates import Coordinates, annotate


class TrackedStream(Stream):
    '''Like Stream with an extra JSON-compatible record as the fourth return value.'''
    def reset(self):
        super().reset()
        self.coordinates=Coordinates()
        self.timestamp_ms=None

    def push(self,frame_id,im,timestamp_ms=None):
        # Parent emits the buffered frame before replacing self.image.
        result=super().push(frame_id,im)
        self.timestamp_ms=timestamp_ms
        return result

    def _emit(self,nxt):
        frame_id,labels,overlay=super()._emit(nxt)
        record=self.coordinates.update(frame_id,self.image,labels,self.timestamp_ms)
        return frame_id,labels,annotate(overlay,record),record


def main():
    import argparse
    import json
    import math
    p=argparse.ArgumentParser(description='Needle and thread overlay with synchronized 2D coordinates')
    p.add_argument('input')
    p.add_argument('output')
    p.add_argument('--json',type=Path,help='JSON array path. Defaults to the output stem with .json')
    p.add_argument('--backend',choices=['pt','onnx'],default='pt')
    p.add_argument('--device',choices=['cpu','cuda'],default='cpu')
    p.add_argument('--bf16',action='store_true')
    args=p.parse_args()
    target=Path(args.output)
    coords=args.json or target.with_suffix('.json')
    if target.resolve()==coords.resolve():
        raise ValueError('Use separate video and JSON paths')
    for path in (target,coords):
        if path.exists():raise FileExistsError(path)
        path.parent.mkdir(parents=True,exist_ok=True)
    if args.backend=='pt':
        import torch
        torch.set_num_threads(2)
    cv2.setNumThreads(2)
    stream=TrackedStream(Segmenter(args.backend,args.device,args.bf16))
    cap=cv2.VideoCapture(args.input)
    if not cap.isOpened():raise ValueError(args.input)
    fps=cap.get(cv2.CAP_PROP_FPS)
    if not math.isfinite(fps) or fps<=0:raise ValueError('Invalid video FPS')
    writer=cv2.VideoWriter(str(target),cv2.VideoWriter_fourcc(*'mp4v'),fps,(1280,720))
    if not writer.isOpened():raise ValueError(target)
    count=written=0
    try:
        with coords.open('x',encoding='utf-8') as f:
            f.write('[\n')
            def write_result(result):
                nonlocal written
                if result is None:return
                index,_,view,record=result
                if index!=written or index!=record['frame_id']:
                    raise RuntimeError('Frame synchronization error')
                row=json.dumps(record,allow_nan=False,separators=(',',':'))
                writer.write(view)
                f.write((',' if written else '')+row+'\n')
                written+=1
            while True:
                ok,frame=cap.read()
                if not ok:break
                if frame.shape[0]*16!=frame.shape[1]*9:raise ValueError('Use landscape 16:9')
                write_result(stream.push(count,cv2.resize(frame,(1280,720)),1000*count/fps))
                count+=1
            write_result(stream.flush())
            f.write(']\n')
    finally:
        writer.release()
        cap.release()
    if not count or written!=count:raise RuntimeError('Incomplete frame sequence')
    print('Rendered',written,'frames and records',coords)


if __name__=='__main__':
    main()
