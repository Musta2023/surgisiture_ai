#!/usr/bin/env python3
"""Run the packaged C4 needle/thread pipeline on a camera attached to this Jetson."""
import argparse
import glob
import json
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import torch
from public_pipeline import PublicPipeline

PAGE = b'''<!doctype html><meta name="viewport" content="width=device-width,initial-scale=1"><title>SurgiSuture camera</title><style>body{font:16px system-ui;max-width:1000px;margin:2em auto;padding:0 1em;background:#10252f;color:#e8f5f5}img{width:100%;object-fit:contain;background:#061319}pre{white-space:pre-wrap}</style><h1>Jetson camera</h1><p>Wound edges, entry/exit points, needle and thread</p><img id="frame" alt="Waiting for the Jetson camera"><pre id="status">Waiting for a frame...</pre><script>async function poll(){try{let r=await fetch('/status',{cache:'no-store'});let d=await r.json();document.querySelector('#status').textContent=JSON.stringify(d,null,2);if(d.frame_id!==null)document.querySelector('#frame').src='/frame.jpg?t='+Date.now()}catch(e){document.querySelector('#status').textContent='Connection unavailable'}setTimeout(poll,700)}poll()</script>'''

class FrameState:
    def __init__(self):
        self.lock=threading.Lock(); self.image=None; self.record={'state':'starting','frame_id':None}
    def update(self, image, record):
        ok, jpeg=cv2.imencode('.jpg',image,[cv2.IMWRITE_JPEG_QUALITY,85])
        if not ok: raise RuntimeError('Could not encode preview')
        with self.lock: self.image=jpeg.tobytes(); self.record=record
    def clear(self, message):
        with self.lock: self.image=None; self.record={'state':message,'frame_id':None}

class PreviewHandler(BaseHTTPRequestHandler):
    state=None
    def do_GET(self):
        path=self.path.split('?',1)[0]
        with self.state.lock:
            if path=='/': code,kind,data=200,'text/html; charset=utf-8',PAGE
            elif path=='/status': code,kind,data=200,'application/json',json.dumps(self.state.record,allow_nan=False).encode()
            elif path=='/frame.jpg' and self.state.image is not None: code,kind,data=200,'image/jpeg',self.state.image
            else: code,kind,data=404,'text/plain',b'Not found'
        self.send_response(code); self.send_header('Content-Type',kind);self.send_header('Content-Length',str(len(data)));self.send_header('Cache-Control','no-store');self.end_headers()
        try: self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError): pass
    def log_message(self, *args): pass

def open_camera(selected):
    candidates=[selected] if selected else sorted(glob.glob('/dev/video[0-9]*'))
    if not candidates: raise RuntimeError('No camera found. Connect a USB camera; no /dev/video device is present.')
    for device in candidates:
        cap=cv2.VideoCapture(device,cv2.CAP_V4L2)
        if cap.isOpened():
            cap.set(cv2.CAP_PROP_FRAME_WIDTH,1280);cap.set(cv2.CAP_PROP_FRAME_HEIGHT,720)
            ok,frame=cap.read()
            if ok and frame is not None: return cap,device,frame
        cap.release()
    raise RuntimeError('No camera returned a frame. Checked: '+', '.join(candidates))

def main():
    p=argparse.ArgumentParser(description='Full SurgiSuture inference using the Jetson camera only')
    p.add_argument('--camera',help='camera device, e.g. /dev/video0; default: first working local camera')
    p.add_argument('--device',choices=['auto','cuda','cpu'],default='auto')
    p.add_argument('--fp32',action='store_true',help='use FP32 rather than CUDA bfloat16')
    p.add_argument('--port',type=int,default=8766,help='local preview port (default 8766)')
    p.add_argument('--display',action='store_true',help='also show an OpenCV window on the Jetson desktop')
    p.add_argument('--max-frames',type=int,default=0,help='stop after this many captured frames (0: continuous)')
    args=p.parse_args()
    if args.max_frames<0:p.error('--max-frames must be nonnegative')
    if args.display and not os.environ.get('DISPLAY') and not os.environ.get('WAYLAND_DISPLAY'):p.error('--display requires a graphical desktop')
    device='cuda' if args.device=='auto' and torch.cuda.is_available() else ('cpu' if args.device=='auto' else args.device)
    if device=='cuda' and not torch.cuda.is_available():p.error('CUDA is unavailable in this PyTorch installation')
    torch.set_num_threads(2);cv2.setNumThreads(2)
    cap,cam,first=open_camera(args.camera)
    server=None; state=FrameState()
    try:
        print('Camera:',cam,'input:',first.shape[1],'x',first.shape[0],flush=True)
        print('Loading model on',device,flush=True)
        bf16 = device == 'cuda' and not args.fp32 and torch.cuda.is_bf16_supported()
        print('Model precision:', 'bfloat16' if bf16 else 'float32', flush=True)
        pipeline=PublicPipeline(device,bf16=bf16)
        PreviewHandler.state=state
        server=ThreadingHTTPServer(('127.0.0.1',args.port),PreviewHandler)
        threading.Thread(target=server.serve_forever,daemon=True).start()
        print('Preview on Jetson: http://127.0.0.1:'+str(args.port),flush=True)
        fid=0;frame=first
        while True:
            if frame is None: break
            # Match the public phone pipeline's 512-pixel maximum input size.
            fh,fw=frame.shape[:2];scale=min(1.0,512/max(fh,fw))
            if scale<1:frame=cv2.resize(frame,(max(1,round(fw*scale)),max(1,round(fh*scale))),interpolation=cv2.INTER_AREA)
            start=time.perf_counter();overlay,record=pipeline.predict(frame)
            record['frame_id']=fid;record['timestamp_ms']=time.time_ns()/1_000_000
            record['state']='live';record['device']=device;record['camera']=cam;record['processing_ms']=round((time.perf_counter()-start)*1000,1)
            state.update(overlay,record)
            print('Frame',fid,'needle center',record['needle_center'],'needle pixels',record['needle_pixels'],'thread pixels',record['thread_pixels'],'wound pairs',len(record['pairs']),'processing_ms',record['processing_ms'],flush=True)
            if args.display:
                cv2.imshow('SurgiSuture Jetson',overlay)
                if cv2.waitKey(1)&255 in (27,ord('q')):break
            fid+=1
            if args.max_frames and fid>=args.max_frames:break
            ok,frame=cap.read()
            if not ok: raise RuntimeError('Camera disconnected or stopped delivering frames')

    finally:
        state.clear('stopped');cap.release()
        if server:server.shutdown();server.server_close()
        if args.display:cv2.destroyAllWindows()

if __name__=='__main__':
    try:main()
    except (RuntimeError,OSError,ValueError) as exc:print('Error:',exc,file=sys.stderr);sys.exit(1)
