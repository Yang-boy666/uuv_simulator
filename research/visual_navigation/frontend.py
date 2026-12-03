"""Stereo-consistent enhancement with image-only quality selection (no truth)."""
import sys
import time
from pathlib import Path
import cv2
import numpy as np

cv2.setNumThreads(1)

def rgb(message):
    channels={'rgb8':3,'bgr8':3,'rgba8':4,'bgra8':4,'mono8':1}.get(message.encoding)
    if channels is None: raise ValueError(f'Unsupported encoding {message.encoding}')
    pixels=np.frombuffer(message.data,np.uint8).reshape(message.height,message.step)[:,:message.width*channels].reshape(message.height,message.width,channels)
    if channels==1: return np.repeat(pixels,3,axis=2)
    pixels=pixels[:,:,:3]
    return np.ascontiguousarray(pixels[:,:,::-1] if message.encoding.startswith('bgr') else pixels)

class Frontend:
    def __init__(self, mobileie=True):
        self.clahe=cv2.createCLAHE(clipLimit=2.,tileGridSize=(8,8))
        self.detector=cv2.BRISK_create(thresh=12,octaves=1)
        self.matcher=cv2.BFMatcher(cv2.NORM_HAMMING)
        self.selected='raw';self.pending=None;self.confirmations=0;self.frames=0;self.decision_period=3
        self.model=None
        if mobileie:
            # Use system OpenCV (BRISK enabled) and the existing CUDA environment.
            sys.path.append('/home/zhuchao/.venvs/mobileie/lib/python3.10/site-packages')
            import torch
            self.torch=torch
            torch.set_num_threads(2)
            sys.path.insert(0,'/home/zhuchao/tools/MobileIE')
            from model.lle import MobileIELLENetS
            self.device='cuda' if torch.cuda.is_available() else 'cpu'
            self.model=MobileIELLENetS(channels=12).to(self.device).eval()
            self.model.load_state_dict(torch.load('/home/zhuchao/tools/MobileIE/pretrain/uieb_best_slim.pkl',map_location=self.device,weights_only=True))
            with torch.inference_mode(): self.model(torch.zeros(2,3,400,640,device=self.device))
            if self.device=='cuda': torch.cuda.synchronize()

    def contrast(self, pair, gamma=False):
        # One gain and LUT for BOTH cameras, preserving cross-camera photometry.
        luminance=[cv2.cvtColor(im,cv2.COLOR_RGB2LAB) for im in pair]
        gain=1.
        if gamma:
            median=float(np.median([np.median(im[:,:,0]) for im in luminance]))
            gain=float(np.clip(np.log(.42)/np.log(max(median/255.,.01)),.45,1.))
        lut=np.rint(255*(np.arange(256)/255.)**gain).astype(np.uint8)
        out=[]
        for lab in luminance:
            lab[:,:,0]=self.clahe.apply(cv2.LUT(lab[:,:,0],lut))
            out.append(cv2.cvtColor(lab,cv2.COLOR_LAB2RGB))
        return out

    def learned(self,pair):
        torch=self.torch
        tensor=torch.from_numpy(np.stack(pair).astype(np.float32)/255.).permute(0,3,1,2).to(self.device)
        with torch.inference_mode(): output=self.model(tensor).clamp(0,1)
        return list(output.permute(0,2,3,1).mul(255).round().byte().cpu().numpy())

    def quality(self,pair):
        data=[]
        for image in pair:
            gray=cv2.resize(cv2.cvtColor(image,cv2.COLOR_RGB2GRAY),(320,200),interpolation=cv2.INTER_AREA)
            keypoints=self.detector.detect(gray)
            keypoints=sorted(keypoints,key=lambda k:k.response,reverse=True)[:300]
            keypoints,descriptors=self.detector.compute(gray,keypoints)
            data.append((keypoints,descriptors))
        (kl,dl),(kr,dr)=data
        good=[]
        if dl is not None and dr is not None and len(dr)>1:
            for matches in self.matcher.knnMatch(dl,dr,k=2):
                if len(matches)<2: continue
                m,n=matches
                l,r=kl[m.queryIdx].pt,kr[m.trainIdx].pt
                if m.distance<.75*n.distance and abs(l[1]-r[1])<1.5 and .25<l[0]-r[0]<90:
                    good.append(l)
        cells=len({(min(3,int(x/80)),min(2,int(y/(200/3)))) for x,y in good})
        clipped=float(np.mean([np.mean(np.any(im>=250,axis=2)) for im in pair]))
        score=len(good)*(0.5+0.5*cells/12.)*(1-.5*clipped)
        return {'score':score,'stereo_matches':len(good),'occupied_cells':cells,'keypoints_left':len(kl),'keypoints_right':len(kr),'clipped_ratio':clipped}

    def all_methods(self,pair):
        begin=time.perf_counter();outputs={'raw':pair};times={'raw':0.}
        for method,fn in [('clahe',lambda:self.contrast(pair)),('gamma_clahe',lambda:self.contrast(pair,True)),('mobileie',lambda:self.learned(pair))]:
            if method=='mobileie' and self.model is None: continue
            start=time.perf_counter();outputs[method]=fn();times[method]=(time.perf_counter()-start)*1000
        quality={name:self.quality(images) for name,images in outputs.items()}
        best=max(quality,key=lambda name:quality[name]['score'])
        # Both cameras always use the same selected branch. A two-pair hysteresis
        # avoids abrupt changes caused by a single unstable quality measurement.
        decision_frame=self.frames%self.decision_period==0
        if decision_frame:
            if best!=self.selected and quality[best]['score']>1.15*quality[self.selected]['score']+2:
                self.confirmations=self.confirmations+1 if self.pending==best else 1
                self.pending=best
                if self.confirmations>=2: self.selected=best;self.confirmations=0
            else: self.pending=None;self.confirmations=0
        outputs['adaptive']=outputs[self.selected]
        quality['adaptive']=dict(quality[self.selected],selected=self.selected)
        times['adaptive']=(time.perf_counter()-begin)*1000 if decision_frame else times[self.selected]
        self.frames+=1
        return outputs,quality,times

    def process_adaptive(self,pair):
        if self.frames%self.decision_period==0:
            outputs,quality,_=self.all_methods(pair)
            return outputs['adaptive'],quality['adaptive']['selected']
        self.frames+=1
        if self.selected=='raw':return pair,self.selected
        if self.selected=='mobileie':return self.learned(pair),self.selected
        return self.contrast(pair,self.selected=='gamma_clahe'),self.selected
