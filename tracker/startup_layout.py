"""Shape-independent detection of announcement and actual blue game windows."""
from dataclasses import dataclass,asdict
import cv2
import numpy as np


@dataclass
class WindowObservation:
    profile:str='unknown'
    phase:str='none'
    bbox:tuple|None=None
    roi:tuple|None=None

    def record(self):return asdict(self)


def runs(mask):
    edges=np.flatnonzero(np.diff(np.r_[False,mask,False].astype(np.int8)))
    return list(zip(edges[::2],edges[1::2]))


class BlueWindowDetector:
    """No target selection, shape classification or image reconstruction."""
    def detect(self,frame):
        fh,fw=frame.shape[:2];scale=min(1.,640/fw)
        image=cv2.resize(frame,(round(fw*scale),round(fh*scale)),interpolation=cv2.INTER_AREA) if scale<1 else frame
        h,w=image.shape[:2];sx=fw/w;sy=fh/h
        hsv=cv2.cvtColor(image,cv2.COLOR_BGR2HSV)
        blue=((hsv[:,:,0]>=95)&(hsv[:,:,0]<=125)&(hsv[:,:,1]>=50)&(hsv[:,:,2]>=80)&(hsv[:,:,2]<=240)).astype(np.uint8)
        rock=((hsv[:,:,0]>=8)&(hsv[:,:,0]<=38)&(hsv[:,:,1]>=20)&(hsv[:,:,2]>=30)).astype(np.uint8)
        n,_,stats,_=cv2.connectedComponentsWithStats(blue)
        candidates=sorted(range(1,n),key=lambda i:stats[i,4],reverse=True)[:12]
        notices=[];arenas=[]
        def box_source(box):
            x,y,bw,bh=box;x0,y0=round(x*sx),round(y*sy);x1,y1=round((x+bw)*sx),round((y+bh)*sy)
            return (x0,y0,x1-x0,y1-y0)
        for i in candidates:
            x,y,bw,bh,area=map(int,stats[i])
            if bw<max(120,w*.10) or area/(bw*bh)<.30:continue
            row=blue[y:y+bh,x:x+bw].mean(axis=1)
            panels=[(a,b) for a,b in runs(row>=.60) if b-a>=max(8,bw*.035)]
            if not panels:continue
            a,b=panels[0];top=y+int(a);bottom=y+int(b)
            if (bottom-top)/bw<=.25:
                starts=[yy for yy in range(bottom,min(h,bottom+12)) if rock[yy,x:x+bw].mean()>=.60]
                if starts:
                    ay=starts[0];ah=round(bw/1.5)
                    if ah>=90 and ay+ah<=h and bw>=w*.28:
                        arena=image[ay:ay+ah,x:x+bw]
                        coverage=float(rock[ay:ay+ah,x:x+bw].mean())
                        density=float((cv2.Canny(cv2.cvtColor(arena,cv2.COLOR_BGR2GRAY),40,100)>0).mean())
                        if coverage>=.65 and density>=.03:
                            arenas.append(WindowObservation('blue_v1','arena',box_source((x,top,bw,ay+ah-top)),box_source((x,ay,bw,ah))))
            if .45<=bh/bw<=.9:
                local=cv2.morphologyEx(rock[y:y+bh,x:x+bw],cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))
                count,_,boxes,_=cv2.connectedComponentsWithStats(local);thumbs=[]
                for j in range(1,count):
                    tx,ty,tw,th,ta=map(int,boxes[j])
                    if .15*bw<=tw<=.35*bw and .15*bw<=th<=.35*bw and ty>bh*.45 and ta/(tw*th)>=.3:
                        thumbs.append((tx,ty,tw,th))
                if len(thumbs)==3 and max(t[1] for t in thumbs)-min(t[1] for t in thumbs)<bw*.05:
                    notices.append(WindowObservation('blue_v1','announcement',box_source((x,y,bw,bh))))
        if len(arenas)==1:return arenas[0]
        if len(arenas)>1:return WindowObservation(phase='ambiguous')
        if notices:return notices[0]
        return WindowObservation()


class WindowEvidence:
    def __init__(self):self.reset()
    def reset(self):
        self.roi=None;self.first=None;self.last=None;self.count=0;self.previous=None
    def update(self,observation,frame,timestamp):
        if observation.phase!='arena':self.reset();return False
        roi=np.asarray(observation.roi,float)
        expired=self.last is not None and timestamp-self.last>.45
        changed=self.roi is None or np.max(np.abs(roi-self.roi))>max(5.,roi[3]*.02)
        if expired or changed:self.reset();self.first=timestamp
        self.roi=roi;self.last=timestamp
        x,y,w,h=observation.roi
        current=cv2.resize(frame[y:y+h,x:x+w],(192,128),interpolation=cv2.INTER_AREA)
        if self.previous is None or not np.array_equal(current,self.previous):self.count+=1;self.previous=current
        return self.count>=2 and timestamp-self.first>=.15
