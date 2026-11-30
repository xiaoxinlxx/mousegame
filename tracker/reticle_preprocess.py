"""Generic known-green UI occlusion repair, exclusively before acquisition.

No shape labels or changed shape thresholds. Only a detected green reticle and
its narrow dark outline are reconstructed from neighboring observed pixels.
"""
import cv2
import numpy as np


def repair_reticle(frame,roi):
    x,y,w,h=roi;crop=frame[y:y+h,x:x+w]
    if crop.shape[:2]!=(h,w):return frame,dict(repaired=False,reason='roi_outside_frame')
    hsv=cv2.cvtColor(crop,cv2.COLOR_BGR2HSV)
    b,g,r=[crop[:,:,i].astype(np.int16) for i in range(3)]
    green=((hsv[:,:,0]>=40)&(hsv[:,:,0]<=95)&(hsv[:,:,1]>=80)&(hsv[:,:,2]>=100)&(g>b+40)&(g>r+40)).astype(np.uint8)
    white=(((hsv[:,:,1]<55)&(hsv[:,:,2]>190))|((b>215)&(g>215)&(r>215))).astype(np.uint8)
    n,labels,stats,_=cv2.connectedComponentsWithStats(green)
    masks=[];boxes=[]
    for i in range(1,n):
        gx,gy,gw,gh,area=map(int,stats[i]);diameter=max(gw,gh)
        if area<12 or min(gw,gh)<6 or diameter>h*.15 or min(gw,gh)/diameter<.5:continue
        if area/(gw*gh)>.65:continue
        # The outline thickness scales with the observed UI marker, not the
        # game shape, resolution name or source video identifier.
        radius=max(1,round(diameter*.06))
        component=np.zeros_like(green)
        # Include detached center dots enclosed by an already identified ring.
        component[gy:gy+gh,gx:gx+gw]=green[gy:gy+gh,gx:gx+gw]
        neighbor=cv2.dilate(component,cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(radius*2+3,radius*2+3)))
        if int((neighbor*white).sum())<8:continue
        mask=cv2.dilate(component,cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(radius*2+1,radius*2+1)))
        masks.append(mask);boxes.append((gx,gy,gw,gh))
    if not masks:return frame,dict(repaired=False,reason='no_green_marker_touching_white')
    mask=np.maximum.reduce(masks)
    ys,xs=np.nonzero(mask);pad=8
    bx0=max(0,int(xs.min())-pad);by0=max(0,int(ys.min())-pad)
    bx1=min(w,int(xs.max())+pad+1);by1=min(h,int(ys.max())+pad+1)
    tile=crop[by0:by1,bx0:bx1];local_mask=mask[by0:by1,bx0:bx1]*255
    restored=cv2.inpaint(tile,local_mask,3,cv2.INPAINT_TELEA)
    result=frame.copy();result[y+by0:y+by1,x+bx0:x+bx1]=restored
    return result,dict(repaired=True,masked_pixels=int(mask.sum()),marker_boxes=[list(v) for v in boxes],
        method='known_green_UI_and_scaled_outline_TELEA',scope='verified_blue_arena_acquisition_only')
