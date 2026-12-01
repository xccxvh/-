"""Initialize a printed ruler from one camera frame; keep the existing tracker."""
import argparse
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np

from camera import Camera
from ruler_reference import RulerReference
from static_fast_reference import FastUpperEdgeReference

BASE = Path(__file__).resolve().parent


def paper_edges(gray, roi):
    x, y, w, h = roi
    if not (0 <= x < x+w <= gray.shape[1] and 0 <= y < y+h <= gray.shape[0]):
        raise ValueError('select an ROI inside the image')
    crop = gray[y:y+h, x:x+w]
    _, mask = cv2.threshold(crop, 0, 255, cv2.THRESH_BINARY+cv2.THRESH_OTSU)
    # Join the white paper across the narrow black ticks and digits.
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((1,11),np.uint8))
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    if n < 2:
        raise ValueError('no bright paper strip in ROI')
    paper = labels == (1+np.argmax(stats[1:,cv2.CC_STAT_AREA]))
    good = paper.any(axis=0)
    if good.mean() < .85:
        raise ValueError('select a tighter ROI around one continuous ruler')
    xx = np.arange(w)
    edges = []
    for row in (paper.argmax(0), h-1-paper[::-1].argmax(0)):
        filled = np.interp(xx, xx[good], row[good]).astype(np.float32)
        # NumPy median also supports a wider window with floating-point input on OpenCV 4.1.
        pad = np.pad(filled, 7, mode='edge')
        edges.append(y+np.median(np.stack([pad[i:i+w] for i in range(15)]),axis=0).astype(int))
    return edges


def metric_ticks(gray, roi, top, bottom, clicks, marks, low, high):
    x, _, w, _ = roi
    xs = np.arange(x,x+w)
    depth = np.maximum(6,np.minimum(12,np.rint((bottom-top)*.36).astype(int)))
    # Long black strokes remain dark farther down the white strip than mm strokes.
    rows = np.minimum(bottom,top+np.rint(np.linspace(.22,.92,8)[:,None]*depth).astype(int))
    strip = gray[rows,xs]
    white = cv2.dilate(strip,np.ones((1,11),np.uint8))
    score = (white.astype(float)-strip).mean(0)
    (a,ay),(b,by) = clicks
    m,n = marks
    if not (x<=a<b<x+w and low<=m<n<=high):
        raise ValueError('click two increasing whole centimetres inside the search range')
    pitch = (b-a)/float(n-m)
    for px,py in clicks:
        if not top[px-x]-6 <= py <= bottom[px-x]:
            raise ValueError('click on the printed centimetre stroke')
    def peak(expected, radius):
        left=max(x,int(round(expected-radius)))
        right=min(x+w,int(round(expected+radius))+1)
        if right<=left:
            raise ValueError('ROI does not cover the required ticks')
        px=left+int(np.argmax(score[left-x:right-x]))
        if score[px-x]<12:
            raise ValueError('no distinct long tick near x=%d' % expected)
        return px
    ends = [peak(px,max(3,.09*pitch)) for px in (a,b)]
    ticks = {m:ends[0]}
    for start,direction,stop in ((m,1,high),(m,-1,low)):
        spacing=pitch
        for label in range(start+direction,stop+direction,direction):
            prev=ticks[label-direction]
            px=peak(prev+direction*spacing,.20*spacing)
            if label==n and abs(px-ends[1]) > .1*pitch:
                raise ValueError('tick count disagrees with the two entered readings')
            ticks[label]=px
            spacing=abs(px-prev)
    return ticks


def texture_boxes(gray, ticks, top, bottom, left, search):
    boxes=[]
    # Select three separated sections of print. Score their full-search runner-up
    # margin rather than assuming that every repeating cm tick identifies a place.
    for group in np.array_split(sorted(ticks),3):
        choices=[]
        for k in group:
            px=ticks[k]; idx=px-left
            pitch=np.median([abs(px-ticks[j]) for j in (k-1,k+1) if j in ticks])
            width=int(round(.95*pitch))
            a=max(left, min(px-width//2,left+len(top)-width))
            t=int(top[idx]); h=int(bottom[idx]-t)
            if h<14 or width<16: continue
            patch=gray[t:t+h,a:a+width]
            sx,sy=search
            win=gray[max(0,t-sy):t+h+sy,max(0,a-sx):a+width+sx]
            _,margin,_=RulerReference._peak(win,patch)
            choices.append((margin,[a,t,width,h]))
        if not choices:
            raise ValueError('not enough visible printed numbers')
        boxes.append(max(choices)[1])
    return boxes


def create(frame,cfg,output,roi,clicks,marks,center):
    gray=cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
    if [gray.shape[1],gray.shape[0]] != [cfg['camera']['width'],cfg['camera']['height']]:
        raise ValueError('capture at the configured camera resolution')
    x,y,w,h=roi
    top,bottom=paper_edges(gray,roi)
    search=cfg['ball_search']
    lo=int(np.floor(center+search['target_min_cm']-search['recovery_margin_cm']))
    hi=int(np.ceil(center+search['target_max_cm']+search['recovery_margin_cm']))
    ticks=metric_ticks(gray,roi,top,bottom,clicks,marks,lo,hi)
    ref=cfg['rail']['upper_reference']
    boxes=texture_boxes(gray,ticks,top,bottom,x,(ref['search_x'],ref['search_y']))
    xs=list(range(ticks[lo],ticks[hi],16))+[ticks[hi]]
    def edge_point(px):
        return [px,int(top[px-x])]
    ref['upper_edge_points']=[edge_point(i) for i in xs]
    ref['boxes']=boxes
    ref['fallback_boxes']=[[a,t+3,b,h-4] for a,t,b,h in boxes]
    ref['digit_boxes']=[[a+2,t+h//3,b-4,h-h//3-1] for a,t,b,h in boxes]
    search['anchors']=[[k-center,ticks[k]] for k in sorted(ticks)]
    coords=cfg['rail_coordinates']
    for prop,k in [('left_px',lo),('origin_px',center),('right_px',hi)]:
        coords[prop]=edge_point(ticks[k])
    coords['calibration_file']=None
    cfg['calibration']['file']=None
    cfg['ball']['straight_upper_rim']=True
    cfg['camera'].pop('manual_exposure',None)
    cfg['ruler_display']={'center_cm':center,'ticks':[[k,ticks[k],int(top[ticks[k]-x]),int(bottom[ticks[k]-x])] for k in sorted(ticks)]}
    output.mkdir(parents=True,exist_ok=False)
    image=output/'reference.png'
    try:
        if not cv2.imwrite(str(image),gray):
            raise OSError('reference image write failed')
        ref.update(image=str(image.resolve()),sha256=hashlib.sha256(image.read_bytes()).hexdigest())
        detector=FastUpperEdgeReference(ref)
        if detector.locate(gray) is None:
            raise ValueError('reference self-check failed: '+detector.reason)
        if BASE in image.resolve().parents:
            ref['image']=str(image.resolve().relative_to(BASE))
        (output/'config.json').write_text(json.dumps(cfg,indent=2)+'\n')
    except BaseException:
        image.unlink() if image.exists() else None
        output.rmdir()
        raise


def select(frame):
    win='Select paper strip, then Enter'
    roi=tuple(map(int,cv2.selectROI(win,frame,False,False)))
    cv2.destroyWindow(win)
    if not roi[2]: raise SystemExit('cancelled')
    win='Click two increasing centimetre ticks (Esc cancels)'
    clicks=[]
    cv2.namedWindow(win)
    def mouse(event,x,y,flags,param):
        if event==cv2.EVENT_LBUTTONDOWN and len(clicks)<2: clicks.append((x,y))
    cv2.setMouseCallback(win,mouse)
    while len(clicks)<2:
        vis=frame.copy()
        for pt in clicks: cv2.circle(vis,pt,4,(0,255,255),1)
        cv2.imshow(win,vis)
        if cv2.waitKey(20)==27: raise SystemExit('cancelled')
    return roi,clicks


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--base',default=str(BASE/'config_glued_ruler_c_20261128.json'))
    ap.add_argument('--output',required=True,type=Path,help='new directory for reference.png and config.json')
    ap.add_argument('--center',type=int,required=True,help='absolute ruler cm at O')
    ap.add_argument('--marks',nargs=2,type=int,metavar=('LEFT_CM','RIGHT_CM'),required=True)
    ap.add_argument('--frame',help='optional full-resolution image instead of a live view')
    ap.add_argument('--roi',nargs=4,type=int,metavar=('X','Y','W','H'))
    ap.add_argument('--points',nargs=4,type=int,metavar=('X1','Y1','X2','Y2'))
    args=ap.parse_args()
    cfg=json.loads(Path(args.base).read_text())
    try:
        if args.frame:
            frame=cv2.imread(args.frame)
            if frame is None: ap.error('cannot read frame')
        else:
            camera=dict(cfg['camera'])
            camera.pop('manual_exposure',None)
            source=Camera(camera)
            try:
                while True:
                    ok,frame=source.read()
                    if not ok: raise RuntimeError('camera read failed')
                    cv2.imshow('Live - Space freezes, Esc cancels',frame)
                    key=cv2.waitKey(5)
                    if key==32: break
                    if key==27: return
            finally:
                source.release()
            cv2.destroyAllWindows()
        if args.points is None and args.roi is None:
            roi,clicks=select(frame)
        elif args.points is not None and args.roi is not None:
            roi=args.roi; clicks=[args.points[:2],args.points[2:]]
        else:
            ap.error('--roi and --points are used together')
        create(frame,cfg,args.output,roi,clicks,args.marks,args.center)
        print(args.output/'config.json')
    finally:
        if not (args.frame and args.roi): cv2.destroyAllWindows()


if __name__=='__main__':
    main()
