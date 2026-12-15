"""Non-learning, RGB-only slide selection diagnostic. This does not drive the arm.
Calibration uses the three visible IDs and four manually calibrated corners from A00 only.
"""
import cv2
import numpy as np
from itertools import permutations
import re
# Nominal calibration image, four outer corners on the top plane. No episode extrinsics.
ROI={'left_wrist':[(210.68,101.357),(213.096,285.301),(469.182,283.189),(468.608,98.405)],
    'head':[(246.624,302.709),(170.656,310.428),(146.041,395.871),(244.677,383.314)]}
TARGET=[(396,84),(92,84),(92,508),(396,508)]
ORDER=(4,5,6)
def plane(image,sensor):
    if image.dtype!=np.uint8 or image.shape!=(480,640,3):raise ValueError('unexpected image')
    t=cv2.getPerspectiveTransform(np.array(ROI[sensor],np.float32),np.array(TARGET,np.float32))
    return cv2.warpPerspective(image,t,(488,592),flags=cv2.INTER_CUBIC)
def grey(im):
    return cv2.cvtColor(im,cv2.COLOR_RGB2GRAY).astype(np.float32)
def center(im):
    return im-im.mean(axis=(0,1),keepdims=True)
def normalize(im):
    v=center(im.astype(np.float32)).ravel()
    return v/max(np.linalg.norm(v),.0001)
def rigid(ref,test,sensor):
    if sensor=='left_wrist':return test,dict(angle=0.,dx=0,dy=0)
    w=116;h=192
    template=grey(ref)[296-h:296+h,244-w:244+w]
    winner=-2
    for angle in (0.,1.5,-1.5,3.,-3.,4.5,-4.5):
        H=cv2.getRotationMatrix2D((244.,296.),angle,1.)
        img=cv2.warpAffine(test,H,(488,592),flags=cv2.INTER_LINEAR)
        match=cv2.matchTemplate(grey(img)[296-h-90:296+h+90,244-w-90:244+w+90],template,cv2.TM_CCOEFF_NORMED)
        _,q,_,(u,v)=cv2.minMaxLoc(match)
        if q>winner:
            winner=q
            M=H.copy();M[:,2]-=np.array([u-90,v-90])
            value=dict(angle=angle,dx=u-90,dy=v-90)
    return cv2.warpAffine(test,M,(488,592),flags=cv2.INTER_CUBIC),value
def cards(im,ref):
    patches=[];local=[]
    for y in (136,296,456):
        x=132;h=55;w=44
        # Registration is independent of the requested ID.
        template=grey(ref)[y-h:y+h,x-w:x+w]
        search=grey(im)[y-h-22:y+h+22,x-w-16:x+w+16]
        _,_,_,(u,v)=cv2.minMaxLoc(cv2.matchTemplate(search,template,cv2.TM_CCOEFF_NORMED))
        x+=u-16;y+=v-22
        patches.append(im[y-45:y+45,x-36:x+36].copy())
        local.append([u-16,v-22])
    return patches,local
def similarity(patch,ref,use):
    def area(im):
        if use=='print':return [grey(im)[26:43,9:64,None]]
        if use=='stripe':return [im[2:24,7:65]]
        if use=='all':return [im[2:24,7:65],grey(im)[26:59,8:64,None],grey(im)[61:85,3:69,None]]
        raise ValueError('missing channel')
    def like(a,b):
        f=normalize(b[2:-2,2:-2])
        return max(float(f@normalize(a[y:y+len(a)-4,x:x+a.shape[1]-4]))for y in range(5)for x in range(5))
    return np.mean([like(x,y)for x,y in zip(area(patch),area(ref))])
def select(calibration,obs,sensor):
    matches=re.findall(r'MC-0([456])',obs['instruction']);assert len(matches)==1
    needle=int(matches[0]);ref=plane(calibration,sensor)
    aligned,global_shift=rigid(ref,plane(obs['images'][sensor],sensor),sensor)
    templates,_=cards(ref,ref);samples,local=cards(aligned,ref)
    result={}
    for use in ('print','stripe','all'):
        grid=np.array([[similarity(a,b,use)for b in templates]for a in samples])
        score,order=max((sum(grid[j,n-4]for j,n in enumerate(b)),b)for b in permutations(ORDER))
        result[use]=dict(choice=order.index(needle),order=list(order),score=float(score),grid=grid.tolist())
    return dict(shift=global_shift,local=local,result=result,needle=needle)
