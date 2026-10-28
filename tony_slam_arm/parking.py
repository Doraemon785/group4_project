"""Find an observed U-shaped bay; dimensions/poses are measured from OccupancyGrid."""
import math,cv2,numpy as np

def observed_bay(grid,start_pose):
    a=start_pose[2];rot=np.array([[math.cos(a),-math.sin(a)],[math.sin(a),math.cos(a)]])
    points=(grid.map_occupied-np.array(start_pose[:2]))@rot
    if len(points)<50:return None
    resolution=.06;lo=points.min(0)-.15;hi=points.max(0)+.15
    xy=np.round((points-lo)/resolution).astype(int)
    img=np.zeros(tuple((np.ceil((hi-lo)/resolution).astype(int)+2)[::-1]),np.uint8);img[xy[:,1],xy[:,0]]=255
    lines=cv2.HoughLinesP(img,1,np.pi/180,12,minLineLength=12,maxLineGap=3)
    if lines is None:return None
    horizontal=[]
    for x1,y1,x2,y2 in lines[:,0]:
        if abs(y1-y2)>2 or abs(x1-x2)<14:continue
        horizontal.append((min(x1,x2)*resolution+lo[0],max(x1,x2)*resolution+lo[0],(y1+y2)/2*resolution+lo[1]))
    options=[]
    for i,(u0,u1,v0) in enumerate(horizontal):
        for w0,w1,v1 in horizontal[i+1:]:
            if not .8<abs(v1-v0)<2.6 or abs(u0-w0)>.18:continue
            front=(u0+w0)/2;v=(v0+v1)/2
            # Across the opening, find the first observed back wall on the middle ray.
            ray=points[(abs(points[:,1]-v)<.12)&(points[:,0]>front+.55)&(points[:,0]<min(u1,w1)+.2)]
            if not len(ray):continue
            back=float(ray[:,0].min());depth=back-front
            if depth<.65:continue
            entry=np.array([front-.45,v]);inside=np.array([min(front+.60,back-.45),v])
            p0=rot@entry+start_pose[:2];p1=rot@inside+start_pose[:2]
            if not grid.reachable_straight(p0,p1,.24):continue
            options.append((v,dict(entry=p0.tolist(),inside=p1.tolist(),yaw=a,depth=depth,width=abs(v1-v0))))
    return min(options,key=lambda x:x[0])[1] if options else None
