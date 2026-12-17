#!/usr/bin/env python3
"""align_stereo_pts.py <V1_01 folder> <out.npy>: step 1 of the scan alignment (needs a Python environment with numpy and opencv-python).
SGBM depth of 11 rectified cam0/cam1 pairs (every 250th frame from 100), points < 5 m, every 7th, in the
ground-truth world frame (render_depth.pose_at). Step 2: align_icp.py (needs scipy: /usr/bin/python3)."""
import cv2, numpy as np, os, sys
OUTF = sys.argv[2]
sys.argv = ['x', sys.argv[1], '.']
src=open(os.path.join(os.path.dirname(os.path.abspath(__file__)),'render_depth.py')).read()
src=src.split("if __name__ == '__main__':")[0]
exec(src)
USE_CORR = False   # points in the ground-truth frame itself
SEQ=sys.argv[1]
T_BS1=np.array([0.0125552670891, -0.999755099723, 0.0182237714554, -0.0198435579556,0.999598781151, 0.0130119051815, 0.0251588363115, 0.0453689425024,-0.0253898008918, 0.0179005838253, 0.999517347078, 0.00786212447038,0,0,0,1.]).reshape(4,4)
K0=np.array([[FX,0,CX],[0,FY,CY],[0,0,1]]); D0=np.array([K1,K2,P1,P2])
K1m=np.array([[457.587,0,379.999],[0,456.134,255.238],[0,0,1]]); D1=np.array([-0.28368365,0.07451284,-0.00010473,-3.55590700e-05])
T10=np.linalg.inv(T_BS1)@T_BS
R,t=T10[:3,:3].copy(),T10[:3,3].reshape(3,1).copy()
R1,R2,P1m,P2m,Q,_,_=cv2.stereoRectify(K0,D0,K1m,D1,(W,H),R,t,alpha=0)
m1=cv2.initUndistortRectifyMap(K0,D0,R1,P1m,(W,H),cv2.CV_32FC1); m2=cv2.initUndistortRectifyMap(K1m,D1,R2,P2m,(W,H),cv2.CV_32FC1)
sgbm=cv2.StereoSGBM_create(0,64,7,P1=8*49,P2=32*49,uniquenessRatio=10,speckleWindowSize=100,speckleRange=2)
times=[int(l.split(',')[0]) for l in open(SEQ+'/mav0/cam0/data.csv') if l[0]!='#']
allp=[]
for k in range(100,2850,250):
    tt=times[k]; T=pose_at(tt)
    if T is None: continue
    a=cv2.imread(SEQ+'/mav0/cam0/data/%d.png'%tt,0); b=cv2.imread(SEQ+'/mav0/cam1/data/%d.png'%tt,0)
    ar=cv2.remap(a,*m1,cv2.INTER_LINEAR); br=cv2.remap(b,*m2,cv2.INTER_LINEAR)
    disp=sgbm.compute(ar,br).astype(np.float32)/16
    pts=cv2.reprojectImageTo3D(disp,Q)
    m=(disp>2)&np.isfinite(pts[...,2])&(pts[...,2]<5)
    p=pts[m][::7]
    p=p@R1
    pw=p@T[:3,:3].T+T[:3,3]
    allp.append(np.hstack([pw,np.full((len(pw),1),k)])); print(k,len(pw))
np.save(OUTF,np.concatenate(allp))
