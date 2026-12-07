#!/usr/bin/env python3
"""align_icp.py <cloud.npy> <stereo_pts.npy>: step 2: point-to-point ICP (70 % trimmed, 40 iterations) of the stereo points
against the Leica scan; prints T_corr (scan = T_corr * ground-truth world) for render_depth.py."""
import numpy as np
from scipy.spatial import cKDTree
cloud=np.load(__import__('sys').argv[1])
sp=np.load(__import__('sys').argv[2]); src=sp[:,:3]; fr=sp[:,3]
tree=cKDTree(cloud)
d,_=tree.query(src); print('before: median NN dist %.4f, per-frame medians'%np.median(d), [round(float(np.median(d[fr==k])),3) for k in np.unique(fr)])
R=np.eye(3); t=np.zeros(3)
for it in range(40):
    p=src@R.T+t
    d,i=tree.query(p)
    th=max(np.percentile(d,70), 0.02)
    m=d<th
    a=p[m]; b=cloud[i[m]]
    ca,cb=a.mean(0),b.mean(0)
    U,S,Vt=np.linalg.svd((a-ca).T@(b-cb))
    Ri=Vt.T@np.diag([1,1,np.linalg.det(Vt.T@U.T)])@U.T
    ti=cb-Ri@ca
    R=Ri@R; t=Ri@t+ti
    if it%5==4: print(it, 'median NN', np.median(d), 'th', th)
d,_=tree.query(src@R.T+t); print('after: median NN dist %.4f'%np.median(d), [round(float(np.median(d[fr==k])),3) for k in np.unique(fr)])
ang=np.degrees(np.arccos((np.trace(R)-1)/2)); print('rotation deg', ang, 't', t)
print(np.vstack([np.hstack([R,t[:,None]]),[0,0,0,1]]).tolist())
