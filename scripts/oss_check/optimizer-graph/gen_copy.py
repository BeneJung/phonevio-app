# gen_copy.py (scripts/oss_check/optimizer-graph, phonevio OrbSlamSwift verification)
# Generates oeg_copy.inc: copies of ORB-SLAM3's Optimizer::OptimizeEssentialGraph (loop and merge
# overloads) and Optimizer::OptimizeEssentialGraph4DoF, taken verbatim from the C++ build's Optimizer.cc,
# as templates over ORD (iteration in C++ pointer order, mnId order or other orders) with dump hooks.
#   python3 gen_copy.py oeg_copy.inc
import sys, re
import os
src = open(os.path.expanduser('~/.orbslam3-upstream/src/ORB_SLAM3/src/Optimizer.cc')).read().split('\n')
def extract(start_pat, nth=0):
    idx = [i for i,l in enumerate(src) if l.startswith(start_pat)][nth]
    # function ends at first line == '}' after start
    j = idx
    while src[j] != '}': j += 1
    return src[idx:j+1]
def rep(lines, old, new, count=None):
    txt = '\n'.join(lines)
    n = txt.count(old)
    if n == 0 or (count is not None and n != count):
        sys.exit('pattern count %d for: %s' % (n, old))
    return txt.replace(old, new).split('\n')

loop = extract('void Optimizer::OptimizeEssentialGraph(Map* pMap')
merge = extract('void Optimizer::OptimizeEssentialGraph(KeyFrame* pCurKF')
dof4 = extract('void Optimizer::OptimizeEssentialGraph4DoF(')

CONN_OLD = """    for(map<KeyFrame *, set<KeyFrame *> >::const_iterator mit = LoopConnections.begin(), mend=LoopConnections.end(); mit!=mend; mit++)"""
CONN_NEW = """    const vector<pair<KeyFrame*, vector<KeyFrame*> > > ogConn = ogOrderConn<ORD>(LoopConnections); // OG: iteration order
    for(vector<pair<KeyFrame*, vector<KeyFrame*> > >::const_iterator mit = ogConn.begin(), mend=ogConn.end(); mit!=mend; mit++)"""
SP_OLD = "const set<KeyFrame*> &spConnections = mit->second;"
SP_NEW = "const vector<KeyFrame*> &spConnections = mit->second; // OG: iteration order"
SIT_OLD = "for(set<KeyFrame*>::const_iterator sit=spConnections.begin(), send=spConnections.end(); sit!=send; sit++)"
SIT_NEW = "for(vector<KeyFrame*>::const_iterator sit=spConnections.begin(), send=spConnections.end(); sit!=send; sit++)"
LE_OLD = "for(set<KeyFrame*>::const_iterator sit=sLoopEdges.begin(), send=sLoopEdges.end(); sit!=send; sit++)"
LE_NEW = "const vector<KeyFrame*> ogLoopEdges = ogOrder<ORD>(sLoopEdges); // OG: iteration order\n        for(vector<KeyFrame*>::const_iterator sit=ogLoopEdges.begin(), send=ogLoopEdges.end(); sit!=send; sit++)"
KFS_OLD = "const vector<KeyFrame*> vpKFs = pMap->GetAllKeyFrames();"
KFS_NEW = "const vector<KeyFrame*> vpKFs = ogOrder<ORD>(pMap->GetAllKeyFrames()); // OG: iteration order"
INIT_OLD = "optimizer.initializeOptimization();"
INIT_NEW = "optimizer.initializeOptimization();\n    ogGraphHook(optimizer); // OG: dump the graph"
OPT_OLD = "optimizer.optimize(20);"
OPT_NEW = "optimizer.optimize(20);\n    ogEstHook(optimizer); // OG: dump (or replace) the optimised estimates"

loop = rep(loop, 'void Optimizer::OptimizeEssentialGraph(Map* pMap', 'template<int ORD> void ogCopy_OptimizeEssentialGraph(Map* pMap', 1)
loop = rep(loop, KFS_OLD, KFS_NEW, 1)
loop = rep(loop, CONN_OLD, CONN_NEW, 1)
loop = rep(loop, SP_OLD, SP_NEW, 1)
loop = rep(loop, SIT_OLD, SIT_NEW, 1)
loop = rep(loop, LE_OLD, LE_NEW, 1)
loop = rep(loop, INIT_OLD, INIT_NEW, 1)
loop = rep(loop, OPT_OLD, OPT_NEW, 1)
loop = rep(loop, 'pMP->UpdateNormalAndDepth();', 'ogUpdateNormalAndDepth<ORD>(pMP); // OG: observation order', 1)

merge = rep(merge, 'void Optimizer::OptimizeEssentialGraph(KeyFrame* pCurKF', 'template<int ORD> void ogCopy_OptimizeEssentialGraph(KeyFrame* pCurKF', 1)
merge = rep(merge, LE_OLD, LE_NEW, 1)
merge = rep(merge, INIT_OLD, INIT_NEW, 1)
merge = rep(merge, OPT_OLD, OPT_NEW, 1)
merge = rep(merge, 'pMPi->UpdateNormalAndDepth();', 'ogUpdateNormalAndDepth<ORD>(pMPi); // OG: observation order', 1)
merge = rep(merge, 'pMPi->EraseObservation(pRefKF);', 'ogEraseObservation<ORD>(pMPi, pRefKF); // OG: new reference keyframe in observation order', 1)

dof4 = rep(dof4, 'void Optimizer::OptimizeEssentialGraph4DoF(', 'template<int ORD> void ogCopy_OptimizeEssentialGraph4DoF(', 1)
dof4 = rep(dof4, KFS_OLD, KFS_NEW, 1)
dof4 = rep(dof4, CONN_OLD, CONN_NEW, 1)
dof4 = rep(dof4, SP_OLD, SP_NEW, 1)
dof4 = rep(dof4, SIT_OLD, SIT_NEW, 1)
dof4 = rep(dof4, LE_OLD, LE_NEW, 1)
dof4 = rep(dof4, INIT_OLD, INIT_NEW, 1)
dof4 = rep(dof4, OPT_OLD, OPT_NEW, 1)
dof4 = rep(dof4, 'pMP->UpdateNormalAndDepth();', 'ogUpdateNormalAndDepth<ORD>(pMP); // OG: observation order', 1)

out = []
out.append('// GENERATED (python3 gen_copy.py oeg_copy.inc) from ~/.orbslam3-upstream/src/ORB_SLAM3/src/Optimizer.cc (Optimizer::OptimizeEssentialGraph x2,')
out.append('// Optimizer::OptimizeEssentialGraph4DoF) by gen_copy.py; the only edits are marked "// OG:".')
out.append('// ORD = 0 keeps the C++ iteration order (pointer order of std::set / std::map); ORD = 1 iterates')
out.append('// GetAllKeyFrames, LoopConnections (keys and sets), GetLoopEdges and, in MapPoint::UpdateNormalAndDepth')
out.append('// (ogUpdateNormalAndDepth, oracle.cpp), the observations in mnId order, as OrbSlamSwift does;')
out.append('// ORD >= 2 in other orders (reverse, shuffled: a pure change of summation order, to measure the rounding')
out.append('// sensitivity). In the merge, MapPoint::EraseObservation (ogEraseObservation, oracle.cpp) takes as new')
out.append('// reference keyframe the first observer in pointer order (ORD = 0) or in mnId order (ORD >= 1, as OrbSlamSwift).')
out.append('// Part of ORB-SLAM3 (GPLv3), Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gomez Rodriguez,')
out.append('// Jose M.M. Montiel and Juan D. Tardos, University of Zaragoza; (C) 2014-2016 Raul Mur-Artal et al.')
out.append('')
out += loop + [''] + merge + [''] + dof4
open(sys.argv[1], 'w').write('\n'.join(out) + '\n')
print('ok')
