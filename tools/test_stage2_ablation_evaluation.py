#!/usr/bin/env python3
import math
import numpy as np
from analyze_stage2_ablation_validation import evaluate,associate


def main():
    rng=np.random.RandomState(7)
    gt=np.cumsum(rng.normal(size=(25,3))*.03,axis=0)
    theta=.7;rotation=np.array([[math.cos(theta),-math.sin(theta),0],[math.sin(theta),math.cos(theta),0],[0,0,1]])
    translation=np.array([.3,-.6,.8]);est=(rotation.T@(gt-translation).T).T
    q=[0,0,-math.sin(theta/2),math.cos(theta/2)]
    matches={i:dict(est=np.array([i*.03,*est[i],*q]),gt=np.array([i*.03,*gt[i],0,0,0,1]),dt=0) for i in range(25)}
    result,_,rpe=evaluate(matches)
    assert result['ate']['rmse']<1e-12
    assert result['rpe_translation']['rmse']<1e-12
    assert result['rpe_rotation']['rmse']<1e-7
    assert len(rpe)==24
    for r in matches.values():r['est'][1:4]*=1.2
    result,_,_=evaluate(matches)
    assert result['ate']['rmse']>.001,'Scale was improperly fitted'
    assert result['rpe_translation']['rmse']>.001
    selected=set(matches)-{10}
    result,_,rpe=evaluate(matches,selected)
    assert result['matched']==24 and len(rpe)==22,'RPE bridged an absent input frame'
    gtposes=np.array([r['gt'] for r in matches.values()]);estposes=gtposes.copy();estposes[:,0]+=.004
    matched=associate(gtposes,estposes,estposes[:,0])
    assert len(matched)==25 and max(r['dt'] for r in matched.values())<.005
    print('PASS SE3 without scale, RPE invariance, no cross-gap pairing and timestamp association')


if __name__=='__main__':main()
