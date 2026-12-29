import numpy as np
import pandas as pd
import pytest
from .replay import camera, change, DATA, groups
from .observations import geometry


def test_camera_handles_flat_ground_and_rejects_mismatch():
    y,x=np.indices((4,5))
    local=np.column_stack((x.ravel(),y.ravel(),np.zeros(x.size)))
    q=dict(valid_depth=np.ones_like(y,dtype=bool),depth_m=np.ones_like(x),depth_intrinsics=(1,1,0,0),stride=1)
    np.testing.assert_allclose(camera(q,local)[1],[0,0,-1],atol=1e-10)
    local[0,0]+=1
    with pytest.raises(ValueError):
        camera(q,local)


def test_crop_geometry_signed_center_and_endpoint():
    f=dict(offsets_m=[-1,1.1],unilateral_offsets_m=[-1,1.1],spans_m=[[0,6],[0,7]],bilateral=[True,False])
    rows,m=geometry(f,np.array([-3.5,0]),0,dict(length_m=7,offsets_m=[-1,1]))
    assert rows[0]['far_m']==-1 and rows[1]['far_m']==0
    assert m['aisle_mae']==pytest.approx(.05)
    assert m['pitch_mae']==pytest.approx(.1)


def test_depth_scaling_and_pose_do_not_change_archive():
    v=dict(local=np.array([[2.,0,0]]),center=np.array([1.,0,0]),pose=np.array([1.,2.,0]),stamp_s=2.)
    np.testing.assert_allclose(change(v,'depth_scale',.05,0,{})['points'],[[3.05,2,0]])
    np.testing.assert_allclose(change(v,'yaw_drift',90,0,{})['points'],[[1,4,0]])
    assert v['local'][0,0]==2 and v['pose'][2]==0


def test_blocks_partition_acquisitions():
    vs=[dict(pose=np.array([0,i,0])) for i in range(7)]
    g=list(groups(vs,dict(angle_rad=0,offsets_m=[1,4])))
    for kind in ('time3','time5','perspective'):
        assert sorted(i for k,_,ids in g if k==kind for i in ids)==list(range(7))


def test_release_counts_and_replay_consistency():
    a=pd.read_csv(DATA/'ablations.csv')
    p=pd.read_csv(DATA/'prefixes.csv')
    base=a[a.kind=='full'].set_index('run').sort_index()
    final=p.groupby('run').tail(1).set_index('run').sort_index()
    assert len(base)==len(final)==59
    assert len(a[a.kind=='single'])==len(p)==880
    assert (base.confirmed==base.fixed).all()
    assert (base.confirmed==final.confirmed).all()
    assert not a.query('kind=="ground" and label=="1.0"').confirmed.any()
    pilot=pd.read_csv(DATA/'pilot.csv')
    assert pilot.groupby(['run','mode']).tail(1).confirmed.all()
    assert pilot.groupby(['run','mode']).size().groupby(level=0).nunique().eq(1).all()
