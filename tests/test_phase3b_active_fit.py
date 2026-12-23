import math
import numpy as np
import pytest
from experiments.phase3b.active_fit import fit


def observations(angle=0.0, noise=.012, nviews=5):
    rng=np.random.default_rng(42)
    result=[]
    row_offsets=[-1.05,-.35,.35,1.05]
    for i in range(nviews):
        pose=np.array([i*.35,0.,0.])
        points=[]
        for row in row_offsets:
            along=np.linspace(-2.2,2.2,36)+rng.normal(0,.1,36)
            across=rng.normal(0,noise,36)
            x=along*math.cos(angle)- (row+across)*math.sin(angle)
            y=along*math.sin(angle)+ (row+across)*math.cos(angle)
            world=np.column_stack((x,y,rng.uniform(.09,.30,36)))
            c,s=math.cos(-pose[2]),math.sin(-pose[2])
            local=(world[:,:2]-pose[:2])@np.array([[c,s],[-s,c]])
            points.extend(np.column_stack((local,world[:,2])))
        # Dense high foliage clutter should not dominate the low stem band.
        points.extend(np.column_stack((rng.uniform(-1,1,25),rng.uniform(-1.5,1.5,25),rng.uniform(.7,1.7,25))))
        result.append({'points':np.asarray(points),'pose':pose,'stamp_s':float(i)})
    return result


def test_fits_unlabelled_rows_and_accumulates_views():
    result=fit(observations(math.radians(7)))
    assert result['reliable'] is True
    assert len(result['offsets_m'])==4
    assert result['angle_rad']==pytest.approx(math.radians(7),abs=math.radians(2))
    assert np.diff(result['offsets_m']).min()>.5
    assert all(x==5 for x in result['support'])
    assert all(span[0]<span[1] for span in result['spans_m'])
    assert all(x>0 for x in result['uncertainty_m'])


def test_single_view_abstains_due_to_repeated_support():
    result=fit(observations(nviews=1))
    assert result['reliable'] is False
    assert 'support' in result['reason']


def test_foliage_only_or_empty_observation_abstains():
    obs=[{'points':np.array([[0,0,.8],[.1,0,1.2],[0,.1,.9]]),'pose':[0,0,0],'stamp_s':0}]
    with pytest.raises(ValueError):
        fit(obs)
    with pytest.raises(ValueError):
        fit([])


def test_motion_compensation_does_not_duplicate_rows():
    result=fit(observations(0.0))
    assert result['reliable']
    assert len(result['offsets_m'])==4
    assert result['diagnostics']['observations']==5


def test_bilateral_midpoint_cancels_unilateral_foliage_bias():
    rng=np.random.default_rng(7)
    true_rows=[-1.745,-0.745,0.275,1.745]
    bias=0.075
    views=[]
    # First 2 views all on negative side (q=-2.2, -2.0); next 2 views on positive side (q=+2.1, +2.3).
    for i,qy in enumerate([-2.2,-2.0,2.1,2.3]):
        pose=np.array([0.0,qy,0.0])
        pts=[]
        for row in true_rows:
            # Camera observes the nearer foliage face shifted toward qy by `bias`.
            face=row-bias if qy<row else row+bias
            along=np.linspace(1.5,5.5,32)
            across=rng.normal(face,0.008,32)
            world=np.column_stack((along,across,rng.uniform(0.08,0.28,32)))
            local=np.column_stack((world[:,0]-pose[0],world[:,1]-pose[1],world[:,2]))
            pts.append(local)
        views.append({'points':np.vstack(pts),'pose':pose,'stamp_s':float(i)})
    uni=fit(views[:2])
    bi=fit(views)
    assert bi['reliable'] is True
    assert len(bi['offsets_m'])==4
    assert all(bi['bilateral'])
    uni_err=float(np.mean(np.abs(np.asarray(uni['offsets_m'])-np.asarray(true_rows))))
    bi_err=float(np.mean(np.abs(np.asarray(bi['offsets_m'])-np.asarray(true_rows))))
    assert uni_err>0.05
    assert bi_err<0.015
    assert bi['pitches_m']==pytest.approx([1.00,1.02,1.47],abs=0.03)
    assert bi['lane_offsets_m']==pytest.approx([-1.245,-0.235,1.010],abs=0.02)
