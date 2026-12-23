import numpy as np
from experiments.phase3b.active import coverage, limits


def test_no_certification_from_views_without_visible_edges():
    fit=dict(angle_rad=0,offsets_m=[-.5,.25,1.],spans_m=[[1,4]]*3,
        uncertainty_m=[.02]*3,support=[3]*3,reliable=True)
    views=[dict(points=np.zeros((4,3)),pose=[0,y,0]) for y in (0,.4,.8)]
    assert not coverage(views,fit,fit)['ready']
    for v in views:
        v['points']=np.array([[x,y,0.] for x in np.arange(1.,2.,.025)
                         for y in np.arange(-1.6,2.,.025)])
    assert coverage(views,fit,fit)['ready']
    assert not coverage(views,fit,dict(fit,offsets_m=[-.5,.25]))['ready']
    assert not coverage(views,dict(fit,reliable=False),fit)['ready']
    assert not coverage(views,dict(fit,uncertainty_m=[.2]*3),fit)['ready']


def test_finite_exploration():
    assert not limits(1,0.,0.)
    assert limits(20,0.,0.)
    assert limits(1,4.,0.)
    assert limits(2,.5,240.)


def test_irregular_pitch_and_bilateral_coverage_requirement():
    fit=dict(
        angle_rad=0.0,
        offsets_m=[-1.745,-0.745,0.275,1.745],
        spans_m=[[1.0,4.5]]*4,
        uncertainty_m=[0.02]*4,
        support=[4]*4,
        bilateral=[True,True,True,True],
        reliable=True,
    )
    pts=np.array([[x,y,0.0] for x in np.arange(1.0,2.0,0.05) for y in np.arange(-3.2,3.4,0.05)])
    views=[dict(points=pts,pose=[0.0,y,0.0]) for y in (-2.0,0.0,2.1)]
    assert coverage(views,fit,fit,require_bilateral=True)['ready'] is True
    unilateral_fit=dict(fit,bilateral=[False,False,False,False])
    assert coverage(views,unilateral_fit,unilateral_fit,require_bilateral=True)['ready'] is False


def test_headland_mover_angular_stiction_floor():
    from experiments.phase3b.active_move import bounded_angular_cmd, MIN_OMEGA_RAD_S, YAW_TOL_RAD
    assert bounded_angular_cmd(0.0) == 0.0
    assert bounded_angular_cmd(YAW_TOL_RAD * 0.9) == 0.0
    assert bounded_angular_cmd(0.04) == MIN_OMEGA_RAD_S
    assert bounded_angular_cmd(-0.04) == -MIN_OMEGA_RAD_S
    assert bounded_angular_cmd(1.0) > MIN_OMEGA_RAD_S
