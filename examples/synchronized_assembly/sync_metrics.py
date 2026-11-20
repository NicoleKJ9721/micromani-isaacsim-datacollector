import numpy as np

def measure_overlap(rows):
    q=np.array([s['joints'] for s in rows])
    assert q.shape==(len(rows),14) and np.isfinite(q).all()
    dq=np.diff(q,axis=0,prepend=q[:1])
    phases=np.array([s['phase'] for s in rows])
    metrics={}
    for phase,indices,floor in [('Parallel descent',(2,9),.000004),('Parallel clamp',(6,13),.000003),
                                ('Parallel lift',(2,9),.000003),('Turn both horizontal',(5,12),.0003)]:
        moving=abs(dq[:,indices])>floor
        left,right=(moving & (phases==phase)[:,None]).T
        union=left|right;both=left&right
        assert both.sum()>=3 and both.sum()/max(1,min(left.sum(),right.sum()))>.65,(phase,left.sum(),right.sum(),both.sum())
        metrics[phase]=dict(left_moving_frames=int(left.sum()),right_moving_frames=int(right.sum()),
                            concurrently_moving_frames=int(both.sum()),shared_seconds=round(both.sum()/30,3),
                            shared_fraction_of_shorter_motion=float(both.sum()/min(left.sum(),right.sum())))
    return metrics
