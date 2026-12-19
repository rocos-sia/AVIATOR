"""Audit independent approaches to the R2 upper limit in the frozen BC pools."""
import argparse
import hashlib
import json
from collections import defaultdict
from pathlib import Path

import numpy as np


def read(path):
    return json.loads(path.read_text())


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def incoming(margin, t):
    # Positive for motion toward the upper bound, in rad/s over 15 ms.
    return (margin[t-3] - margin[t]) / 15.


def rebound(m, start, stop):
    """Trough inside the band within 20 steps, then observable sustained recovery."""
    for t in range(start, min(start+21, stop-3)):
        if t == 0 or not (10 <= m[t] <= 20 and m[t-1] > m[t]):
            continue
        if m[t] > min(m[start:t+1]) + 1e-9:
            continue
        end = min(stop, t+13)
        if np.all(np.diff(m[t:t+4]) > 0) and max(m[t+1:end])-m[t] >= 1:
            return t
    return None


def events(m, reference_speed):
    found=[]
    armed=True
    for i in range(1,len(m)):
        if m[i] >= 25:
            armed=True
        if not armed or not (m[i-1] > 20 >= m[i]):
            continue
        armed=False
        exits=np.flatnonzero(m[i+1:] >= 25)
        end=i+2+int(exits[0]) if len(exits) else len(m)
        speed = incoming(m,i) if i>=3 else None
        local=[t for t in range(max(i,3),end) if 10 <= m[t] <= 20 and incoming(m,t)>0]
        at_turn=rebound(m,i,end)
        def hit(tolerance):
            return any(abs(incoming(m,t)/reference_speed-1)<=tolerance and
                       rebound(m,t,end) is not None for t in local)
        found.append(dict(entry=i, speed=speed, trough=at_turn,
            trough_margin=None if at_turn is None else m[at_turn],
            min_margin=float(min(m[i:end])), peak_band_speed=max((incoming(m,t) for t in local),default=0.),
            match=bool(speed is not None and abs(speed/reference_speed-1)<=.25 and at_turn is not None),
            relaxed_entry=bool(speed is not None and abs(speed/reference_speed-1)<=.5 and at_turn is not None),
            any_band_match=hit(.25),any_band_relaxed=hit(.5)))
    return found


def main(args):
    protocol=read(args.retention/'protocol.json')
    previous=read(args.replay/'steps.json')
    assert previous['dt']==.005 and previous['joint_order'][8]=='R2'
    hi=previous['bounds']['upper'][8]
    def margin(states):
        return (hi-states[:,11])*1000.
    target=np.load(args.baseline/'development_00__traj_0000.npz')['states']
    ref=margin(target)
    traced=previous['policies']['original_60k']['closed']
    np.testing.assert_allclose(ref[1:21],[(hi-r['proposed'][8])*1000 for r in traced],atol=1e-8)
    entry=next(i for i in range(1,21) if ref[i-1]>20>=ref[i])
    speed=incoming(ref,entry)
    target_event=events(ref[:65],speed)[0]
    assert target_event['match']
    allowed={r['case'] for r in protocol['cases']}
    all_rows=[]
    curves=defaultdict(list)
    def add(pool,case,frames,m):
        assert case in allowed and np.isfinite(m).all()
        approaches=events(m,speed)
        in_band=(m[:frames]>=10)&(m[:frames]<=20)
        # Global check also covers trajectories which start inside the band.
        arrivals=[incoming(m,t) for t in range(3,len(m)) if 10<=m[t]<=20]
        all_rows.append(dict(pool=pool,case=case,frames=frames,band_frames=int(sum(in_band)),
            early_band_frames=int(sum(in_band[:64])),min=float(min(m)), starts_near=bool(m[0]<=20),
            peak_band_speed=max(arrivals,default=0.),events=approaches))
        if pool=='60k_prefix':
            for event in approaches:
                t=event['entry']
                curves[case].append((np.arange(max(0,t-10),min(len(m),t+34))-t,
                                     m[max(0,t-10):t+34]))
    for row in protocol['cases']:
        name=row['case'].replace('/','__')
        path=args.baseline/(name+'.npz')
        assert digest(path)==row['source_sha256']
        summary=read(args.baseline/(name+'.summary.json'))
        assert not summary['accepted_audit_violations'] and summary['corrective_calls']==0
        full=summary['steps']-int(summary['first_rejection_step'] is not None)
        with np.load(path) as data:
            m=margin(data['states'])
        if full==len(m):
            # These terminal archives omit the final post-state. Even at the
            # speed limit the last 5 ms cannot enter the 25 mrad reset region.
            assert m[-1] > 25+1.50002*5
        for pool,n in [('60k_prefix',row['length']),('60k_all_accepted',full)]:
            add(pool,row['case'],n,m[:n+1])
    demos=read(args.paired/'training_design.json')['input_sha256']
    for pool,folder in [('teacher',args.teacher),('recovery',args.recovery)]:
        for f in sorted(folder.glob('train_*.npz')):
            assert digest(f)==demos[str(f)]
            with np.load(f) as data:
                m=margin(data['states'])
                after=data['next_observations'][:,122].astype(float)*np.pi*1000
                np.testing.assert_allclose(m[1:],after[:-1],rtol=0,atol=.00005)
                add(pool,f.stem.replace('__','/'),len(m),np.r_[m,after[-1]])
    args.out.mkdir(exist_ok=True,parents=True)
    result=dict(reference=target_event, reference_entry_instantaneous_speed=(ref[entry-1]-ref[entry])/5.,
        reference_rebound_at_26=ref[26]-ref[19],rows=all_rows)
    (args.out/'coverage.json').write_text(json.dumps(result,indent=2))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(figsize=(9,4.9),layout='constrained')
    ax.axhspan(10,20,color='#ececec',label='10–20 mrad')
    for case,segments in curves.items():
        color=None
        for j,(t,y) in enumerate(segments):
            line,=ax.plot(t,y,lw=1.2,color=color,label=case.replace('train_','').replace('/traj_',' / ') if j==0 else None)
            color=line.get_color()
    ts=np.arange(-10,34)
    ax.plot(ts,ref[entry+ts],color='black',lw=2.8,label='Development 00 / 0000')
    ax.axvline(0,color='.5',ls=':',lw=1)
    ax.set(xlabel='Control steps relative to entry at 20 mrad (5 ms per step)',ylabel='R2 upper-limit margin (mrad)')
    ax.legend(fontsize=8,ncol=2)
    fig.savefig(args.out/'approaches.png',dpi=180)
    plt.close(fig)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for key in ('baseline','retention','replay','paired','teacher','recovery','out'):
        p.add_argument('--'+key,type=Path,required=True)
    main(p.parse_args())
