"""Count the physical signs in other training approaches before scoring the policy."""
from pathlib import Path
import numpy as np
from tools.gfr35_collect_events import OUT as EVENTS, read, dump
from tools.gfr36_train_transfer import OUT

def main():
    source=read(EVENTS/'events.json')[1]
    with np.load(source['file']) as d:
        u=d['features'][:,168:252].reshape(-1,28,3)[:,22,1:].mean(0).astype(float)
        u/=np.linalg.norm(u)
    inventory=[]
    for folder in sorted(Path('outputs').glob('gfr_braking_collection*')):
        for path in sorted(folder.glob('train_*__traj_*.npz')):
            install,traj=path.stem.split('__')
            if install in ('train_01','train_02') or traj in ('traj_0000','traj_0018'):continue
            with np.load(path) as z:
                m=z['r2_margin_mrad'][:int(z['accepted'].sum())+1]
                indices=[i for i in range(4,len(m)) if min(m[i-4:i+1])>=0 and max(m[i-4:i+1])<=20
                         and np.all(np.diff(m[i-4:i+1])<0)]
                if not indices:continue
                g=-7.5*z['observations'][indices,64:92].reshape(-1,14,2)[:,8].astype(float)
                mag=np.linalg.norm(g,axis=1)
                assert np.all(mag>0)
                cos=(g@u)/mag
                inventory.append(dict(case=path.stem,windows=len(indices),min_cos=float(cos.min()),
                                      max_cos=float(cos.max()),sensitivity_range=[float(mag.min()),float(mag.max())]))
    dump(OUT/'chart_census.json',dict(source_direction=u.tolist(),cases=inventory))
if __name__=='__main__':
    main()
