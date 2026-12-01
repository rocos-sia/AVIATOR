"""Label-free, state-conditioned linear constraint coefficients for Critic audit."""
import json
import time
import hashlib
from pathlib import Path
import numpy as np
from tools.gfr2_teacher import make_env
from tools.gfr1_clearance_variants import pair_distances
from tools.gfr13_boundary_qualification import point_distance_gradient
from tools.validate_online_lift import analytic_constraint_matrices

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'outputs/gfr_critic_feature_margin_ablation_20261128'
SOURCES=dict(data=ROOT/'outputs/gfr_native_hilserl_critic_qualification_20261128/dataset.npz',
    new=ROOT/'outputs/gfr_native_critic_boundary_coverage_20261128/augmentation.npz',
    success=ROOT/'outputs/gfr_critic_success_factorial_20261128/success_coverage.npz',
    later=ROOT/'outputs/gfr_native_critic_boundary_coverage_20261128/later_probe.npz',
    later_success=ROOT/'outputs/gfr_critic_success_factorial_20261128/later_success_probe.npz')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def write(p,d):p.write_text(json.dumps(d,indent=2)+'\n')

def coefficients(env,o):
    x=o[:2].astype(float)*[1.,.1];v=o[2:4].astype(float)*[1.,.1];q=o[4:18].astype(float)*np.pi
    n=o[64:92].reshape(14,2).astype(float)*env.r_max
    error,aq,ax=analytic_constraint_matrices(env.fk,x,q)
    h=np.linalg.pinv(aq,rcond=1e-10)@(-2*error-ax@v)
    lo=env.lookup.joint_lower.ravel();hi=env.lookup.joint_upper.ravel();dt=env.dt
    assert np.max(np.abs((q-lo)/np.pi-o[100:114]))<1e-5
    assert np.max(np.abs((hi-q)/np.pi-o[114:128]))<1e-5
    joint=np.c_[np.r_[q-lo+dt*h,hi-q-dt*h],np.r_[dt*n,-dt*n]]
    velocity=np.c_[np.r_[env.qdot_max+h,env.qdot_max-h],np.r_[n,-n]]
    distances=pair_distances(env.checker,x,q);closest=np.argsort(distances)[:2]
    clear=[]
    for i in closest:
        g=point_distance_gradient(env.checker,x,q,int(i))
        clear.append(np.r_[g['distance']-env.d_safe+dt*(g['gradient_q']@h+g['gradient_x']@v),dt*g['gradient_q']@n])
    out=np.r_[joint,np.asarray(clear),velocity].astype(np.float32)
    assert out.shape==(58,3) and np.isfinite(out).all()
    return out

def main():
    OUT.mkdir(exist_ok=False)
    recordsfile=ROOT/'outputs/gfr_shared_distill_gpu_20261126/dataset/train.json'
    records=json.loads(recordsfile.read_text())['records'];by_install={}
    for r in records:by_install.setdefault(r['case'].split('/')[0],r)
    files=[*SOURCES.values(),recordsfile,Path(__file__).resolve()]
    files += [Path(r['model']) for r in by_install.values()]
    hashes={str(p):sha(p) for p in files};arrays={};parts=[];names=[];nrows=[]
    for source,path in SOURCES.items():
        with np.load(path) as d:
            for k in d.files:
                if k.endswith('observations'):
                    parts.append(d[k]);names.append(source+'__'+k);nrows.append(len(d[k]))
    observations,inverse=np.unique(np.concatenate(parts),axis=0,return_inverse=True)
    start=0
    for name,n in zip(names,nrows):arrays[name]=inverse[start:start+n];start+=n
    geometry=[];settings={}
    for inst,r in by_install.items():
        env=make_env(r);geometry.append((inst,env.last_policy_observation[40:64].copy()))
        settings[inst]=dict(dt=env.dt,r_max=env.r_max,qdot_max=env.qdot_max,d_safe=env.d_safe,model=r['model'])
        env.close()
    geoms=np.stack([g for inst,g in geometry]);assigned=np.empty(len(observations),np.int32)
    for start in range(0,len(observations),1024):
        delta=np.max(abs(observations[start:start+1024,None,40:64]-geoms[None]),axis=2)
        assert np.all(delta.min(1)<1e-5),'Unknown/ambiguous installation cannot silently default'
        assigned[start:start+1024]=delta.argmin(1)
    assert len(np.unique(geoms,axis=0))==len(geoms)
    coeff=np.empty((len(observations),58,3),np.float32);elapsed=[]
    for j,(inst,geom) in enumerate(geometry):
        ids=np.flatnonzero(assigned==j)
        if not len(ids):continue
        env=make_env(by_install[inst]);started=time.perf_counter()
        for k,i in enumerate(ids):coeff[i]=coefficients(env,observations[i])
        seconds=time.perf_counter()-started;elapsed.append(dict(installation=inst,states=len(ids),seconds=seconds,mean_ms=seconds/len(ids)*1000));env.close()
        print(inst,len(ids),round(seconds,2),'seconds',flush=True)
    # Qualification only: feature generation above never reads labels/actions.
    with np.load(SOURCES['new']) as d:
        qualifications=[]
        for i in [383,384,403,404]:
            c=coeff[arrays['new__observations'][i]];m=c@np.r_[1.,d['actions'][i]]
            margins=[float(m[:28].min()),float(m[28:30].min()),float(m[30:].min())]
            qualifications.append(dict(index=i,joint_rad=margins[0],clearance_m=margins[1],velocity_rad_s=margins[2],
                direct_label=bool(d['rewards'][i,0]>0),linear_all_positive=bool(min(margins)>=0)))
    # Both audited pairs must retain the relevant geometric separating signal.
    gate=qualifications[0]['clearance_m']>qualifications[1]['clearance_m'] and qualifications[2]['joint_rad']>qualifications[3]['joint_rad']
    arrays.update(observations=observations,coefficients=coeff,installation_ids=assigned)
    np.savez_compressed(OUT/'features.npz',**arrays)
    assert hashes=={p:sha(Path(p)) for p in hashes}
    report=dict(passed=bool(gate),unique_states=len(observations),settings=settings,qualifications=qualifications,timing=elapsed,
        source_hashes=hashes,source_hashes_unchanged=True,actor_updates=0,critic_updates=0,heldout30_used=False,
        definition='28 linear joint-position planes;2 current nearest cloud/wall linear clearance planes;28 velocity planes. Derived from estimated installation model and observed x,q,xdot,current null basis. No reward/checker boolean/next state/teacher action used.',
        input_features='asinh(min_joint/.001),asinh(min_clearance/.0001),asinh(min_velocity/.05), clipped to +/-20; static physical scales, no label fitting.',
        limits='First-order finite-step approximation, nearest2 collision constraints; not complete swept acceptance. Uses additional estimated wall geometry via model, not just original128D input. Preparation timings on CPU are not deployment latency claims. Validation coefficients use their own estimated models without fitting labels.')
    write(OUT/'feature_report.json',report);print('features ready',len(observations),'qualified',gate,qualifications,flush=True)

if __name__=='__main__':main()
