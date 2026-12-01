"""Freeze training-only boundary augmentation and a separate later replay probe."""
import hashlib
import json
from pathlib import Path
from collections import defaultdict, Counter
import numpy as np
from tools.gfr2_teacher import make_env
from tools.gfr3_demo_transitions import unpack_state
from tools.gfr15_critic_alignment import exact_step
from tools.gfr1_train_direct_only import install_guards

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'outputs/gfr_native_critic_boundary_coverage_20261128'
SOURCE=ROOT/'outputs/gfr_native_hilserl_critic_qualification_20261128'
LOGROOT=ROOT/'outputs/gfr_teacher_feedback_parallel_100k_gpu_20261128/teacher_run/seed_11/dynamic_teacher'
FIT={'train_01','train_03','train_05'}
KEYS=('observations','actions','rewards','next_observations','terminals')

def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def write(p,x):p.write_text(json.dumps(x,indent=2)+'\n')
def key(o,a):return np.r_[np.asarray(o,np.float32),np.asarray(a,np.float32)].tobytes()

def main():
    if OUT.exists():assert not any(OUT.iterdir()), 'Never overwrite existing artifacts'
    else:OUT.mkdir()
    log=LOGROOT/'worker_0.jsonl';replay=LOGROOT/'replay_060000.npz'
    geometry=[ROOT/'outputs/gfr_native_critic_validation_diagnosis_20261128'/p for p in ['geometry_detailed.json','geometry_later.json']]
    geom={r['proposal']:r for path in geometry for r in json.loads(path.read_text())['rows']}
    recordsfile=ROOT/'outputs/gfr_shared_distill_gpu_20261126/dataset/train.json'
    records={r['case']:r for r in json.loads(recordsfile.read_text())['records']}
    files=[log,replay,SOURCE/'dataset.npz',recordsfile,*geometry,Path(__file__).resolve()]
    files.extend(Path(records[c]['model']) for c in records if c.split('/')[0] in FIT)
    hashes={str(p):sha(p) for p in files}
    trainrows={};evaluation=[];buckets=defaultdict(list)
    with np.load(replay) as d:
        arrays={k:d['online_'+k] for k in KEYS}
        ids=np.flatnonzero(arrays['rewards'][:,0]<-9)
        lookup={key(arrays['observations'][i],arrays['actions'][i]):
            {k:arrays[k][i].copy() for k in KEYS} for i in ids}
    del arrays
    for line in log.open():
        r=json.loads(line)
        if r['event']!='transition' or r['proposal_accepted']:continue
        p=r['proposal'];installation=r['case'].split('/')[0]
        if p<=40000 and installation in FIT:
            g=geom[p];labels=[j['joint']+'_'+j['side'] for j in g['joint_violations']]
            if 'clearance' in g['constraint_group']:labels.append(g['endpoint_nearest_pair'])
            assert labels
            bucket=r['case']+'|'+'+'.join(sorted(labels))
            buckets[bucket].append(p);trainrows[p]=r
        elif 40000<p<=60000:
            transition=lookup[key(r['observation'],r['proposal_action'])]
            assert transition['terminals'][0]==1
            evaluation.append((r,transition))
    selected={}
    for bucket,ids in sorted(buckets.items()):
        for ix in np.unique(np.linspace(0,len(ids)-1,min(8,len(ids)),dtype=int)):
            selected[ids[ix]]=bucket
    protocol=dict(actor_frozen=True,actor_updates=0,temperature_updates=0,
        training_installations=sorted(FIT),validation_installations=['train_00','train_02','train_04'],
        anchor_window='existing0-40k replay, training installations only',
        selection='up to8 chronologically spaced anchors per case and active-constraint combination; no Q-based selection',
        anchors=len(selected),candidate_construction='original rejected action, teacher accepted action, two actions at midpoint of10-step bisection bracket +/-0.02 along original segment, clipped to segment. Every label rechecked by original DirectOnly step.',
        caveat='A bracket witnesses one local crossing on a line, not convexity, a complete feasible set or a robust-radius guarantee.',
        new_training_data='both rejected and accepted transitions; unchanged reward and terminal rules; no extra geometric features supplied to network',
        independent_probe='all existing40k-60k rejected transitions, split seen/unseen installation, never used to generate training labels',
        previous20k40k_probe='selected training anchors now used for fitting; do NOT report old later_state_probe as independent validation',
        fit_validation_source=hashes,heldout30_used=False,
        planned_training=dict(start='each seed paired from its frozen B10000 checkpoint',additional_updates=10000,
            final_updates=20000,seeds=[2111,2112,2113],batch_size=256,
            old='B sampler: prior32success+96nonterminal; online64reject+32success+32nonterminal',
            augmented='same class and prior/online totals; online reject32old+32new, nonterminal16old+16new; successes and prior unchanged',
            new_sampling='uniform over represented case/constraint buckets, then uniform over transitions of requested class',
            primary_endpoint='final20000 only; evaluate10000,12500,15000,20000; no checkpoint selection',
            exploratory_signal='>=20% lower mean new-seen-install reject MAE, improvement in all3 paired sampling continuations, validation success MAE increase<=0.1 versus old-data control; full native terminal gate remains separate',
            unchanged='native network/input128D/action2D/gamma.97/reward/Adam/TD loss; no Actor or temperature updates; shared JAX RNG within pair'))
    write(OUT/'protocol.json',protocol);write(OUT/'anchors.json',[dict(proposal=p,bucket=selected[p],case=trainrows[p]['case']) for p in sorted(selected)])
    install_guards();env=None;case=None;transitions=[];metadata=[];evaluations=0
    for p,bucket in sorted(selected.items()):
        r=trainrows[p]
        if r['case']!=case:
            if env is not None:env.close()
            case=r['case'];env=make_env(records[case])
        obs=unpack_state(env,r['state']);np.testing.assert_allclose(obs,r['observation'],atol=1e-6,rtol=0)
        good=np.asarray(r['executed_action'],np.float32);bad=np.asarray(r['proposal_action'],np.float32)
        def trial(t):
            nonlocal evaluations
            a=(good+t*(bad-good)).astype(np.float32);res=exact_step(env,r['state'],a);evaluations+=1
            return a,res
        _,a0=trial(0.);_,a1=trial(1.);assert a0['feasible'] and not a1['feasible']
        lo,hi=0.,1.
        for _ in range(10):
            mid=(lo+hi)/2;_,res=trial(mid)
            if res['feasible']:lo=mid
            else:hi=mid
        ts=sorted(set([0.,1.,max(0.,(lo+hi)/2-.02),min(1.,(lo+hi)/2+.02)]))
        classes=[]
        for t in ts:
            action,res=trial(t);classes.append(res['feasible'])
            transitions.append(dict(observations=obs.copy(),actions=action,rewards=[res['reward']],
                next_observations=res['next_observation'],terminals=[float(res['terminal'])]))
            metadata.append(dict(proposal=p,case=case,bucket=bucket,t=t,accepted=res['feasible'],
                clearance_margin_m=res['clearance_margin_m'],termination=res['termination'],bracket=[lo,hi]))
        assert any(classes) and not all(classes)
        if len(metadata)%80==0:print('labels',len(metadata),flush=True)
    if env is not None:env.close()
    payload={k:np.asarray([r[k] for r in transitions],np.float32) for k in KEYS}
    payload['buckets']=np.asarray([m['bucket'] for m in metadata]);payload['cases']=np.asarray([m['case'] for m in metadata])
    np.savez_compressed(OUT/'augmentation.npz',**payload);write(OUT/'augmentation_metadata.json',metadata)
    old=np.load(SOURCE/'dataset.npz')
    training_keys={key(o,a) for prefix in ['fit_prior','fit_online'] for o,a in zip(old[prefix+'_observations'],old[prefix+'_actions'])}
    training_keys.update(key(o,a) for o,a in zip(payload['observations'],payload['actions']))
    training_states={np.asarray(o,np.float32).tobytes() for prefix in ['fit_prior','fit_online'] for o in old[prefix+'_observations']}
    training_states.update(o.tobytes() for o in payload['observations'])
    ep={k:np.asarray([t[k] for r,t in evaluation],np.float32) for k in KEYS}
    ep['cases']=np.asarray([r['case'] for r,t in evaluation]);ep['proposals']=np.asarray([r['proposal'] for r,t in evaluation])
    assert not any(key(o,a) in training_keys for o,a in zip(ep['observations'],ep['actions']))
    same_state=sum(o.tobytes() in training_states for o in ep['observations']);assert same_state==0
    np.savez_compressed(OUT/'later_probe.npz',**ep)
    old.close();assert hashes=={p:sha(p) for p in hashes}
    write(OUT/'data_report.json',dict(anchors=len(selected),labels=len(metadata),checker_calls=evaluations,
        training_cases=dict(Counter(m['case'] for m in metadata)),buckets=dict(Counter(m['bucket'] for m in metadata)),
        accepted_labels=sum(m['accepted'] for m in metadata),rejected_labels=sum(not m['accepted'] for m in metadata),
        later_probe_cases=dict(Counter(ep['cases'].tolist())),later_probe_count=len(evaluation),
        evaluation_training_exact_state_overlap=same_state,evaluation_training_exact_state_action_overlap=0,
        source_hashes_unchanged=True,actor_updates=0,
        output_hashes={p:sha(OUT/p) for p in ['augmentation.npz','later_probe.npz']}))
    print('data ready',len(metadata),'probe',len(evaluation),flush=True)

if __name__=='__main__':main()
