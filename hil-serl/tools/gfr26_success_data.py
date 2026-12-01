"""Training-only terminal success coverage; never alter old audit datasets."""
import json
import hashlib
from pathlib import Path
import numpy as np
from tools.gfr24_boundary_data import KEYS, FIT, key
from tools.gfr15_critic_alignment import exact_step
from tools.gfr3_demo_transitions import unpack_state
from tools.gfr2_teacher import make_env
from tools.gfr1_train_direct_only import install_guards

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'outputs/gfr_critic_success_factorial_20261128'
OLD=ROOT/'outputs/gfr_native_hilserl_critic_qualification_20261128'
BOUND=ROOT/'outputs/gfr_native_critic_boundary_coverage_20261128'
LOG=ROOT/'outputs/gfr_teacher_feedback_parallel_100k_gpu_20261128/teacher_run/seed_11/dynamic_teacher'
DEMO=ROOT/'outputs/gfr_sac_demo_paired_gpu_20261126/demonstrations'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def write(p,x):p.write_text(json.dumps(x,indent=2)+'\n')
def main():
    OUT.mkdir(exist_ok=False);install_guards()
    recordsfile=ROOT/'outputs/gfr_shared_distill_gpu_20261126/dataset/train.json'
    records={r['case']:r for r in json.loads(recordsfile.read_text())['records']}
    files=[LOG/'worker_0.jsonl',LOG/'replay_040000.npz',LOG/'replay_060000.npz',OLD/'dataset.npz',BOUND/'augmentation.npz',recordsfile,Path(__file__).resolve()]
    files += sorted(p for p in DEMO.glob('*.npz') if p.name.split('__')[0] in FIT)
    hashes={str(p):sha(p) for p in files}
    old=dict(np.load(OLD/'dataset.npz'));new=dict(np.load(BOUND/'augmentation.npz'))
    oldkeys={key(o,a) for pre in ['fit_prior','fit_online'] for o,a in zip(old[pre+'_observations'],old[pre+'_actions'])}
    entries={};meta={};calls=0
    def add(row,case,source,extra=None):
        assert case.split('/')[0] in FIT
        row={k:np.asarray(row[k],np.float32).reshape(-1) for k in KEYS}
        assert row['terminals'][0]==1 and row['rewards'][0]>0
        k=key(row['observations'],row['actions'])
        if k in entries:np.testing.assert_allclose(entries[k]['rewards'],row['rewards'],atol=1e-6,rtol=0)
        else:entries[k]=row;meta[k]=dict(case=case,source=source,existing_fit=k in oldkeys,**(extra or {}))
    # Reconstruct online case alignment, exactly as the original dataset builder.
    resets=[];interventions=set();logged={}
    for line in (LOG/'worker_0.jsonl').open():
        r=json.loads(line)
        if r['event']=='reset' and r['proposal']<=60000:resets.append((r['proposal'],r['case']))
        if r['event']=='transition' and r['proposal']<=60000 and r['intervention']:
            interventions.add(r['proposal']);logged[r['proposal']]=r
    cases=[];proposals=[];j=0
    for p in range(1,60001):
        while j+1<len(resets) and resets[j+1][0]<p:j+=1
        for _ in range(1+int(p in interventions)):cases.append(resets[j][1]);proposals.append(p)
    cases=np.asarray(cases);proposals=np.asarray(proposals)
    hold=[]
    with np.load(LOG/'replay_060000.npz') as d:
        assert len(cases)==len(d['online_actions'])
        for i in np.flatnonzero((d['online_terminals'][:,0]==1)&(d['online_rewards'][:,0]>0)):
            row={k:d['online_'+k][i] for k in KEYS};case=cases[i];p=int(proposals[i])
            if case.split('/')[0] in FIT and p<=40000:add(row,case,'actual_online_replay_0_40k',dict(proposal=p))
            elif p>40000:hold.append((row,case,p))
    # Recover every previously unused positive boundary terminal.
    bm=json.loads((BOUND/'augmentation_metadata.json').read_text())
    for i in np.flatnonzero((new['terminals'][:,0]==1)&(new['rewards'][:,0]>0)):
        add({k:new[k][i] for k in KEYS},new['cases'][i],'boundary_terminal',dict(augmentation_index=int(i)))
    # Every training-install demo endpoint, plus the two boundary terminal states.
    anchors=[]
    for p in files:
        if p.parent!=DEMO:continue
        case=p.stem.replace('__','/');d=dict(np.load(p))
        for i in np.flatnonzero((d['terminals'].ravel()==1)&(d['rewards'].ravel()>0)):
            anchors.append((case,d['states'][i],d['observations'][i],d['actions'][i],str(p)))
    for p in sorted(set(bm[i]['proposal'] for i in np.flatnonzero((new['terminals'][:,0]==1)&(new['rewards'][:,0]>0)))):
        r=logged[p];anchors.append((r['case'],r['state'],r['observation'],r['executed_action'],f'boundary_proposal_{p}'))
    for case,state,obs,action,source in anchors:
        env=make_env(records[case]);np.testing.assert_allclose(unpack_state(env,state),obs,atol=1e-6,rtol=0)
        candidates=np.unique(np.r_[np.asarray(action,np.float32)[None],np.array([[x,y] for x in np.linspace(-1,1,5) for y in np.linspace(-1,1,5)],np.float32)],axis=0)
        accepted=0
        for a in candidates:
            res=exact_step(env,state,a);calls+=1
            if res['feasible']:
                assert res['terminal'] and res['termination']=='end' and not res['truncated']
                add(dict(observations=obs,actions=a,rewards=[res['reward']],next_observations=res['next_observation'],terminals=[1]),case,'checked_endpoint_actions',dict(anchor=source));accepted+=1
        assert accepted;env.close()
    ks=list(entries);payload={k:np.asarray([entries[x][k] for x in ks],np.float32) for k in KEYS}
    payload['cases']=np.asarray([meta[x]['case'] for x in ks]);payload['existing_fit']=np.asarray([meta[x]['existing_fit'] for x in ks])
    np.savez_compressed(OUT/'success_coverage.npz',**payload);write(OUT/'success_metadata.json',[meta[x] for x in ks])
    # Temporal terminal probes are never sampled. Deduplicate exact (s,a).
    seen=set();hh=[]
    for row,case,p in hold:
        k=key(row['observations'],row['actions'])
        assert k not in entries and k not in oldkeys
        if k not in seen:seen.add(k);hh.append((row,case,p))
    hp={k:np.asarray([r[k] for r,c,p in hh],np.float32) for k in KEYS}
    hp['cases']=np.asarray([c for r,c,p in hh]);hp['proposals']=np.asarray([p for r,c,p in hh])
    np.savez_compressed(OUT/'later_success_probe.npz',**hp)
    # Exclude validation and later states from training, not just action duplicates.
    states={o.tobytes() for o in payload['observations']}
    for prefix in ['validation_prior','validation_online']:
        assert not any(o.tobytes() in states for o in old[prefix+'_observations'])
    assert not any(o.tobytes() in states for o in hp['observations'])
    lp=dict(np.load(BOUND/'later_probe.npz'));assert not any(o.tobytes() in states for o in lp['observations'])
    assert hashes=={p:sha(Path(p)) for p in hashes}
    report=dict(success_transitions=len(ks),unique_states=len(states),new_to_old_fit=int((~payload['existing_fit']).sum()),
        cases={c:int(np.sum(payload['cases']==c)) for c in sorted(set(payload['cases']))},
        endpoint_anchors=len(anchors),checker_calls=calls,unused_boundary_terminals_included=4,
        later_success_probe_rows=len(hh),later_success_cases={c:int(np.sum(hp['cases']==c)) for c in sorted(set(hp['cases']))},
        hashes=hashes,source_hashes_unchanged=True,heldout30_used=False,actor_updates=0,
        note='Success pool includes multiple actions per endpoint; action count is not independent state count. Existing0-40k training-install replay only. Exact DirectOnly endpoint actions preserve all original checks. Later40-60k successes only evaluation.')
    write(OUT/'data_report.json',report);print(json.dumps({k:v for k,v in report.items() if k!='hashes'}),flush=True)

if __name__=='__main__':main()
