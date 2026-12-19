"""Audited offline teacher continuations near frozen 60k training refusals."""
import argparse
import gc
import json
from pathlib import Path

import numpy as np

from tools.audit_static_collision import CollisionChecker
from tools.gfr1_clearance_variants import use_projector
from tools.gfr1_remount_evaluate import dump, sha
from tools.gfr2_teacher import choose_teacher, make_env
from tools.gfr3_demo_transitions import pack_state, unpack_state
from tools.gfr4_common import require_memory_limit
from tools.gfr11_critic_repair import single_step
from tools.gfr14_prepare_critic_data import read_npz
from tools.gfr17_joint_margin_data import records

HORIZON=128
LEAD=36


def main(a):
    require_memory_limit()
    a.output.mkdir(parents=True,exist_ok=False)
    baseline=a.repair/'baseline'
    training=[b for b in json.loads((baseline/'episodes.json').read_text())
              if b['case'].startswith('train_') and b['termination']=='direct_rejected']
    repository=records(a)
    inputs=[baseline/(row['case'].replace('/','__')+'.npz') for row in training]
    hashes={str(p):sha(p) for p in inputs+[baseline/'episodes.json',Path(__file__)]}
    dump(a.output/'protocol.json',dict(frozen_inputs=hashes,horizon=HORIZON,
        starts='Training installations only; 36 steps before the verified 60k refusal.',
        execution='Offline deterministic teacher proposes once for execution. The proposed action is replayed through DirectOnly and independently audited.',
        return_semantics='Training data off-policy to 60k. Preserved rewards and true terminal flags; no early termination label at the sample cap or absence of a proposal.',
        actor_updates=0,critic_updates=0))
    report=[]
    for row,path in zip(training,inputs):
        case=row['case']
        rec=repository[case]
        d=read_npz(path,('states','observations'))
        f=max(0,len(d['states'])-1-LEAD)
        obs=[];actions=[];rewards=[];terminals=[];successor=[];states=[];successor_states=[]
        env=make_env(rec)
        audit=CollisionChecker(rec['true_model'])
        stop='capped'
        try:
            current=unpack_state(env,d['states'][f])
            np.testing.assert_allclose(current,d['observations'][f],atol=1e-5,rtol=0.)
            with use_projector('combined'):
                for step in range(HORIZON):
                    action,_=choose_teacher(env,step)
                    if action is None:
                        stop='no_feasible_teacher_proposal'
                        break
                    state=pack_state(env)
                    nxt,r,terminal,info,passed=single_step(env,audit,action)
                    assert passed
                    obs.append(current);actions.append(action);rewards.append(r);terminals.append(terminal)
                    states.append(state);successor.append(nxt);successor_states.append(pack_state(env))
                    current=nxt
                    if terminal:
                        assert info['termination']=='end'
                        stop='success'
                        break
        finally:
            env.close()
            del env,audit
            gc.collect()
        np.savez_compressed(a.output/path.name,observations=np.asarray(obs,np.float32),
            actions=np.asarray(actions,np.float32),rewards=np.asarray(rewards,np.float32),
            terminals=np.asarray(terminals,bool),next_observations=np.asarray(successor,np.float32),
            states=np.asarray(states),next_states=np.asarray(successor_states))
        result=dict(case=case,start=f,transitions=len(obs),original_accepted=len(d['states'])-1-f,
                    terminal_transitions=sum(terminals),stop=stop,executed_audits=len(obs))
        report.append(result)
        dump(a.output/'cases.json',report)
        print(json.dumps(result),flush=True)
    assert all(sha(p)==h for p,h in hashes.items())
    dump(a.output/'status.json',dict(phase='completed',cases=len(report),
        transitions=sum(r['transitions'] for r in report),successes=sum(r['stop']=='success' for r in report),
        crossed_old_boundary=sum(r['transitions']>r['original_accepted'] for r in report),
        actor_updates=0,critic_updates=0))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('source','coverage','repair','output'):
        p.add_argument('--'+name,type=Path,required=True)
    main(p.parse_args())
