"""Independent confirmation of a prespecified action comparison on a short suffix."""
import json
from tools.gfr31_critic_return_probe import OUT,CHECKPOINT,FrozenSAC,install_guards,make_env,CollisionChecker,rollout,save

def main():
    j=json.loads((OUT/'jobs.json').read_text())[8]
    assert (j['case'],j['kind'])==('train_05/traj_0001','ordinary')
    net=FrozenSAC(CHECKPOINT);install_guards();env=make_env(j['record'])
    audit=CollisionChecker(j['record']['true_model'])
    try:
        pairs=[0,2]
        seeds=list(range(3151,3163))
        save(OUT/'confirmation_protocol.json',dict(job=8,actions=pairs,seeds=seeds,
            selection='new four-seed diagnostic suggested 2 rather than original top Q 0. Fix this contrast before independent repeat. '
            'Confirmation if mean return gain >=0.5 and >2 paired standard errors. No re-selection on confirmation. '
            'Case 05 is a development confirmation; only 07/trajectory 1 is distinct from this confirmation for repair evaluation.'))
        assert net.values(j['obs'],j['actions']).min(1).argmax()==pairs[0]
        runs=[[rollout(env,j['state'],j['actions'][i],net,None,s,audit) for s in seeds] for i in pairs]
        assert not any(r['censored'] for g in runs for r in g) and net.unchanged()
        save(OUT/'confirmation.json',runs)
    finally:env.close()
if __name__=='__main__':main()
