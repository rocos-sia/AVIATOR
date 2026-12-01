"""Evaluate a frozen repaired selector on the same 12 already fixed train_05 noise streams."""
import json
import torch
from tools.gfr31_critic_return_probe import OUT,CHECKPOINT,FrozenSAC,install_guards,make_env,CollisionChecker,rollout,save,digest

def main():
    j=json.loads((OUT/'jobs.json').read_text())[8]
    p=json.loads((OUT/'confirmation_protocol.json').read_text())
    known=dict(zip(p['actions'],json.loads((OUT/'confirmation.json').read_text())))
    hashes=json.loads((OUT/'trained.json').read_text())['hashes']
    net=FrozenSAC(CHECKPOINT)
    install_guards();env=make_env(j['record']);audit=CollisionChecker(j['record']['true_model'])
    try:
        selected={}
        for name,h in hashes.items():
            assert digest(OUT/name)==h
            data=torch.load(OUT/name,map_location='cuda',weights_only=True)
            for k in ('q1','q2'):getattr(net,k).load_state_dict(data[k])
            index=int(net.values(j['obs'],j['actions']).min(1).argmax())
            if index not in known:
                known[index]=[rollout(env,j['state'],j['actions'][index],net,None,s,audit) for s in p['seeds']]
            assert not any(r['censored'] for r in known[index])
            selected[name]=index
        save(OUT/'frozen_selection_check.json',dict(choices=selected,runs=known,seeds=p['seeds']))
    finally:env.close()
if __name__=='__main__':main()
