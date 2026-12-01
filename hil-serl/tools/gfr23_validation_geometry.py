"""Read-only reconstruction of saved rejected proposals, without policy updates."""
import json
from pathlib import Path
import hashlib
import argparse
import numpy as np
import mujoco
from tools.gfr2_teacher import make_env
from tools.gfr3_demo_transitions import unpack_state
from tools.gfr1_train_direct_only import install_guards
from tools.gfr1_clearance_variants import pair_distances

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'outputs/gfr_native_critic_validation_diagnosis_20261128'

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--later',action='store_true');args=parser.parse_args()
    OUT.mkdir(exist_ok=True)
    dest=OUT/('geometry_later.json' if args.later else 'geometry_detailed.json')
    assert not dest.exists()
    source=ROOT/'outputs/gfr_native_hilserl_critic_qualification_20261128/candidate_states.json'
    records={r['case']:r for r in json.loads((ROOT/'outputs/gfr_shared_distill_gpu_20261126/dataset/train.json').read_text())['records']}
    if args.later:
        source=ROOT/'outputs/gfr_teacher_feedback_parallel_100k_gpu_20261128/teacher_run/seed_11/dynamic_teacher/worker_0.jsonl'
        rows=[]
        for line in source.open():
            row=json.loads(line)
            if row['event']=='transition' and 20000<row['proposal']<=40000 and not row['proposal_accepted']:rows.append(row)
    else:rows=json.loads(source.read_text())
    results=[];install_guards();env=None;case=None
    for row in rows:
        if case!=row['case']:
            if env is not None:env.close()
            case=row['case'];env=make_env(records[case])
        obs=unpack_state(env,row['state'])
        np.testing.assert_allclose(obs,row['observation'],atol=1e-6,rtol=0)
        c,_=env._candidate(env._x,env._q,env._path_state(env._u)[1],
            np.asarray(row['proposal_action'],np.float32)*env.r_max,1.,env._previous_n,structured=False)
        assert not c['feasible']
        violations=[]
        if c['qdot_max_rad_s']>env.qdot_max+2e-5:violations.append('joint_velocity')
        if c['joint_limit_margin_rad'] < -1e-9:violations.append('joint_position')
        if c['d_endpoint_m']<env.d_safe-1e-9:violations.append('endpoint_clearance')
        if c['d_swept_m']<env.d_safe-1e-9:violations.append('swept_clearance')
        if c['endpoint_contact'] or c['swept_contact']:violations.append('contact')
        assert violations
        distances=pair_distances(env.checker,c['x_next'],c['q_next'])
        i=int(np.argmin(distances));body=env.checker.clouds[i//len(env.checker.walls)][1]
        closest=mujoco.mj_id2name(env.checker.model,mujoco.mjtObj.mjOBJ_BODY,body)
        lo=env.lookup.joint_lower.ravel();hi=env.lookup.joint_upper.ravel()
        joint_violations=[]
        for j in range(14):
            if c['q_next'][j]<lo[j]-1e-9 or c['q_next'][j]>hi[j]+1e-9:
                joint_violations.append(dict(joint=('L' if j<7 else 'R')+str(j%7+1),
                    side='lower' if c['q_next'][j]<lo[j] else 'upper',
                    before_margin_rad=float(min(env._q[j]-lo[j],hi[j]-env._q[j])),
                    after_margin_rad=float(min(c['q_next'][j]-lo[j],hi[j]-c['q_next'][j]))))
        tc,_=env._candidate(env._x,env._q,env._path_state(env._u)[1],
            np.asarray(row['executed_action'],np.float32)*env.r_max,1.,env._previous_n,structured=False)
        assert tc['feasible']
        results.append(dict(proposal=row['proposal'],case=case,violations=violations,
            constraint_group='+'.join(k for k in ['joint_velocity','joint_position','clearance','contact']
                if (any('clearance' in v for v in violations) if k=='clearance' else k in violations)),
            endpoint_nearest_pair=f'{closest}/wall_{i%len(env.checker.walls)}',
            endpoint_clearance_margin_m=c['d_endpoint_m']-env.d_safe,
            swept_clearance_margin_m=c['d_swept_m']-env.d_safe,
            velocity_excess_rad_s=c['qdot_max_rad_s']-env.qdot_max,
            joint_margin_rad=c['joint_limit_margin_rad'],sigma=c['sigma_min_Aq'],
            joint_violations=joint_violations,
            teacher_direct_accepted=True,teacher_clearance_margin_m=tc['d_actual_m']-env.d_safe,
            teacher_joint_margin_rad=tc['joint_limit_margin_rad'],
            student_teacher_action_distance=float(np.linalg.norm(np.asarray(row['proposal_action'])-row['executed_action'])),
            progress=float(obs[39]),observation_max_error=float(np.max(np.abs(obs-row['observation'])))))
        if len(results)%100==0:print('reconstructed',len(results),flush=True)
    if env is not None:env.close()
    dest.write_text(json.dumps(dict(rows=results,actor_updates=0,critic_updates=0,
        all_original_rejections_reproduced=True,source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        note='Endpoint nearest pair is a geometric diagnostic, not necessarily the swept/contact cause.'),indent=2)+'\n')
    print('finished',len(results),flush=True)

if __name__=='__main__':main()
