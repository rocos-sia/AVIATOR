"""User-requested paired100k scratch experiment, evaluation every20k.

HIL-SERL-style reward-only TD backup, mean-Q Actor, two critic updates per
Actor update, and 50:50 prior/online replay. This is a state-based PyTorch
adaptation, not a reproduction of the official visual robot experiments.
Teacher actions are replayed through the unchanged DirectOnly environment.
Rejected student transitions and teacher continuations are separate branches.
"""
import argparse
import copy
from functools import partial
import json
import os
from pathlib import Path
import time
import traceback

import gymnasium as gym
import numpy as np
import torch
from torch.nn import functional as F
from stable_baselines3.common.vec_env import DummyVecEnv

from tools.gfr1_remount_evaluate import ROOT, dump, sha
from tools.gfr1_train_direct_only import install_guards
from tools.gfr1_clearance_variants import use_projector
from tools.gfr2_teacher import make_env, choose_teacher
from tools.gfr2_train_shared_bc import cuda_device, run_case
from tools.gfr3_demo_transitions import pack_state, unpack_state
from tools.gfr3_sac import SAC, GaussianActor, Critic, OnlineReplay, GAMMA
from tools.gfr3_train_sac_demo import fingerprint, terminal_transition
from tools.gfr4_common import require_memory_limit
from tools.gfr15_critic_alignment import exact_step
from tools.audit_static_collision import CollisionChecker

SOURCE = ROOT/'outputs/gfr_shared_distill_gpu_20261126'
DEMOS = ROOT/'outputs/gfr_sac_demo_paired_gpu_20261126/demonstrations'
EXCLUDED = {'train_00/traj_0001', 'train_01/traj_0001',
            'train_06/traj_0000', 'train_06/traj_0001',
            'train_07/traj_0000', 'train_07/traj_0001'}
KEYS = ('observations', 'actions', 'rewards', 'next_observations', 'terminals')


def records():
    train = json.loads((SOURCE/'dataset/train.json').read_text())['records']
    development = json.loads((SOURCE/'dataset/development.json').read_text())['records']
    return [r for r in train if r['case'] not in EXCLUDED], development


class ScratchSAC(SAC):
    """No checkpoint reads: new parameters, optimizers, temperature and RNG."""
    def __init__(self, mean, scale, seed):
        self.device = cuda_device()
        torch.manual_seed(seed)
        self.actor = GaussianActor(mean, scale).to(self.device)
        torch.manual_seed(seed+1000)
        self.q1 = Critic(mean, scale).to(self.device)
        self.q2 = Critic(mean, scale).to(self.device)
        self.target1 = copy.deepcopy(self.q1).requires_grad_(False)
        self.target2 = copy.deepcopy(self.q2).requires_grad_(False)
        self.actor_opt = torch.optim.Adam(self.actor.parameters(), lr=3e-4)
        self.q_opt = torch.optim.Adam(list(self.q1.parameters())+list(self.q2.parameters()), lr=3e-4)
        self.log_alpha = torch.tensor(np.log(.01), dtype=torch.float32, device=self.device, requires_grad=True)
        self.alpha_opt = torch.optim.Adam([self.log_alpha], lr=3e-4)
        self.updates = 0
        self.critic_warmup_updates = 0
        self.critic_updates = 0
        torch.manual_seed(seed+2000)
        torch.cuda.manual_seed_all(seed+2000)

    def update_hil(self, batch, actor_update):
        obs, action, reward, nxt, terminal = batch
        with torch.no_grad():
            future, _ = self.actor.sample(nxt)
            target = reward+GAMMA*(1-terminal)*torch.minimum(self.target1(nxt, future), self.target2(nxt, future))
            ended = terminal.bool()
            if ended.any():
                torch.testing.assert_close(target[ended], reward[ended], rtol=0, atol=0)
        q1, q2 = self.q1(obs, action), self.q2(obs, action)
        loss = .5*(F.mse_loss(q1, target)+F.mse_loss(q2, target))
        if not torch.isfinite(loss):
            raise FloatingPointError('Nonfinite critic loss')
        self.q_opt.zero_grad(set_to_none=True)
        loss.backward()
        torch.nn.utils.clip_grad_norm_(list(self.q1.parameters())+list(self.q2.parameters()), 10.)
        self.q_opt.step()
        self.critic_updates += 1
        info = dict(critic_loss=float(loss.detach()), target_mean=float(target.mean()),
                    q_mean=float((q1.mean()+q2.mean()).detach()/2))
        if actor_update:
            self.q1.requires_grad_(False); self.q2.requires_grad_(False)
            a, lp = self.actor.sample(obs)
            q = .5*(self.q1(obs, a)+self.q2(obs, a))
            policy_loss = (self.log_alpha.exp().detach()*lp-q).mean()
            if not torch.isfinite(policy_loss):
                raise FloatingPointError('Nonfinite actor loss')
            self.actor_opt.zero_grad(set_to_none=True)
            policy_loss.backward()
            torch.nn.utils.clip_grad_norm_(self.actor.parameters(), 1.)
            self.actor_opt.step()
            self.q1.requires_grad_(True); self.q2.requires_grad_(True)
            # Target entropy = -action_dim/2 = -1. No BC loss.
            alpha_loss = -(self.log_alpha*(lp.detach()-1.)).mean()
            self.alpha_opt.zero_grad(set_to_none=True)
            alpha_loss.backward(); self.alpha_opt.step()
            with torch.no_grad():
                self.log_alpha.clamp_(np.log(1e-5), np.log(.1))
            self.updates += 1
            info.update(actor_loss=float(policy_loss.detach()), alpha=float(self.log_alpha.exp().detach()))
        with torch.no_grad():
            for live, target_net in ((self.q1, self.target1), (self.q2, self.target2)):
                for p, t in zip(live.parameters(), target_net.parameters()):
                    t.lerp_(p, .005)
        return info


class FeedbackEnv(gym.Env):
    """A teacher replaces behavior, not the action stored for the student."""
    def __init__(self, assigned, output, rank, feedback):
        self.records = assigned
        self.models = sorted({r['model'] for r in assigned})
        self.env = make_env(assigned[0])
        self.env._model_records = assigned
        self.observation_space = self.env.observation_space
        self.action_space = self.env.action_space
        self.feedback = feedback
        self.rank = rank
        self.count = 0
        self.interventions = 0
        self.rng = np.random.default_rng(11+rank)
        self.audit = None
        self.audit_model = None
        self.log = (Path(output)/f'worker_{rank}.jsonl').open('x', buffering=1)

    def reset(self, *, seed=None, options=None):
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        model = self.models[(self.count//256) % len(self.models)]
        indices = [i for i, r in enumerate(self.records) if r['model'] == model]
        index = int(self.rng.choice(indices))
        self.record = self.records[index]
        obs, info = self.env.reset(seed=seed, options={'trajectory_index':index})
        if self.audit_model != self.record['true_model']:
            self.audit_model = self.record['true_model']
            self.audit = CollisionChecker(self.audit_model)
        self.episode_interventions = 0
        self.episode_steps = 0
        self.log.write(json.dumps(dict(event='reset', case=self.record['case'], proposal=self.count))+'\n')
        return obs, info

    def step(self, action):
        action = np.asarray(action, np.float32)
        state = pack_state(self.env)
        before = self.env.last_policy_observation.copy()
        started = time.perf_counter()
        result = exact_step(self.env, state, action, self.audit)
        rejected = not result['feasible']
        shadow = None
        executed = action
        teacher_info = None
        intervened = False
        teacher_seconds = 0.
        if rejected and self.feedback:
            rejected_result = result
            unpack_state(self.env, state)
            t = time.perf_counter()
            with use_projector('combined'):
                replacement, teacher_info = choose_teacher(self.env, self.count, force_search=True)
            teacher_seconds = time.perf_counter()-t
            if replacement is not None:
                executed = np.asarray(replacement, np.float32)
                result = exact_step(self.env, state, executed, self.audit)
                if not result['feasible']:
                    raise AssertionError('Teacher action did not directly replay')
                np.testing.assert_allclose(result['next_observation'][33:35], executed, atol=1e-6, rtol=0)
                assert result['next_state'][47] == 1.
                assert np.all(result['next_state'][48:51] == 0.)
                self.interventions += 1
                if self.interventions <= 16:
                    repeat = exact_step(self.env, state, executed, self.audit)
                    np.testing.assert_allclose(repeat['next_state'], result['next_state'], rtol=0, atol=1e-12)
                    assert repeat['reward'] == result['reward']
                shadow = dict(observations=before.tolist(), actions=action.tolist(),
                    rewards=rejected_result['reward'], next_observations=rejected_result['next_observation'].tolist(),
                    terminals=1.)
                intervened = True
                self.episode_interventions += 1
            else:
                # Restore the actual rejected branch, including its terminal observation.
                result = exact_step(self.env, state, action)
        self.count += 1
        self.episode_steps += 1
        info = dict(proposal_accepted=not rejected, accepted=result['feasible'],
            executed_action=executed, intervention=intervened, shadow_rejection=shadow,
            teacher_no_action=bool(rejected and self.feedback and not intervened),
            teacher_evaluations=0 if teacher_info is None else teacher_info['evaluations'],
            teacher_seconds=teacher_seconds, case=self.record['case'], termination=result['termination'],
            progress=float(self.env._u/max(len(self.env._traj['x'])-1,1)),
            assisted_completion=bool(result['termination']=='end' and self.episode_interventions),
            unassisted_completion=bool(result['termination']=='end' and not self.episode_interventions))
        if rejected or self.count % 200 == 0:
            self.log.write(json.dumps(dict(event='transition', proposal=self.count, case=self.record['case'],
                state=state.tolist(), observation=before.tolist(), proposal_action=action.tolist(),
                proposal_accepted=not rejected, executed_action=executed.tolist(), teacher=teacher_info,
                intervention=intervened, reward=result['reward'], terminal=result['terminal'],
                next_state=result['next_state'].tolist(), next_observation=result['next_observation'].tolist(),
                elapsed_s=time.perf_counter()-started))+'\n')
        if result['terminal'] or result['truncated']:
            self.log.write(json.dumps(dict(event='episode_end', case=self.record['case'], steps=self.episode_steps,
                interventions=self.episode_interventions, termination=result['termination'], progress=info['progress']))+'\n')
        return result['next_observation'], result['reward'], result['terminal'], result['truncated'], info

    def close(self):
        self.log.close()
        self.env.close()

    def snapshot(self):
        return dict(case=self.record['case'], state=pack_state(self.env).tolist(),
            proposals=self.count, interventions=self.interventions,
            episode_interventions=self.episode_interventions, episode_steps=self.episode_steps,
            reset_rng=self.rng.bit_generator.state,
            environment_rng=self.env.np_random.bit_generator.state)


def worker(assigned, output, rank, feedback):
    install_guards()
    return FeedbackEnv(assigned, output, rank, feedback)


def preflight(train, out):
    """Counterfactual rejection, exact teacher replay, and clean feedback."""
    install_guards()
    checks = []
    for record in train:
        file = DEMOS/(record['case'].replace('/', '__')+'.npz')
        with np.load(file) as data:
            ids = np.flatnonzero(data['critical'])
            if not len(ids): ids = np.arange(len(data['states']))
            frames = np.unique(ids[np.linspace(0, len(ids)-1, min(8,len(ids))).astype(int)])
            states = data['states'][frames].copy()
        env = make_env(record)
        audit = CollisionChecker(record['true_model'])
        found = False
        try:
            for frame, state in zip(frames, states):
                for action in ([-1,-1], [-1,1], [1,-1], [1,1], [0,0]):
                    rejected = exact_step(env, state, action, audit)
                    if rejected['feasible']: continue
                    unpack_state(env, state)
                    with use_projector('combined'):
                        teacher, diag = choose_teacher(env, int(frame), force_search=True)
                    if teacher is None: continue
                    accepted = exact_step(env, state, teacher, audit)
                    replayed = exact_step(env, state, teacher, audit)
                    assert accepted['feasible'] and rejected['terminal']
                    np.testing.assert_allclose(accepted['next_state'], replayed['next_state'], rtol=0, atol=1e-12)
                    assert accepted['reward'] == replayed['reward']
                    assert np.all(accepted['next_state'][48:51] == 0.)
                    np.testing.assert_allclose(accepted['next_observation'][33:35], teacher, atol=1e-6, rtol=0)
                    checks.append(dict(case=record['case'], frame=int(frame), rejected_action=action,
                        rejection_reward=rejected['reward'], teacher_action=teacher.tolist(),
                        teacher_reward=accepted['reward'], teacher_checks=diag['evaluations'], passed=True))
                    found = True
                    break
                if found: break
        finally:
            env.close()
            del env, audit
            import gc
            gc.collect()
    result = dict(passed=len(checks)>=6, cases_checked=len(train), successful_branch_checks=len(checks), checks=checks)
    dump(out/'transition_preflight.json', result)
    return result


def append(replay, obs, action, reward, nxt, terminal):
    replay.add(np.asarray(obs)[None], np.asarray(action)[None], [reward], np.asarray(nxt)[None], [terminal])


def load_prior(files, device, capacity, seed):
    replay = OnlineReplay(capacity, device, seed)
    for file in files:
        with np.load(file) as data:
            replay.add(*(data[k] for k in KEYS))
    return replay


def value_snapshot(learner, prior, online):
    result = {}
    for label, replay in [('prior',prior), ('online',online)]:
        for kind, selected in [('reject', (replay.arrays[4][:replay.size,0]==1)&(replay.arrays[2][:replay.size,0]<-9)),
                               ('success', (replay.arrays[4][:replay.size,0]==1)&(replay.arrays[2][:replay.size,0]>0))]:
            ids = np.flatnonzero(selected)
            if not len(ids): continue
            ids = ids[np.linspace(0,len(ids)-1,min(512,len(ids))).astype(int)]
            with torch.no_grad():
                x,a,y = [torch.as_tensor(replay.arrays[k][ids], device=learner.device) for k in (0,1,2)]
                q = torch.minimum(learner.q1(x,a), learner.q2(x,a))
            result[label+'_'+kind] = dict(n=len(ids), mae=float((q-y).abs().mean()),
                                          prediction_mean=float(q.mean()), target_mean=float(y.mean()))
    return result


def evaluate_serial(selected, checkpoint, output):
    """Avoid a fourth heavyweight Python process; preserve training RNG."""
    import gc
    output.mkdir(exist_ok=False)
    before = sha(checkpoint)
    rows = []
    gc.collect()
    with torch.random.fork_rng(devices=[0]):
        for record in selected:
            rows.append(run_case(record, checkpoint, output, dagger=False))
            dump(output/'episodes.json', rows)
            gc.collect()
    assert before == sha(checkpoint)
    dump(output/'gate.json', dict(cases=len(rows), completed=sum(r['completed'] for r in rows),
        passed=all(r['completed'] for r in rows), checkpoint_sha256=before,
        dagger=False, inference_device='cuda:0', training_rng_restored=True))
    return rows


def train_arm(root, train, development, files, mean, scale, seed, arm, steps, smoke=False, eval_interval=20000):
    out = root/f'seed_{seed}'/arm
    out.mkdir(parents=True, exist_ok=False)
    learner = ScratchSAC(mean, scale, seed)
    initial = {name:fingerprint(getattr(learner,name)) for name in ('actor','q1','q2')}
    dump(out/'initialization.json', dict(seed=seed, checkpoint_loaded=False, fingerprints=initial,
        optimizer_entries=[len(o.state) for o in (learner.actor_opt,learner.q_opt,learner.alpha_opt)]))
    total_demos = 0
    for f in files:
        with np.load(f) as d: total_demos += len(d['actions'])
    prior = load_prior(files, learner.device, total_demos+steps+16, seed+31)
    online = OnlineReplay(2*steps+16, learner.device, seed+32)
    models = sorted({r['model'] for r in train})
    workers = 1
    factories = [partial(worker, [r for r in train if r['model'] in models[i::workers]], str(out), i,
                         arm=='dynamic_teacher') for i in range(workers)]
    env = DummyVecEnv(factories)
    env.seed(seed)
    obs = env.reset()
    counters = dict(proposals=0, proposal_rejections=0, interventions=0, teacher_no_action=0,
        teacher_candidate_checks=0, teacher_seconds=0., shadow_rejections=0,
        assisted_training_completions=0, unassisted_training_completions=0)
    started = time.perf_counter()
    evaluations = []
    schedule = {steps} if smoke else {0,steps,*range(eval_interval,steps+1,eval_interval)}
    def status(phase, **kw):
        row = dict(phase=phase, arm=arm, seed=seed, **counters, actor_updates=learner.updates,
            critic_updates=learner.critic_updates, elapsed_s=time.perf_counter()-started, **kw)
        dump(out/'status.json', row)
        dump(root/'status.json', dict(execution_completed=False, **row))
    def checkpoint_eval():
        n = counters['proposals']
        learner.export(out/f'actor_{n:06d}.pt')
        learner.save(out/f'sac_{n:06d}.pt', n)
        if n:
            np.savez_compressed(out/f'replay_{n:06d}.npz', **{
                label+'_'+k:v[:replay.size]
                for label,replay in [('prior',prior),('online',online)]
                for k,v in zip(KEYS,replay.arrays)})
            dump(out/f'continuation_{n:06d}.json',dict(environment=env.env_method('snapshot'),
                prior_rng=prior.rng.bit_generator.state, online_rng=online.rng.bit_generator.state,
                prior_position=prior.position,online_position=online.position,counters=counters,
                critic_updates=learner.critic_updates,scope='saved state; exact-resume implementation not yet validated'))
        status('independent_full_trajectory_evaluation')
        selected = train[:1] if smoke else train+development
        rows = evaluate_serial(selected, out/f'actor_{n:06d}.pt', out/f'evaluation_{n:06d}')
        if any(r['termination']=='exception' or r.get('audit_violations') for r in rows):
            raise RuntimeError('Independent evaluation instrumentation/audit failure')
        report = dict(proposals=n, cases=len(rows), completed=sum(r['completed'] for r in rows),
            rows=rows, terminal_calibration=value_snapshot(learner,prior,online))
        evaluations.append(report)
        dump(out/'evaluations.json', evaluations)
        print(json.dumps(dict(event='evaluation', seed=seed, arm=arm, proposals=n,
                             cases=len(rows), completed=report['completed'])), flush=True)
    try:
        if 0 in schedule: checkpoint_eval()
        with (out/'learning.jsonl').open('x', buffering=1) as log:
            while counters['proposals'] < steps:
                actions = learner.predict(obs)
                nxt, rewards, dones, infos = env.step(actions)
                successor, terminal = terminal_transition(nxt,dones,infos)
                for i,info in enumerate(infos):
                    executed = info['executed_action']
                    append(online,obs[i],executed,rewards[i],successor[i],terminal[i])
                    if info['intervention']:
                        append(prior,obs[i],executed,rewards[i],successor[i],terminal[i])
                        shadow = info['shadow_rejection']
                        append(online,*(shadow[k] for k in KEYS))
                        counters['shadow_rejections'] += 1
                    counters['proposal_rejections'] += int(not info['proposal_accepted'])
                    counters['interventions'] += int(info['intervention'])
                    counters['teacher_no_action'] += int(info['teacher_no_action'])
                    counters['teacher_candidate_checks'] += info['teacher_evaluations']
                    counters['teacher_seconds'] += info['teacher_seconds']
                    counters['assisted_training_completions'] += int(info['assisted_completion'])
                    counters['unassisted_training_completions'] += int(info['unassisted_completion'])
                obs = nxt
                counters['proposals'] += workers
                # Matched update budget per student proposal, not per extra teacher row.
                for _ in range(workers):
                    for critic_index in range(2):
                        p,o = prior.sample(128),online.sample(128)
                        batch = tuple(torch.cat((a,b)) for a,b in zip(p,o))
                        metrics = learner.update_hil(batch, actor_update=critic_index==1)
                if counters['proposals'] % 250 == 0 or counters['proposals']==steps:
                    status('training', device=str(learner.device), gpu_allocated_bytes=torch.cuda.memory_allocated(), **metrics)
                    log.write(json.dumps(dict(**counters, elapsed_s=time.perf_counter()-started, **metrics))+'\n')
                if counters['proposals'] in schedule: checkpoint_eval()
        for name,replay in [('online',online),('prior',prior)]:
            np.savez_compressed(out/f'{name}_replay.npz', **{k:v[:replay.size] for k,v in zip(KEYS,replay.arrays)})
        dump(out/'result.json', dict(execution_completed=True, initial=initial, **counters,
            actor_updates=learner.updates, critic_updates=learner.critic_updates,
            final_completed=evaluations[-1]['completed'], elapsed_s=time.perf_counter()-started))
        status('finished')
        return evaluations[-1], initial
    finally:
        env.close()


def compare(a,b):
    aa = {r['case']:r for r in a['rows']};bb = {r['case']:r for r in b['rows']}
    assert aa.keys()==bb.keys()
    rows = [dict(case=c, baseline_completed=aa[c]['completed'], teacher_completed=bb[c]['completed'],
        baseline_progress=aa[c]['progress'], teacher_progress=bb[c]['progress']) for c in sorted(aa)]
    lost = [r['case'] for r in rows if r['baseline_completed'] and not r['teacher_completed']]
    gained = [r['case'] for r in rows if r['teacher_completed'] and not r['baseline_completed']]
    return dict(passed=bool(gained) and not lost, gained=gained, lost=lost,
                baseline_completed=a['completed'], teacher_completed=b['completed'], rows=rows,
                interpretation='final paired comparison; not a mid-training stop or held-out generalization claim')


def run(args):
    require_memory_limit()
    out = args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    train, development = records()
    files = [DEMOS/(r['case'].replace('/','__')+'.npz') for r in train]
    observations = []
    for file in files:
        with np.load(file) as d: observations.append(d['observations'].copy())
    x = np.concatenate(observations)
    mean = x.mean(0);scale = np.maximum(x.std(0),.05)
    dependencies = [Path(__file__).resolve(), *[Path(__file__).with_name(n) for n in (
        'gfr3_sac.py','gfr2_teacher.py','gfr2_shared_env.py','gfr1_direct_only_env.py',
        'gfr3_demo_transitions.py','gfr15_critic_alignment.py','gfr2_train_shared_bc.py',
        'gfr1_clearance_variants.py','gfr1_remount_evaluate.py')]]
    sources = {str(p):sha(p) for p in files+dependencies+[SOURCE/'dataset/train.json',SOURCE/'dataset/development.json']}
    dump(out/'protocol.json',dict(seeds=args.seeds, steps_per_arm=args.steps,
        evaluation_interval=args.eval_interval,smoke=args.smoke,
        initialization='all learned parameters/optimizers/temperature from scratch; normalization from selected initial demonstrations only',
        old_checkpoint_loaded=False, training_cases=[r['case'] for r in train], development_cases=[r['case'] for r in development],
        excluded_cases=sorted(EXCLUDED), heldout30_evaluated=False, heldout_installations_evaluated=False,
        algorithm='PyTorch state-based HIL-SERL-style adaptation, not official visual implementation',
        architectures='original 128-state/2-action 256x256 ReLU Actor; twin 256x256 LayerNorm ReLU Critics',
        backup_entropy=False, actor_q='mean of twins', critic_target_q='min of targets',bc_weight=0,
        gamma=GAMMA,tau=.005,learning_rates=3e-4,target_entropy=-1,initial_alpha=.01,alpha_bounds=[1e-5,.1],
        actor_log_std_initial=-3,actor_log_std_bounds=[-5,1],critic_actor_update_ratio=2,batch_size=256,
        replay='50% uniform prior (initial demos plus executed teacher transitions),50% uniform online; actual interventions in both; rejected student branch additionally online',
        budget='same student proposals and gradient updates; extra teacher/checker calls and extra replay rows reported, not equal data acquisition cost',
        starts='original full-task resets only; no curriculum, no demo-state resets',
        environment_workers=1,evaluation='serial in learner process; CUDA inference; avoids extra heavyweight processes',
        feedback='only on actual student DirectOnly rejection; restore complete pre-rejection state; teacher QP/search; beta1 direct float32 replay',
        teacher_flag='metadata only; policy history records actual action; no protective intervention flag',
        evaluator='single deterministic Actor, original DirectOnly checker, rejection terminates, full trajectories, independent accepted-motion audit',
        final_benefit_criterion='>=1 gained full-task completion, zero lost vs matched baseline; assessed only after100k, not an early stopping rule',
        stop='preflight/instrumentation/nonfinite/audit failure immediately; no performance early stop before user-requested100k',
        five_ms='integration/reference only, not deployment deadline',sources=sources))
    dump(out/'status.json',dict(phase='transition_preflight',execution_completed=False))
    gate = preflight(train,out)
    if not gate['passed']:
        dump(out/'status.json',dict(phase='stopped_transition_preflight',execution_completed=True,passed=False));return
    comparisons=[]
    for seed in args.seeds:
        a,ai = train_arm(out,train,development,files,mean,scale,seed,'fixed_demo',args.steps,args.smoke,args.eval_interval)
        b,bi = train_arm(out,train,development,files,mean,scale,seed,'dynamic_teacher',args.steps,args.smoke,args.eval_interval)
        assert ai==bi, 'Paired initialization differs'
        verdict=compare(a,b);verdict['seed']=seed;comparisons.append(verdict)
        dump(out/'paired_results.json',comparisons)
    assert all(sha(p)==h for p,h in sources.items()), 'Frozen input/source changed'
    passed = not args.smoke and all(r['passed'] for r in comparisons)
    result=dict(execution_completed=True,passed=passed,smoke=args.smoke,seeds_completed=len(comparisons),
        heldout_evaluated=False,phase='smoke_finished' if args.smoke else 'paired_100k_finished',
        interpretation='No claim of superiority over original60k; these two arms differ only in dynamic teacher experience. No deployment qualification.')
    dump(out/'gate.json',result);dump(out/'status.json',result)
    from tools.gfr17_feedback_report import summarize
    summarize(out)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--steps',type=int,default=100000)
    p.add_argument('--eval-interval',type=int,default=20000)
    p.add_argument('--seeds',type=int,nargs='+',default=[11])
    p.add_argument('--smoke',action='store_true')
    args=p.parse_args()
    if args.steps%2 or args.steps<2:raise ValueError('Even positive step budget required')
    if args.eval_interval<1:raise ValueError('Positive evaluation interval required')
    try:run(args)
    except Exception:
        if args.output.exists():dump(args.output/'error.json',dict(traceback=traceback.format_exc()))
        raise
