"""Report completed T3 square trials from their recorded sessions and quality checks."""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
import re
from statistics import mean

EVENTS = {'pickup_retries': 'retry_pick', 'insertion_retries': 'retry_insert',
          'force_triggered_corrections': 'correction_demo'}


def read_attempt(directory):
    root = directory.resolve()
    session_path=root/'raw/session.json'
    init_file=root/'physics_initialization.json'
    init=json.loads(init_file.read_text()) if init_file.is_file() else None
    if init is not None and init['valid'] is False and not session_path.exists() and not (root/'quality.json').exists():
        engine=json.loads((root.parent/'engine.physics.json').read_text())
        if not engine['physics_log_clean'] or engine['child_exit_code']!=1 or (root/'error.log').exists():
            raise ValueError(f'invalid physics engine run: {root}')
        plan=init.get('schedule')
        if not plan or plan['task']!='T3':
            raise ValueError(f'no T3 schedule for failed initialization: {root}')
        return dict(trial=str(root),seed=plan['seed'],batch=plan['batch'],level=plan['tier'],
                    pocket=plan['pocket'],frames=0,duration_s=0.,accepted=False,passed=False,
                    initialization_failed=True,formal=init['formal'],reasons=[init['reason']],
                    contact_untrusted=False,scheduled={event:plan[key] for event,key in EVENTS.items()},
                    observed=None,errors={},lights={})
    session = json.loads(session_path.read_text())
    episode, = session['episodes']
    quality = json.loads((root/'quality.json').read_text())
    if episode['status'] != 'saved' or episode['quality'] != quality or not episode['frames']:
        raise ValueError(f'incomplete or inconsistent trial: {root}')
    rnd = episode['randomization']
    plan = rnd['schedule']
    if plan['task'] != 'T3' or rnd['seed'] != plan['seed'] or rnd['level'] != plan['tier']:
        raise ValueError(f'inconsistent square task schedule: {root}')
    if init is not None and init['valid'] is not True:
        raise ValueError(f'invalid physics initialization: {root}')
    accepted = quality['counted_as_accepted_demonstration']
    engine_file=root.parent/'engine.physics.json'
    if accepted and not engine_file.is_file():
        raise ValueError(f'missing physics engine result for accepted trial: {root}')
    if accepted or (root.name == 'trial' and engine_file.is_file()):
        engine=json.loads(engine_file.read_text())
        # The recorder returns 1 for a saved, physically unsuccessful episode.
        physical_failure=(not quality['passed'] and episode['outcome']=='failure'
                          and bool(quality['fail_reasons']) and not accepted)
        allowed_codes=(0,1) if physical_failure else (0,)
        if not engine['physics_log_clean'] or engine['child_exit_code'] not in allowed_codes or (root/'error.log').exists():
            raise ValueError(f'invalid physics engine run: {root}')
    passed = quality['passed']
    if ((accepted and (not passed or episode['outcome'] != 'success'))
        or (passed and episode['outcome'] == 'failure') or (not passed and episode['outcome'] != 'failure')):
        raise ValueError(f'inconsistent trial outcome: {root}')
    return dict(trial=str(root), seed=plan['seed'], batch=plan['batch'], level=plan['tier'],
                pocket=plan['pocket'], frames=episode['frames'], duration_s=episode['frames']/session['fps'],
                accepted=accepted, passed=passed, reasons=quality['fail_reasons'],
                formal=accepted or quality.get('trial_kind')=='formal_collection',
                contact_untrusted=quality.get('contact_untrusted',False),
                scheduled={event:plan[key] for event,key in EVENTS.items()},
                observed=quality.get('observed_behaviour'), errors=episode['errorInjection'], lights=rnd['lights'])


def failure_cause(reason):
    collision = re.fullmatch(r'(.+) at physics step [0-9]+',reason)
    if collision:
        return {
            'square peg intersects finger meshes':'finger_peg_mesh_intersection',
            'square stock intersects finger meshes':'finger_peg_mesh_intersection',
            'square holder intersects finger meshes':'finger_holder_mesh_intersection',
            'square peg intersects tray':'peg_tray_mesh_intersection',
        }.get(collision[1],reason)
    drift = re.fullmatch(r'square grip changed during (\w+): [0-9.]+ mm, [0-9.]+ deg',reason)
    if drift:
        return 'grip_drift_during_' + drift[1]
    return reason


def batch_quality(rows):
    formal=[row for row in rows if row.get('formal',row['accepted'])]
    seeds=len({row['seed'] for row in formal})
    attempts=len(formal)
    successful=sum(row['accepted'] for row in formal)
    failures=[row for row in formal if not row['passed']]
    causes=Counter(c for row in failures for c in {failure_cause(v) for v in row['reasons']})
    flagged=sum(bool(row.get('contact_untrusted')) for row in formal)
    reasons=[]
    status='incomplete'
    if seeds>=25:
        if 5*successful<4*attempts:
            reasons.append('success_rate')
        if failures and 2*max(causes.values(),default=0)>=len(failures):
            reasons.append('dominant_failure')
        if 10*flagged>attempts:
            reasons.append('contact_untrusted')
        status='stop_for_review' if reasons else 'ready_for_visual_review'
    return dict(status=status,scheduled_seeds=seeds,attempts=attempts,successful=successful,
                failures=len(failures),failure_causes=dict(causes),contact_untrusted=flagged,stop_reasons=reasons)


def summarize(rows):
    if len({r['trial'] for r in rows}) != len(rows):
        raise ValueError('duplicate trial directory')
    if len({r['batch'] for r in rows}) != 1:
        raise ValueError('select trials from one batch')
    accepted = [r for r in rows if r['accepted']]
    if len({r['seed'] for r in accepted}) != len(accepted):
        raise ValueError('duplicate accepted seed')
    failures = [r for r in rows if not r['passed']]
    causes = Counter(cause for row in failures for cause in {failure_cause(msg) for msg in row['reasons']})
    observed = {}
    coverage = {}
    for event in EVENTS:
        available = [r['observed'][event] for r in rows if r['observed'] and event in r['observed']]
        observed[event] = dict(episodes=len(available), with_event=sum(n > 0 for n in available))
        by_seed = dict(planned=[], confirmed=[], planned_without_event=[], unplanned_observed=[], missing_observation=[])
        for row in accepted:
            seed = row['seed']
            planned = row['scheduled'][event]
            count = (row['observed'] or {}).get(event)
            if planned:
                by_seed['planned'].append(seed)
            if count is None:
                by_seed['missing_observation'].append(seed)
            elif planned:
                by_seed['confirmed' if count > 0 else 'planned_without_event'].append(seed)
            elif count > 0:
                by_seed['unplanned_observed'].append(seed)
        coverage[event] = {key: sorted(seeds) for key,seeds in by_seed.items()}
    errors = defaultdict(list)
    for row in rows:
        for key, value in row['errors'].items():
            if key == 'seed' or isinstance(value,bool):
                continue
            if isinstance(value,(int,float)):
                errors[key].append(value)
            elif isinstance(value,list):
                for axis, v in enumerate(value):
                    errors[f'{key}[{axis}]'].append(v)
    durations=[r['duration_s'] for r in rows if r['frames']>0]
    return dict(batch=rows[0]['batch'], attempts=len(rows), frames=sum(r['frames'] for r in rows),
                unique_seeds=len({r['seed'] for r in rows}), passed_trials=len(rows)-len(failures),
                failures=len(failures), accepted=len(accepted), initialization_failures=sum(r.get('initialization_failed',False) for r in rows),
                mean_duration_s=mean(durations) if durations else None,
                tiers_attempted=dict(Counter(r['level'] for r in rows)), tiers_accepted=dict(Counter(r['level'] for r in accepted)),
                failure_causes=dict(causes), observed=observed, accepted_event_coverage=coverage,
                scheduled={event:sum(r['scheduled'][event] for r in rows) for event in EVENTS},
                error_ranges={k:dict(min=min(v),max=max(v),samples=len(v)) for k,v in errors.items()},
                trials=rows,batch_quality=batch_quality(rows))


def markdown(report):
    n = report['attempts']
    lines = [f"# 方轴插装批次 {report['batch']} 试次统计", '',
             f"共 {n} 次试验，涉及 {report['unique_seeds']} 个种子、{report['frames']} 帧。"
             f"通过 {report['passed_trials']}/{n} 次，失败 {report['failures']}/{n} 次，正式计数 {report['accepted']} 条。"]
    if report.get('initialization_failures'):
        lines[-1]+=f"其中复位阶段失败 {report['initialization_failures']} 次。"
    if report['mean_duration_s'] is not None:
        lines[-1]+=f"平均录制时长 {report['mean_duration_s']:.2f} s。"
    lines.append('')
    check=report['batch_quality']
    if check['attempts']:
        labels={'success_rate':'正式成功率低于 80%','dominant_failure':'同一原因涉及至少半数失败试次',
                'contact_untrusted':'标记接触不可信的试次超过 10%'}
        state={'incomplete':'批次未录齐','stop_for_review':'暂停并检查','ready_for_visual_review':'等待关键帧人工抽查'}[check['status']]
        detail='，'.join(labels[key] for key in check['stop_reasons'])
        lines.extend([f"正式采集涉及 {check['scheduled_seeds']}/25 个种子，成功 {check['successful']}/{check['attempts']} 次，"
                    f"标记接触不可信 {check['contact_untrusted']}/{check['attempts']} 次。{state}。"+(detail+'。' if detail else ''),''])
    lines.extend(['| 档位 | 试次 | 正式计数 |','|---|---:|---:|'])
    for tier,count in sorted(report['tiers_attempted'].items()):
        lines.append(f"| L{tier} | {count} | {report['tiers_accepted'].get(tier,0)} |")
    lines.extend(['','| 失败原因 | 涉及失败试次 |','|---|---:|'])
    for cause,count in sorted(report['failure_causes'].items()):
        lines.append(f"| {cause} | {count}/{report['failures']} |")
    lines.extend(['','| 动作 | 计划条数 / 试次 | 实测发生条数 / 有观测记录的试次 |','|---|---:|---:|'])
    for event,label in zip(EVENTS,('重新夹取','重新插入','接触触发纠偏')):
        obs=report['observed'][event]
        rate=f"{obs['with_event']}/{obs['episodes']}" if obs['episodes'] else '缺少观测记录'
        lines.append(f"| {label} | {report['scheduled'][event]}/{n} | {rate} |")
    if report['accepted'] and 'accepted_event_coverage' in report:
        lines.extend(['','| 正式成功示范 | 按计划实际发生 / 计划条数 | 计划外实际发生 | 缺少动作观测 |',
                      '|---|---:|---:|---:|'])
        for event,label in zip(EVENTS,('重新夹取','重新插入','接触触发纠偏')):
            c = report['accepted_event_coverage'][event]
            rate = f"{len(c['confirmed'])}/{len(c['planned'])}" if c['planned'] else '无计划'
            lines.append(f"| {label} | {rate} | {len(c['unplanned_observed'])} | {len(c['missing_observation'])} |")
    lines.extend(['','| 误差参数 | 最小值 | 最大值 | 有记录的试次 |','|---|---:|---:|---:|'])
    for key,bounds in sorted(report['error_ranges'].items()):
        lines.append(f"| {key} | {bounds['min']:g} | {bounds['max']:g} | {bounds['samples']} |")
    return '\n'.join(lines)+'\n'


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('trials',type=Path,nargs='+')
    args=parser.parse_args()
    report=summarize([read_attempt(path) for path in args.trials])
    args.out.mkdir(parents=True,exist_ok=False)
    (args.out/'report.json').write_text(json.dumps(report,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
    (args.out/'report.md').write_text(markdown(report))
    if report['batch_quality']['status']=='stop_for_review':
        raise SystemExit('Batch stopped for review. See '+str(args.out/'report.md'))
