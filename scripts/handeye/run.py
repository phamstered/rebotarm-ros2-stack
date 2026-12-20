#!/usr/bin/env python3
"""Standalone direct-topic six-axis automatic hand-eye capture (no Controller/MoveIt)."""
import argparse
import base64
import html
import json
from pathlib import Path
import socket
import shutil
import subprocess
import sys
import threading
import time
import uuid

import cv2
import numpy as np
from capture import validate_config
from external import (ExternalChecks, arm_joints, check_capture, check_origin,
                      check_rigid_board, planning_eye, restrict_to_owner, validate_setup)
from geometry import (ArmModel, angle, detect, fit, joint_candidates, joint_path,
                      matrix, quality, same_camera, solve)


def save(path, value):
    temporary=path.with_suffix(path.suffix+'.tmp')
    temporary.write_text(json.dumps(value,ensure_ascii=False,allow_nan=False,indent=2))
    temporary.replace(path)


class Owner:
    def __init__(self, path):
        self.socket=socket.socket(socket.AF_UNIX,socket.SOCK_STREAM);self.socket.connect(path)
        self.lock=threading.Lock();self.latest=None;self.received=0.;self.failure=None;self.closed=False
        threading.Thread(target=self.receive,daemon=True).start()
        threading.Thread(target=self.heartbeat,daemon=True).start()
        end=time.monotonic()+12
        while time.monotonic()<end:
            if self.failure or (self.latest and (self.latest['ready'] or self.latest['error'])): break
            time.sleep(.05)
        self.status()

    def send(self, value):
        with self.lock: self.socket.sendall((json.dumps(value,allow_nan=False)+'\n').encode())

    def heartbeat(self):
        while not self.closed:
            try: self.send({'op':'touch'})
            except OSError as e: self.failure=str(e);return
            time.sleep(.25)

    def receive(self):
        try:
            with self.socket.makefile('r') as stream:
                for line in stream:
                    self.latest=json.loads(line);self.received=time.monotonic()
                self.failure='Motor owner disconnected'
        except Exception as e: self.failure=str(e)

    def status(self):
        s=self.latest
        if self.failure or s is None or time.monotonic()-self.received>.6:
            raise RuntimeError(self.failure or 'Motor owner feedback unavailable/stale')
        if s['error'] or s['fault'] or not s['ready']:
            raise RuntimeError('Motor owner not ready: '+str(s))
        return s

    def move(self, target, event):
        s=self.status(); points=joint_path(s['position'],target)
        command=str(uuid.uuid4());self.send(dict(op='trajectory',id=command,points=points))
        event('move',id=command,target=target,duration=points[-1]['time'])
        end=time.monotonic()+points[-1]['time']+20; settled=None; accepted=False
        while time.monotonic()<end:
            s=self.status()
            if s['id']==command:
                accepted=True
                if s['phase'] not in ('moving','target_hold'): raise RuntimeError('Motion interrupted: '+str(s))
                error=max(abs(a-b) for a,b in zip(s['position'],target))
                if s['phase']=='target_hold' and error<=.03:
                    if settled is None: settled=time.monotonic()
                    if time.monotonic()-settled>.8:
                        event('arrived',id=command,max_position_error=error,owner=s);return
                else: settled=None
            elif time.monotonic()>end-points[-1]['time']-17 and not accepted:
                raise RuntimeError('Trajectory not accepted within 3 seconds')
            time.sleep(.05)
        raise RuntimeError('Motor target did not settle in time')

    def hold(self):
        self.send({'op':'hold'})
        end=time.monotonic()+3
        while time.monotonic()<end:
            s=self.status()
            if s['phase']=='hold' and s['mode']==0: return
            time.sleep(.05)
        raise RuntimeError('HOLD feedback not confirmed')

    def close(self):
        try: self.send({'op':'hold'})
        except OSError: pass
        self.closed=True
        try: self.socket.shutdown(socket.SHUT_RDWR)
        except OSError: pass
        self.socket.close()


def capture(context):
    config=dict(context,mode='capture')
    result=subprocess.run([sys.executable,str(Path(__file__).with_name('capture.py')),json.dumps(config)],
                          capture_output=True,text=True,timeout=20)
    try: envelope=json.loads(result.stdout)
    except ValueError: raise RuntimeError('Capture failed: '+result.stderr[-1500:])
    if result.returncode or not envelope.get('ok'): raise RuntimeError(envelope.get('error',result.stderr[-1500:]))
    c=envelope['result']; image=cv2.imdecode(np.frombuffer(base64.b64decode(c.pop('image_png')),np.uint8),cv2.IMREAD_COLOR)
    if image is None: raise RuntimeError('Image decode failed')
    return c,image


def report(directory, status, samples, attempts, result=None, *, context, preflight=False):
    external = context['mode'] == 'eye_to_hand'
    title = '眼在手外 · D435i' if external else '眼在手内 · 腕部相机'
    control = ('只读预检<strong>无运动</strong>未连接电机发送进程' if preflight else
               '控制<strong>POS_VEL · 6 轴</strong>独立 100 Hz ROS Topic 发送')
    parent = context['base_frame'] if external else context['eef_frame']
    reference = context['eef_frame'] if external else context['base_frame']
    frames = html.escape(f"{parent} ← {context['sensor_frame']} · 用 {reference} ← 标定板 复验")
    links = ' · '.join(
        f'<a href="{name}">{label}</a>' for name, label in (
            ('origin-detected.png', '起点检测图'), ('dataset.json', '原始数据'),
            ('bootstrap.json', '初始候选'), ('plan.json', '候选姿态'),
            ('events.jsonl', '执行事件'), ('owner.jsonl', '发送与固件反馈'))
        if (directory / name).is_file())
    metrics=''
    if result:
        for key,label in [('training','训练'),('validation','独立复验')]:
            m=result[key]
            metrics+=f'<div class="metric">{label}<strong>{m["translation_max_m"]*1000:.2f} mm / {m["rotation_max_deg"]:.2f}°</strong>最大偏差</div>'
        for field, frame in [('transform', 'sensor_frame'), ('body_transform', 'camera_body_frame')]:
            label = html.escape(f"{parent} ← {context[frame]}")
            values = np.array2string(matrix(result[field]), precision=6)
            metrics += f'<pre>{label}（平移单位 m）\n{values}</pre>'
        metrics += '<a href="result.json">下载求解结果</a>'
    rows=[]; role_index={'training':0,'validation':0}
    for i,sample in enumerate(samples):
        role=sample['role']; index=role_index[role];role_index[role]+=1
        residual='—'
        if result:
            residual=f"{result[role]['translation_m'][index]*1000:.2f} mm / {result[role]['rotation_deg'][index]:.2f}°"
        d=sample['detection'];image=html.escape(sample['image'],quote=True);annotation=html.escape(sample['annotated'],quote=True)
        rows.append(f'<tr><td>{i+1}</td><td>{"训练" if role=="training" else "独立复验"}</td><td>{d["corners"]}</td><td>{d["rms_px"]:.3f} px</td><td>{100*d["coverage"]:.1f}%</td><td>{residual}</td><td><a href="{image}"><img src="{annotation}" width="240" loading="lazy"></a></td></tr>')
    rows=''.join(rows)
    timing='';owner_file=directory/'owner.jsonl'
    if owner_file.exists():
        states=[]
        for line in owner_file.read_text().splitlines():
            try:
                record=json.loads(line)
                if record.get('event')=='status': states.append(record)
            except ValueError: pass  # The active writer may be between writes.
        if len(states)>1:
            first,last=states[0],states[-1];seconds=last['time']-first['time']
            hz=(last['sent']-first['sent'])/seconds if seconds>0 else 0
            timing=f"<p>电机发送进程观测：{seconds:.1f} 秒，{last['sent']-first['sent']:,} 帧，平均 {hz:.2f} Hz，最大间隔 {max(x['max_gap'] for x in states)*1000:.2f} ms；末次故障码 {last['fault']}，使能掩码 {last['enabled']}，模式 {last['mode']}（0=HOLD，1=TRACK）。</p>"
    imported=[]
    if (directory/'events.jsonl').exists():
        for line in (directory/'events.jsonl').read_text().splitlines():
            try:
                e=json.loads(line)
                if e.get('event')=='import_samples':imported.append(e['count'])
            except ValueError: pass
    if imported: timing+=f'<p>已续接同一相机配置的 {sum(imported)} 个有效新样本；只导入数据，没有重放旧运动。</p>'
    failures=''.join(f'<li>候选 {a["candidate"]}：{html.escape(a["reason"])}</li>' for a in attempts if not a['accepted'])
    body=f'''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>ROS 2 自动手眼标定报告</title>
<style>body{{background:#091a22;color:#dcebee;font:16px/1.7 system-ui;max-width:1200px;margin:32px auto;padding:24px}}h1,strong{{color:#78d9cb}}.cards{{display:flex;gap:20px;flex-wrap:wrap}}.metric{{padding:18px;background:#13303b;border-radius:12px}}strong{{display:block;font-size:28px}}table{{width:100%;border-collapse:collapse}}td,th{{text-align:left;padding:12px;border-bottom:1px solid #35505a}}img{{max-width:100%;border-radius:8px}}a{{color:#78d9cb}}pre{{overflow:auto}}.status{{padding:18px;background:#20323b}}</style>
<h1>ROS 2 自动手眼标定报告 · {title}</h1><p>{frames}</p><p class="status">{html.escape(status)}</p><div class="cards"><div class="metric">有效采样<strong>{len(samples)} / 30</strong>24 训练 + 6 独立复验</div><div class="metric">{control}</div>{metrics}</div>
<p>未使用上位机、ros2_control Controller 或 MoveIt。目标为 URDF 内缩 0.01 rad 范围；运动插值速度 ≤ 0.1 rad/s，电机速度上限 0.2 rad/s。候选围绕保存起点，前三轴偏移 ≤ 0.12 rad，后三轴 ≤ 0.35 rad，末端位置偏移 ≤ 45 mm。仅做关节限位与视野预测，不包含碰撞规划。</p>
<p>有效样本：至少 70% 角点、整板边界余量 ≥ 2.5%、覆盖率 ≥ 3%、重投影 RMS ≤ 0.8 px；运动停稳后使用图像时刻 TF。验收：训练及独立复验最大偏差 ≤ 5 mm / 2°。结果未写入生产 TF。</p>
<p>{links}</p>
{timing}<h2>逐点记录</h2><table><tr><th>#</th><th>用途</th><th>角点</th><th>RMS</th><th>覆盖率</th><th>外参残差</th><th>图像</th></tr>{rows}</table><h2>拒绝记录</h2><ul>{failures or '<li>无</li>'}</ul></html>'''
    temporary=directory/'report.html.tmp';temporary.write_text(body);temporary.replace(directory/'report.html')


def import_samples(previous, directory, config):
    previous=Path(previous).resolve();old=json.loads((previous/'dataset.json').read_text())
    board=config['board'];context=config['context']
    if old['board']!=board or old['context']!=context or old['source_key']!=config['source_key']:
        raise ValueError('Resume samples belong to another camera/board/context')
    if len(old['samples'])>=30: raise ValueError('Previous run already has 30 samples')
    result=[]
    for i,s in enumerate(old['samples']):
        quality(board,s['detection'])
        matrix(s['capture']['robot']);matrix(s['detection']['target'])
        if s['role']!=('validation' if (i+1)%5==0 else 'training'): raise ValueError('Holdout roles changed')
        if context['mode'] == 'eye_to_hand':
            for accepted in result:
                if (s['capture']['stamp_ns'] == accepted['capture']['stamp_ns'] or
                        angle(matrix(s['capture']['robot']),
                              matrix(accepted['capture']['robot'])) < np.deg2rad(5)):
                    raise ValueError('Duplicate or near-identical external resume sample')
        for key in ('image','annotated'):
            source=(previous/s[key]).resolve();target_path=(directory/s[key]).resolve()
            if not source.is_relative_to(previous/'images') or not target_path.is_relative_to(directory.resolve()/'images'):
                raise ValueError('Invalid saved image path')
            shutil.copy2(source,target_path)
        result.append(s)
    return result


def solve_result(samples, context):
    mode = context['mode']
    result = solve(samples, mode)
    body_from_sensor = matrix(samples[0]['capture']['body_to_sensor'])
    body = matrix(result['transform']) @ np.linalg.inv(body_from_sensor)
    external = mode == 'eye_to_hand'
    result.update(method='PARK', translation_unit='m',
                  parent_frame=context['base_frame' if external else 'eef_frame'],
                  optical_frame=context['sensor_frame'],
                  camera_body_frame=context['camera_body_frame'],
                  body_transform=body.flatten().tolist(),
                  reference_frame=context['eef_frame' if external else 'base_frame'])
    return result


def write_images(directory, filename, image, annotation, annotated):
    if not cv2.imwrite(str(directory / filename), image) or not cv2.imwrite(
            str(directory / annotation), annotated):
        raise RuntimeError('Could not save calibration images')


def stopped_image(context, owner, event, index):
    for attempt in range(2):
        try:
            return capture(context)
        except RuntimeError as exc:
            owner.status()
            if not str(exc).startswith('Arm must remain stopped'):
                raise
            if attempt == 1:
                raise ValueError(str(exc)) from exc
            event('waiting_stable_capture', candidate=index)


def collect_pose(index, candidate, owner, event, directory, dataset, origin, checks, eye):
    context, board, samples = dataset['context'], dataset['board'], dataset['samples']
    for old in samples:
        if angle(matrix(old['capture']['robot']), matrix(candidate['robot'])) < np.deg2rad(5.5):
            return 'Already covered by accepted orientation; no motion'
    if checks:
        checks.before_move(owner.status(), candidate['joints'])
    owner.move(candidate['joints'], event)
    owner.hold()
    try:
        c, image = stopped_image(context, owner, event, index)
    except ValueError as exc:
        if checks:
            raise
        return str(exc)
    owner.status()
    same_camera(origin['capture'], c)
    if c['stamp_ns'] == origin['capture']['stamp_ns'] or any(
            old['capture']['stamp_ns'] == c['stamp_ns'] for old in samples):
        raise RuntimeError('Duplicate image')
    try:
        detection, annotated = detect(board, c, image)
        quality(board, detection)
    except ValueError as exc:
        # With a board on the arm, loss of visibility can mean it has moved.
        if checks:
            raise RuntimeError('External board observation failed: ' + str(exc)) from exc
        return str(exc)
    if checks:
        checks.observed(c, detection, owner.status(), candidate['joints'], eye)
    if any(angle(matrix(old['capture']['robot']), matrix(c['robot'])) < np.deg2rad(5)
           for old in samples):
        return 'Measured orientation too close to an accepted sample'
    number = len(samples) + 1
    filename, ann = f'images/{number:02d}.png', f'images/{number:02d}-corners.png'
    write_images(directory, filename, image, ann, annotated)
    role = 'validation' if number % 5 == 0 else 'training'
    samples.append(dict(id=str(uuid.uuid4()), role=role, capture=c, detection=detection,
                        image=filename, annotated=ann))
    event('sample', number=number, role=role,
          detection={k: v for k, v in detection.items() if k != 'target'})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('config', 'urdf', 'output'):
        parser.add_argument('--' + name, required=True)
    parser.add_argument('--owner-socket')
    parser.add_argument('--origin', help='Saved wrist start or external pose to verify without restoring')
    parser.add_argument('--seed-dataset', help='Same setup, for predicting visibility only')
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument('--armed', action='store_true', help='Allow real six-axis motion')
    action.add_argument('--preflight', action='store_true', help='Read-only external start and view check')
    parser.add_argument('--resume-samples', help='Import accepted samples only, never replay commands')
    args = parser.parse_args()
    config = json.loads(Path(args.config).read_text())
    board, context = config['board'], config['context']
    model = ArmModel(args.urdf)
    validate_config(dict(context, mode='capture'))
    validate_setup(config, model)
    mode = context['mode']
    external = mode == 'eye_to_hand'
    if args.armed and not args.owner_socket:
        parser.error('--armed requires --owner-socket')
    if args.preflight and (not external or args.owner_socket or args.resume_samples):
        parser.error('--preflight is a read-only external check without owner or resume')
    if not external and not (args.origin and args.seed_dataset):
        parser.error('Wrist calibration requires --origin and --seed-dataset')
    saved = json.loads(Path(args.origin).read_text()) if args.origin else None
    seed = json.loads(Path(args.seed_dataset).read_text()) if args.seed_dataset else None
    if seed is not None:
        if seed['context'] != context or seed['board'] != board or (
                external and seed['source_key'] != config['source_key']):
            raise ValueError('Seed dataset belongs to another robot, camera or board')
        if not seed['samples']:
            raise ValueError('Empty seed dataset')
    eye = None
    if not external:
        eye = fit([s for s in seed['samples'] if s['role'] == 'training'], mode)

    directory = Path(args.output)
    directory.mkdir(parents=True, exist_ok=True)
    # Never replay a started directory, even when a run was interrupted.
    with (directory / 'started').open('x') as marker:
        marker.write(str(time.time()))
    (directory / 'images').mkdir(exist_ok=True)
    attempts, samples = [], []
    dataset = dict(version=1, board=board, context=context, source_key=config['source_key'], samples=samples)
    result = owner = None

    def event(kind, **kw):
        row = json.dumps(dict(event=kind, time=time.time(), **kw), ensure_ascii=False, allow_nan=False)
        with (directory / 'events.jsonl').open('a') as log:
            log.write(row + '\n')
        print(row, flush=True)

    def checkpoint(status):
        save(directory / 'dataset.json', dataset)
        save(directory / 'attempts.json', attempts)
        report(directory, status, samples, attempts, result, context=context, preflight=args.preflight)

    try:
        if args.resume_samples:
            samples.extend(import_samples(args.resume_samples, directory, config))
            event('import_samples', count=len(samples), source=args.resume_samples, motion_replayed=False)
        save(directory / 'config.json', config)
        checkpoint('检查外置相机和当前停稳姿态' if external else '准备恢复保存的标定起点')
        if args.armed:
            owner = Owner(args.owner_socket)
            event('start', mode=mode, owner=owner.status())
            if external:
                restrict_to_owner(model, owner.status())
            else:
                owner.move(arm_joints(saved.get('capture', saved)), event)
            owner.hold()

        c, image = capture(context)
        d, annotated = detect(board, c, image)
        quality(board, d)
        origin = dict(capture=c, detection=d, config=config)
        checks = None
        if external:
            current = check_capture(model, c, owner.status() if owner else None)
            check_origin(saved, origin)
            checks = ExternalChecks(model, origin)
        else:
            current = arm_joints(c)
            origin['requested_joints'] = arm_joints(saved.get('capture', saved))
        for sample in (seed['samples'] if seed else []) + samples:
            same_camera(sample['capture'], c)
        if external:
            if seed:
                eye = planning_eye(seed['samples'], origin)
            elif len(samples) >= 10:
                eye = planning_eye(samples, origin)
            for sample in samples:
                check_rigid_board(origin, sample, eye)
        write_images(directory, 'origin.png', image, 'origin-detected.png', annotated)
        save(directory / 'origin.json', origin)
        save(directory / 'limits.json', [model.lower, model.upper])

        def stage(initial):
            pool = joint_candidates(model, current, board, c, d, eye, mode,
                                    board_reach_m=config.get('board_reach_m'))
            name = 'bootstrap' if initial else 'plan'
            save(directory / (name + '.json'), pool)
            event(name, candidates=len(pool), origin=current)
            if args.preflight:
                checkpoint('只读预检通过，已保存起点和候选姿态。未连接电机发送进程。')
                return
            count = 10 if initial else 30
            for candidate in pool:
                if len(samples) >= count:
                    break
                index = len(attempts) + 1
                checkpoint(f'{"初始估计" if initial else "自动采样"} · 候选 {index}，已采 {len(samples)}/30')
                reason = collect_pose(index, candidate, owner, event, directory, dataset, origin,
                                      checks, eye)
                if reason:
                    attempts.append(dict(candidate=index, accepted=False, reason=reason))
                    event('sample_rejected', candidate=index, reason=reason)
                else:
                    attempts.append(dict(candidate=index, accepted=True, sample=len(samples)))
                checkpoint(f'采样中 · {len(samples)}/30')
            if len(samples) < count:
                raise RuntimeError(f'Candidate pool exhausted with {len(samples)}/{count} usable samples')

        if eye is None:
            stage(True)
            if args.preflight:
                return
            # The first 10 accepted poses have 8 training samples. Do not pass
            # the two withheld board observations into the planning estimate.
            eye = planning_eye(samples, origin)
        stage(False)
        if args.preflight:
            return
        owner.hold()
        result = solve_result(samples, context)
        status = owner.status()
        if checks:
            check_capture(model, checks.last, status)
        save(directory / 'result.json', result)
        checkpoint('30 点采样完成，独立复验通过' if result['validated'] else
                   '30 点采样完成，独立复验未通过，外参不可作为已验收结果')
        event('finished', validated=result['validated'], training=result['training'],
              validation=result['validation'])
    except BaseException as exc:
        event('stopped', reason=str(exc))
        checkpoint('任务停止 · ' + str(exc) + '。已保留采样，未自动 DISABLE。')
        raise
    finally:
        if owner:
            owner.close()


if __name__ == '__main__':
    main()
