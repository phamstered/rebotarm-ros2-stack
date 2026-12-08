#!/usr/bin/env python3
"""Standalone direct-topic six-axis automatic hand-eye capture (no Controller/MoveIt)."""
import argparse
import base64
import html
import json
import os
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
from geometry import ArmModel, angle, detect, fit, joint_candidates, joint_path, matrix, quality, solve, same_camera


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


def report(directory, status, samples, attempts, result=None):
    metrics=''
    if result:
        for key,label in [('training','训练'),('validation','独立复验')]:
            m=result[key]
            metrics+=f'<div class="metric">{label}<strong>{m["translation_max_m"]*1000:.2f} mm / {m["rotation_max_deg"]:.2f}°</strong>最大偏差</div>'
        metrics+='<pre>link6 ← camera optical\n'+np.array2string(np.array(result['transform']).reshape(4,4),precision=6)+'</pre>'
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
<h1>ROS 2 自动手眼标定报告</h1><p class="status">{html.escape(status)}</p><div class="cards"><div class="metric">有效采样<strong>{len(samples)} / 30</strong>24 训练 + 6 独立复验</div><div class="metric">控制<strong>POS_VEL · 6 轴</strong>独立 100 Hz ROS Topic 发送</div>{metrics}</div>
<p>未使用上位机、ros2_control Controller 或 MoveIt。目标为 URDF 内缩 0.01 rad 范围；运动插值速度 ≤ 0.1 rad/s，电机速度上限 0.2 rad/s。候选围绕保存起点，前三轴偏移 ≤ 0.12 rad，后三轴 ≤ 0.35 rad，末端位置偏移 ≤ 45 mm。仅做关节限位与视野预测，不包含碰撞规划。</p>
<p>有效样本：至少 70% 角点、整板边界余量 ≥ 2.5%、覆盖率 ≥ 3%、重投影 RMS ≤ 0.8 px；运动停稳后使用图像时刻 TF。验收：训练及独立复验最大偏差 ≤ 5 mm / 2°。结果未写入生产 TF。</p>
<p><a href="dataset.json">原始数据</a> · <a href="plan.json">候选姿态</a> · <a href="events.jsonl">执行事件</a> · <a href="owner.jsonl">发送与固件反馈</a></p>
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
        for key in ('image','annotated'):
            source=(previous/s[key]).resolve();target_path=(directory/s[key]).resolve()
            if not source.is_relative_to(previous/'images') or not target_path.is_relative_to(directory.resolve()/'images'):
                raise ValueError('Invalid saved image path')
            shutil.copy2(source,target_path)
        result.append(s)
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('owner-socket','config','origin','seed-dataset','urdf','output'): parser.add_argument('--'+name,required=True)
    parser.add_argument('--armed',action='store_true',required=True)
    parser.add_argument('--resume-samples',help='Import accepted samples only into a new run; never replay prior commands')
    args=parser.parse_args(); directory=Path(args.output)
    directory.mkdir(parents=True,exist_ok=True)
    # No replay after partial motion; start a new run directory explicitly.
    with (directory/'started').open('x') as f: f.write(str(time.time()))
    (directory/'images').mkdir(exist_ok=True)
    event_file=(directory/'events.jsonl').open('a',buffering=1)
    def event(kind,**kw):
        row=dict(event=kind,time=time.time(),**kw)
        event_file.write(json.dumps(row,ensure_ascii=False,allow_nan=False)+'\n');print(json.dumps(row,ensure_ascii=False),flush=True)
    config=json.loads(Path(args.config).read_text());board=config['board'];context=config['context']
    seed=json.loads(Path(args.seed_dataset).read_text()); saved=json.loads(Path(args.origin).read_text())
    if seed['context']!=context or seed['board']!=board: raise ValueError('Seed dataset context/board differs')
    eye=fit([s for s in seed['samples'] if s['role']=='training'])
    model=ArmModel(args.urdf); names=saved['joints']['names']; positions=saved['joints']['positions']
    target=[positions[names.index(f'joint{i}')] for i in range(1,7)]
    samples=[];attempts=[];owner=None;result=None
    if args.resume_samples:
        samples=import_samples(args.resume_samples,directory,config)
        event('import_samples',count=len(samples),source=args.resume_samples,motion_replayed=False)
    dataset=dict(version=1,board=board,context=context,source_key=config['source_key'],samples=samples)
    def checkpoint(status):
        save(directory/'dataset.json',dataset);save(directory/'attempts.json',attempts)
        report(directory,status,samples,attempts,result)
    try:
        checkpoint('准备恢复保存的标定起点')
        owner=Owner(args.owner_socket); event('start',origin=target,owner=owner.status())
        owner.move(target,event);owner.hold()
        c,image=capture(context); d,annotated=detect(board,c,image); quality(board,d)
        same_camera(seed['samples'][0]['capture'],c)
        for saved_sample in samples: same_camera(saved_sample['capture'],c)
        cv2.imwrite(str(directory/'origin.png'),image);cv2.imwrite(str(directory/'origin-detected.png'),annotated)
        save(directory/'origin.json',dict(capture=c,detection=d,requested_joints=target))
        current=[c['joints']['positions'][c['joints']['names'].index(f'joint{i}')] for i in range(1,7)]
        pool=joint_candidates(model,current,board,c,d,eye);save(directory/'plan.json',pool)
        event('plan',candidates=len(pool),origin=current)
        # View prediction uses only a seed X. Fit/validation below use new poses exclusively.
        for index,candidate in enumerate(pool):
            if len(samples)==30: break
            if any(angle(matrix(s['capture']['robot']),matrix(candidate['robot']))<np.deg2rad(5.5) for s in samples):
                attempts.append(dict(candidate=index+1,accepted=False,reason='Already covered by accepted orientation; no motion'))
                continue
            checkpoint(f'执行候选 {index+1}/{len(pool)}，已采 {len(samples)}/30')
            owner.move(candidate['joints'],event);owner.hold()
            try:
                for capture_attempt in range(2):
                    try:
                        capture_data,image=capture(context);break
                    except RuntimeError as exc:
                        owner.status()
                        if not str(exc).startswith('Arm must remain stopped'): raise
                        if capture_attempt==1: raise ValueError(str(exc))
                        event('waiting_stable_capture',candidate=index+1)
                detection,annotated=detect(board,capture_data,image);quality(board,detection)
                try: same_camera(c,capture_data)
                except ValueError as exc: raise RuntimeError(str(exc))
                for old in samples:
                    if old['capture']['stamp_ns']==capture_data['stamp_ns']: raise RuntimeError('Duplicate image')
                    if angle(matrix(old['capture']['robot']),matrix(capture_data['robot']))<np.deg2rad(5):
                        raise ValueError('Measured orientation too close to an accepted sample')
                number=len(samples)+1; filename=f'images/{number:02d}.png'; ann=f'images/{number:02d}-corners.png'
                cv2.imwrite(str(directory/filename),image);cv2.imwrite(str(directory/ann),annotated)
                # Interspersed holdout roles fixed by acceptance index, never optimized by result.
                role='validation' if number%5==0 else 'training'
                samples.append(dict(id=str(uuid.uuid4()),role=role,capture=capture_data,detection=detection,image=filename,annotated=ann))
                attempts.append(dict(candidate=index+1,accepted=True,sample=number));event('sample',number=number,role=role,detection={k:v for k,v in detection.items() if k!='target'})
            except ValueError as exc:
                attempts.append(dict(candidate=index+1,accepted=False,reason=str(exc)));event('sample_rejected',candidate=index+1,reason=str(exc))
            checkpoint(f'采样中：{len(samples)}/30')
        if len(samples)!=30: raise RuntimeError(f'Candidate pool exhausted with {len(samples)}/30 usable samples')
        owner.send({'op':'hold'});result=solve(samples);save(directory/'result.json',result)
        checkpoint('30 点采样完成，独立复验通过' if result['validated'] else '30 点采样完成，独立复验未通过；外参不可作为已验收结果')
        event('finished',validated=result['validated'],training=result['training'],validation=result['validation'])
    except BaseException as exc:
        event('stopped',reason=str(exc));checkpoint('任务停止：'+str(exc)+'。已保留全部采样，未自动 DISABLE。')
        raise
    finally:
        if owner: owner.close()


if __name__=='__main__': main()
