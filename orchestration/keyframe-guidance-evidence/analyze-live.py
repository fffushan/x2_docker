from pathlib import Path
import csv,json,math,re,datetime
base=Path('/tmp/x2-keyframe-guidance-20261011T1648+0800'); live=base/'live'
logs=live/'logs/hardware_runs'; csvpath=next(logs.glob('samples*.csv'))
rows=list(csv.DictReader(csvpath.open())); d5=[r for r in rows if r['active_policy_identity']=='guided-vgk8-dropout50']
assert d5, 'No guided command samples'
events=[json.loads(l) for l in next(logs.glob('events*.jsonl')).read_text().splitlines()]
selection=[x for x in events if x['event']=='guidance_menu_select']; assert len(selection)==1 and 'member_id=vgk007' in selection[0]['detail']
endpoint=[x for x in events if x['event']=='guidance_endpoint_handover']; assert len(endpoint)==1
assert not [x for x in events if x['event']=='guidance_endpoint_handover_refused']
text=(live/'controller.log').read_text()
transfers=[]
for t,owner,generation in re.findall(r'\[INFO\] \[([0-9.]+)\].*ownership transferred: owner=(\w+) generation=(\d+)',text):
 if owner in {'standing','diffusion'}:transfers.append({'machine_epoch':t,'utc_plus_8':datetime.datetime.fromtimestamp(float(t),datetime.timezone(datetime.timedelta(hours=8))).isoformat(),'owner':owner,'generation':int(generation)})
assert [x['owner'] for x in transfers]==['standing','diffusion','standing']
assert 'bootstrap entered guided=1' in text and 'fail_console' not in (live/'summary.txt').read_text()
seqspan=int(d5[-1]['inference_seq'])-int(d5[0]['inference_seq']); timespan=float(d5[-1]['t_mono'])-float(d5[0]['t_mono'])
max_tilt=0
for r in d5:
 q=[float(r['quat_'+k]) for k in ['w','x','y','z']]; norm=sum(x*x for x in q); cos_tilt=1-2*(q[1]*q[1]+q[2]*q[2])/norm
 max_tilt=max(max_tilt,math.degrees(math.acos(max(-1,min(1,cos_tilt)))))
latches=[x for x in events if x['event']=='latch']
assert latches and all('operator_stop' in x['detail'] for x in latches)
assert latches[0]['t']>float(transfers[-1]['machine_epoch'])
assert 'CONTAINER_ABSENT' in (live/'container-removal.txt').read_text()
result={
 'validation':'PASS standing_to_guided_to_standing', 'nominal_guided_trials':1,
 'selected_reference':'vgk007','reference_frames':312,'picker_token':'r33',
 'selection_epoch':selection[0]['t'],'endpoint_event_epoch':endpoint[0]['t'],
 'ownership_transfers':transfers,
 'guided_ownership_seconds':float(transfers[-1]['machine_epoch'])-float(transfers[1]['machine_epoch']),
 'selection_to_guided_ownership_seconds':float(transfers[1]['machine_epoch'])-selection[0]['t'],
 'selection_to_return_to_standing_seconds':float(transfers[-1]['machine_epoch'])-selection[0]['t'],
 'evidence_rows':len(d5),'first_inference_seq':int(d5[0]['inference_seq']),'last_inference_seq':int(d5[-1]['inference_seq']),
 'accepted_command_span_rate_hz':seqspan/timespan,'rate_scope':'inference_seq span / sampled t_mono span; not CSV row rate or per-action interval measurement',
 'max_sampled_action_age_ms':max(float(r['action_age_us'])/1000 for r in d5),
 'max_sampled_tilt_degrees':max_tilt,
 'safety_latches':latches,'stop_reason':'guided_endpoint_standing',
 'fall_guard_triggered':False,'container_cleanup':'confirmed',
 'quality':'not assessed; one short rehearsal',
 'far_target_removal_scope':'Numerical/runtime tests and real worker one-target probe; live logs do not identify each target mask'
}
(base/'live-analysis.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
