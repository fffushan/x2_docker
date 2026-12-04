#!/usr/bin/env python3
"""Bounded robot-only Ctrl+C observation. No controller or launcher changes."""
import os, sys, json, time, signal, select, pty, termios, subprocess, pathlib, traceback, hashlib
from datetime import datetime, timezone, timedelta

ROOT = pathlib.Path('/home/agi/xyfff/x2_policy_deploy')
RELEASE = ROOT / 'releases/x2-policy-d5-hardware-observe-20261012-1543'
RUN = ROOT / 'diagnostics' / ('ctrlc-fixed-' + datetime.now(timezone(timedelta(hours=8))).strftime('%Y%m%dT%H%M%S+0800'))
BURST = '--burst' in sys.argv[1:]
RUN.mkdir(parents=True, exist_ok=False)
AUTH = sys.stdin.readline().rstrip('\n')
start = time.monotonic()
master = None
launcher = None
shell = None
controller = None
identity = {}
launcher_status = None
result = {'run_dir': str(RUN), 'mode': 'observe-only', 'release': str(RELEASE), 'burst': BURST,
          'emergency_cleanup_used': False}
transcript = open(RUN / 'terminal.log', 'wb', buffering=0)

def event(name, **fields):
    item = {'event': name, 'elapsed_s': round(time.monotonic()-start, 3),
            'time_plus08': datetime.now(timezone(timedelta(hours=8))).isoformat(), **fields}
    with open(RUN / 'harness.jsonl', 'a') as f: f.write(json.dumps(item)+'\n')
    print(json.dumps(item), flush=True)

def alive(p):
    try:
        text = pathlib.Path('/proc/%d/stat' % p).read_text()
        return text.split(') ', 1)[1].split()[0] != 'Z'
    except (FileNotFoundError, ProcessLookupError): return False

def controllers():
    found = []
    binary = str(RELEASE / 'install/lib/x2_rl_deploy_controller/x2_rl_deploy_controller')
    for d in pathlib.Path('/proc').iterdir():
        if not d.name.isdigit(): continue
        try:
            args = (d/'cmdline').read_bytes().split(b'\0')
            if args and args[0].decode(errors='replace') == binary: found.append(int(d.name))
        except (FileNotFoundError, ProcessLookupError, PermissionError): pass
    return found

def record_identity(p):
    text = pathlib.Path('/proc/%d/stat' % p).read_text().split(') ',1)[1].split()
    identity[p] = text[19]  # starttime is field 22

def owned_alive(p):
    if not p or not alive(p): return False
    try: return pathlib.Path('/proc/%d/stat'%p).read_text().split(') ',1)[1].split()[19] == identity[p]
    except (KeyError, FileNotFoundError, ProcessLookupError): return False

def snapshot(p, label):
    d=pathlib.Path('/proc/%d'%p)
    if not d.exists(): event(label,pid=p,state='gone'); return
    out=[]
    for name in ['status','stat','wchan','cmdline','maps']:
        try:
            data=(d/name).read_bytes()
            (RUN/('%s-%d-%s.txt'%(label,p,name))).write_bytes(data)
        except (OSError,PermissionError) as e: out.append(str(e))
    try:
        tasks=sorted((d/'task').iterdir())
    except (FileNotFoundError, ProcessLookupError):
        event(label,pid=p,state='exited_during_snapshot')
        return
    for t in tasks:
        try:
            text=(t/'status').read_text()
            out.append({'tid':int(t.name),'comm':(t/'comm').read_text().strip(),
                        'wchan':(t/'wchan').read_text().strip(),
                        'signals':[s for s in text.splitlines() if s.startswith(('SigBlk:','SigIgn:','SigCgt:'))]})
        except (OSError,PermissionError): pass
    (RUN/('%s-%d-threads.json'%(label,p))).write_text(json.dumps(out,indent=2))
    fd={}
    for n in ['0','1','2']:
        try: fd[n]=os.readlink(d/'fd'/n)
        except OSError as e: fd[n]=str(e)
    event(label,pid=p,alive=alive(p),fd=fd)

def drain(seconds):
    global launcher_status
    end=time.monotonic()+seconds
    chunks=[]
    while time.monotonic()<end:
        ready,_,_=select.select([master],[],[],min(0.1,max(0,end-time.monotonic())))
        if ready:
            try: data=os.read(master,65536)
            except OSError: break
            if not data: break
            transcript.write(data); chunks.append(data)
            if (RUN/'launcher-status.txt').exists():
                launcher_status=int((RUN/'launcher-status.txt').read_text().strip())
    return b''.join(chunks)

def cleanup():
    for p in [controller,launcher]:
        if owned_alive(p):
            result['emergency_cleanup_used']=True
            os.kill(p,signal.SIGCONT)
            os.kill(p,signal.SIGTERM)
            event('cleanup_TERM',pid=p)
    end=time.monotonic()+4
    while time.monotonic()<end and any(owned_alive(p) for p in [controller,launcher]): drain(0.1)
    for p in [controller,launcher]:
        if owned_alive(p): os.kill(p,signal.SIGKILL); event('cleanup_KILL',pid=p)
    if master is not None:
        try: termios.tcsetattr(master,termios.TCSANOW,initial_termios)
        except (OSError,termios.error): pass
    if shell and owned_alive(shell):
        os.kill(shell,signal.SIGTERM)
        drain(0.2)
        if owned_alive(shell): os.kill(shell,signal.SIGKILL)
    if shell:
        try: os.waitpid(shell,0)
        except ChildProcessError: pass

try:
    existing=controllers()
    if existing: raise RuntimeError('Refusing existing controllers: '+str(existing))
    for name,path in [('controller',RELEASE/'install/lib/x2_rl_deploy_controller/x2_rl_deploy_controller'),('launcher',RELEASE/'bin/launch.sh')]:
        result[name+'_sha256']=hashlib.sha256(path.read_bytes()).hexdigest()
    event('preflight',existing_controllers=existing,run_dir=str(RUN))
    shell,master=pty.fork()
    if shell == 0:
        os.chdir(RUN)
        os.environ['PS1']='X2_TEST_SHELL> '
        os.execv('/bin/bash',['bash','--noprofile','--norc','-i'])
    record_identity(shell)
    initial_termios=termios.tcgetattr(master)
    result['shell_pid']=shell
    drain(0.2)
    command=('stty -g > %s; X2_LAUNCH_CONFIG=%s bash %s --observe-only; rc=$?; '
             'stty -g > %s; printf "%%s\\n" "$rc" > %s; printf "X2_LAUNCHER_RC=%%s\\n" "$rc"\n') % (
        RUN/'terminal-before.txt',RELEASE/'config/hardware/x2_standing.yaml',RELEASE/'bin/launch.sh',
        RUN/'terminal-after.txt',RUN/'launcher-status.txt')
    os.write(master,command.encode())
    transcript_all=b''
    ready=False
    deadline=time.monotonic()+25
    while time.monotonic()<deadline:
        transcript_all += drain(0.15)
        found=controllers()
        for p in found:
            text=pathlib.Path('/proc/%d/stat'%p).read_text().split(') ',1)[1].split()
            parent=int(text[1])
            try: parent_args=pathlib.Path('/proc/%d/cmdline'%parent).read_bytes()
            except (FileNotFoundError, ProcessLookupError): continue
            if str(RELEASE/'bin/launch.sh').encode() in parent_args:
                launcher=parent
                controller=p
                if p not in identity: record_identity(p)
                if launcher not in identity: record_identity(launcher)
        if controller and b'zero command publishers constructed (assertion passed)' in transcript_all and (
            b'robot system state:' in transcript_all or b'system state call failed or timed out' in transcript_all or b'system state unavailable:' in transcript_all):
            ready=True; break
        if not alive(shell): break
    result['launcher_pid']=launcher
    result['controller_pid']=controller
    if not ready: raise RuntimeError('Controller did not reach observe-only ready state within 25 s')
    drain(3)
    snapshot(controller,'before_ctrlc')
    snapshot(launcher,'launcher_before_ctrlc')
    before=termios.tcgetattr(master)
    result['termios_initial']=initial_termios
    result['termios_before_ctrlc']=before
    foreground=os.tcgetpgrp(master)
    pgid=os.getpgid(controller)
    event('ready',controller_pid=controller,launcher_pid=launcher,foreground_pgid=foreground,controller_pgid=pgid,
          termios_lflag=before[3],icanon=bool(before[3]&termios.ICANON),echo=bool(before[3]&termios.ECHO),
          isignal=bool(before[3]&termios.ISIG))
    if pgid!=foreground or os.getpgid(launcher)!=foreground: raise RuntimeError('Not in same foreground group; refusing misleading Ctrl+C test')
    os.write(master,b'\x03')
    event('terminal_ctrlc_sent',method='PTY input byte 0x03')
    sent=time.monotonic()
    if BURST:
        extra=0
        for _ in range(2):
            drain(0.02)
            if not owned_alive(launcher): break
            os.write(master,b'\x03')
            extra+=1
        event('additional_ctrlc_sent',count=extra,interval_ms=20)
    deadline=sent+5
    while time.monotonic()<deadline:
        drain(0.02)
        if not owned_alive(controller) and not owned_alive(launcher):
            result['shutdown_elapsed_s']=round(time.monotonic()-sent,4)
            break
    snapshot(controller,'after_ctrlc')
    snapshot(launcher,'launcher_after_ctrlc')
    drain(0.2)
    result['controller_alive_after_5s']=owned_alive(controller)
    result['launcher_alive_after_5s']=owned_alive(launcher)
    after=termios.tcgetattr(master)
    result['termios_after_ctrlc']=after
    event('after_ctrlc_5s',controller_alive=result['controller_alive_after_5s'],launcher_alive=result['launcher_alive_after_5s'],
          termios_lflag=after[3],icanon=bool(after[3]&termios.ICANON),echo=bool(after[3]&termios.ECHO),
          termios_exact_restored='use terminal-before/after files; readline changes the active prompt settings')
    drain(1)
    result['launcher_rc']=launcher_status
    original=RUN/'terminal-before.txt'
    restored=RUN/'terminal-after.txt'
    result['terminal_exact_restored']=(original.exists() and restored.exists() and original.read_text().strip()==restored.read_text().strip())
    result['evidence_finalized']=bool(list((RUN/'logs/hardware_runs').glob('manifest_*.json'))) and bool(list((RUN/'logs/hardware_runs').glob('events_*.jsonl')))
    result['runtime_assertion']=b'zero command publishers constructed (assertion passed)' in (RUN/'terminal.log').read_bytes()
    result['pass']=(not result['controller_alive_after_5s'] and not result['launcher_alive_after_5s']
                    and result['terminal_exact_restored'] and result['evidence_finalized']
                    and result['runtime_assertion'] and launcher_status==130)
    event('acceptance',passed=result['pass'],terminal_exact_restored=result['terminal_exact_restored'],
          evidence_finalized=result['evidence_finalized'],launcher_rc=launcher_status,
          shutdown_elapsed_s=result.get('shutdown_elapsed_s'))
    if owned_alive(controller):
        snapshot(controller,'hung_before_gdb')
        command=['gdb','-nx','-batch','-ex','set pagination off','-ex','set print thread-events off','-ex','info threads',
                 '-ex','thread apply all bt 24','-ex','info sharedlibrary','-ex','detach','-p',str(controller)]
        with open(RUN/'gdb-backtraces.txt','wb') as f:
            try:
                r=subprocess.run(command,stdout=f,stderr=subprocess.STDOUT,timeout=15)
                event('gdb_unprivileged',rc=r.returncode)
            except subprocess.TimeoutExpired: event('gdb_unprivileged_timeout')
        data=(RUN/'gdb-backtraces.txt').read_text(errors='replace')
        if ('No threads.' in data or 'Could not attach' in data or 'Operation not permitted' in data) and AUTH:
            with open(RUN/'gdb-backtraces-sudo.txt','wb') as f:
                try:
                    r=subprocess.run(['sudo','-S','-p','']+command,input=(AUTH+'\n').encode(),stdout=f,stderr=subprocess.STDOUT,timeout=15)
                    event('gdb_privileged',rc=r.returncode)
                except subprocess.TimeoutExpired: event('gdb_privileged_timeout')
        snapshot(controller,'hung_after_gdb')
    result['test_completed']=True
except BaseException as e:
    result['error']=repr(e)
    (RUN/'harness-error.txt').write_text(traceback.format_exc())
    event('test_error',error=repr(e))
finally:
    cleanup()
    result['owned_controller_gone']=not owned_alive(controller)
    result['owned_launcher_gone']=not owned_alive(launcher)
    result['remaining_controllers']=controllers()
    (RUN/'result.json').write_text(json.dumps(result,indent=2,default=lambda x:list(x) if isinstance(x,bytes) else str(x)))
    event('final',owned_controller_gone=result['owned_controller_gone'],owned_launcher_gone=result['owned_launcher_gone'],
          remaining_controllers=result['remaining_controllers'])
    if master is not None: os.close(master)
    transcript.close()
    print('RESULT_PATH='+str(RUN/'result.json'),flush=True)
    if 'error' in result or not result.get('pass',False) or result['emergency_cleanup_used']: sys.exit(1)
