"""Stop only the web server belonging to this exact distribution folder."""
import argparse
import json
import os
from pathlib import Path
import urllib.request

ROOT = Path(__file__).resolve().parents[1]

def graceful_http_shutdown(port=8088, timeout=.8):
    address = f'http://127.0.0.1:{port}'
    try:
        with urllib.request.urlopen(address+'/api/status', timeout=timeout) as response:
            status = json.load(response)
        source = status.get('runtime', {}).get('source_root')
        if not source or Path(source).resolve() != ROOT:
            return False
        req = urllib.request.Request(address+'/api/shutdown', data=b'{}', headers={'Content-Type':'application/json'})
        with urllib.request.urlopen(req, timeout=timeout) as response:
            return response.status == 200
    except Exception:
        return False

def safe_kill_web_gui_processes(quiet=False, port=8088):
    if graceful_http_shutdown(port):
        if not quiet: print('Stopped web server for this package.')
        return 1
    try:
        import psutil
    except ImportError:
        if not quiet: print('No responding server for this package; other versions were not stopped.')
        return 0
    count = 0
    script = ROOT/'tools/web_gui_server.py'
    for process in psutil.process_iter(['pid','name','cmdline','cwd']):
        try:
            info=process.info
            if info['pid']==os.getpid() or (info['name'] or '').lower() not in ('python.exe','pythonw.exe'):continue
            working=Path(info['cwd'] or '.')
            matches=False
            for argument in info['cmdline'] or []:
                if not argument.lower().endswith('web_gui_server.py'):continue
                candidate=Path(argument)
                if not candidate.is_absolute():candidate=working/candidate
                matches |= candidate.resolve()==script.resolve()
            if matches:
                process.terminate()
                count+=1
        except (psutil.NoSuchProcess,psutil.AccessDenied,psutil.ZombieProcess):pass
    if not quiet:print(f'Stopped {count} web process(es) for this package.')
    return count

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--quiet',action='store_true')
    parser.add_argument('--port',type=int,default=8088)
    args=parser.parse_args()
    safe_kill_web_gui_processes(args.quiet,args.port)
