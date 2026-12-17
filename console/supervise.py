import os, signal, subprocess, sys, time
from pathlib import Path
folder=Path('console/jobs')/sys.argv[1]
p=subprocess.Popen(['bash','console/worker.sh',*sys.argv[1:]],start_new_session=True)
while p.poll() is None:
    if (folder/'cancel').exists():
        os.killpg(p.pid,signal.SIGINT)
        try:p.wait(timeout=16)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid,signal.SIGTERM)
        break
    time.sleep(.25)
sys.exit(p.wait())
