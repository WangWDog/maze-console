"""Loopback-only job controller for the Maze WSL workspace."""
import csv, io, json, base64, math, os, re, signal, subprocess, threading, time, uuid, zipfile
from datetime import datetime
from pathlib import Path
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from urllib.parse import urlsplit,parse_qs
import yaml
from PIL import Image, ImageDraw, ImageFilter

LOCAL=Path(__file__).resolve().parent
WSL=os.environ.get("MAZE_LAB") or subprocess.check_output(["wsl.exe","-d","Ubuntu-24.04","--cd","~","--","pwd"],text=True).strip()+"/ros/turtlebot4_warehouse_ws/maze_lab"
HERE=(Path('//wsl.localhost/Ubuntu-24.04'+WSL+'/console') if os.name=='nt' else LOCAL)
LAB=HERE.parent
JOBS=HERE/'jobs'
JOBS.mkdir(exist_ok=True)
PORT=8786
LOCK=threading.RLock()
active=None
default=LAB.parent/'maps/maze-slam.yaml'
presets=json.loads((LAB/'patrol/stations.json').read_text())

def read(path, fallback=''):
    try:return path.read_text(encoding='utf8',errors='replace').strip()
    except OSError:return fallback

def obj(path):
    try:return json.loads(read(path))
    except ValueError:return {}

def folders():
    return sorted((d for d in JOBS.iterdir() if d.is_dir() and (d/'config.json').exists()),reverse=True)

def maps():
    return {'original':default,**{d.name:d/'maze.yaml' for d in folders()
        if (d/'maze.yaml').is_file() and read(d/'status')=='done'}}

def load_map(path):
    info=yaml.safe_load(path.read_text())
    with Image.open(path.parent/info['image']) as m:
        return m.convert('L'),info['resolution'],info['origin'][:2]

def render(m,r,origin):
    palette=[v for i in range(256) for v in ((30,55,74) if i<55 else (249,251,251) if i>245 else (205,217,226))]
    m=m.copy();m.putpalette(palette)
    stream=io.BytesIO();m.save(stream,format='PNG')
    return dict(width=m.width,height=m.height,res=r,origin=origin,
        src='data:image/png;base64,'+base64.b64encode(stream.getvalue()).decode())

def live(d):
    meta,raw=(d/'live.grid').read_bytes().split(b'\n',1)
    w,h,r,x,y=json.loads(meta)
    m=Image.frombytes('L',(w,h),raw).transpose(Image.Transpose.FLIP_TOP_BOTTOM)
    return render(m.point([205 if i==255 else 254 if i<=25 else 0 for i in range(256)]),r,[x,y])

def validate(path,goals,docks=()):
    m,r,(x0,y0)=load_map(path)
    def index(x,y):return (math.floor((x-x0)/r),m.height-1-math.floor((y-y0)/r))
    # Erode known free space by the footprint plus a margin.
    safe=m.point(lambda v:255 if v>245 else 0).filter(ImageFilter.MinFilter(2*math.ceil(.24/r)+1))
    def pixel(x,y):
        u,v=index(x,y)
        return safe.getpixel((u,v)) if 0<=u<m.width and 0<=v<m.height else 0
    if pixel(0,0)!=255:raise ValueError('地图原点不可用，请改选完整地图')
    ImageDraw.floodfill(safe,index(0,0),128)
    prev=(0.,0.)
    for label,x,y,a in goals:
        if pixel(x,y)!=128:raise ValueError(label+' 靠墙、位于未知区域或与起点不连通，请移动任务点')
        if math.dist(prev,(x,y))<.32:raise ValueError(label+' 离上一点太近，请至少间隔 0.32 m')
        if label in docks:
            steps=math.ceil(1.4/r)
            for j in range(1,steps+1):
                sx,sy=x-.7*j/steps*math.cos(a),y-.7*j/steps*math.sin(a)
                if pixel(sx,sy)!=128:raise ValueError(label+' 的 0.70 m 停靠段被阻挡，请调整朝向或位置')
            if math.dist(prev,(sx,sy))<.32:raise ValueError(label+' 的预停点太靠近上一点')
        prev=(x,y)

def rows(path):
    try:
        with path.open(newline='') as f:return [r for r in csv.DictReader(f) if None not in r.values()]
    except OSError:return []

def snapshot(d):
    c=obj(d/'config.json')
    mode=c.get('mode')
    status=read(d/'status','interrupted')
    if status in ('running','stopping') and not (active and active[0]==d):status='interrupted'
    result=obj(d/'result.json')
    stage=read(d/'stage','starting')
    data=dict(id=d.name,config=c,status=status,stage=stage,done=result.get('stations',[]),
        grid=(d/'live.grid').stat().st_mtime_ns//1000000 if (d/'live.grid').exists() else 0)
    if status=='failed':data['error']=read(d/'run.log')[-280:]
    r=rows(d/('survey.csv' if mode=='mapping' else 'trajectory.csv'))
    if not r:return data
    last=r[-1];phase=last.get('phase',last.get('target'))
    pose=lambda p:[round(float(p[k]),4) for k in ('x','y','yaw')]
    pts=[pose(p) for p in r]
    data.update(phase=phase,pose=pts[-1],track=pts[::max(1,len(r)//1500)],elapsed=round(float(last['t'])-float(r[0]['t']),1),
                distance=round(sum(math.dist(a[:2],b[:2]) for a,b in zip(pts,pts[1:])),2),
                v=float(last['v']),scan=float(last.get('min_scan') or last.get('scan_min') or 0))
    if not math.isfinite(data['scan']):data['scan']=None
    if mode=='navigation':
        data['estimate']=[float(last[k]) for k in ('mx','my','myaw')]
        stops={'stop_'+s['key']:s for s in data['done'] if s['key']!='HOME'}
        for q in reversed(r):
            if not stops:break
            s=stops.get(q['phase'])
            if s and float(q['t'])<=s['scan_t']:
                gx,gy,ga=s['goal']
                s.update(cm=100*math.hypot(float(q['x'])-gx,float(q['y'])-gy),
                         deg=abs(math.degrees(math.remainder(float(q['yaw'])-ga,2*math.pi))))
                del stops[q['phase']]
        if re.fullmatch(r'(P\d+|HOME)_\d+',phase):
            data['plan']=[[float(q['x']),float(q['y'])] for q in rows(d/(phase+'.csv'))]
    return data

def wait_job(d,p):
    global active
    code=p.wait()
    with LOCK:
        status='stopped' if read(d/'status')=='stopping' else 'done' if code==0 else 'failed'
        (d/'status').write_text(status)
        active=None

def start(body):
    global active
    if active:raise ValueError('已有任务在运行')
    mode=body['mode']
    if mode not in ('mapping','navigation'):raise ValueError('任务类型无效')
    cfg={'mode':mode}
    path=default;goals=[];planner='navfn';controller='RPP'
    if mode=='navigation':
        planner,controller=body['planner'],body['controller']
        if planner not in ('navfn','astar') or controller not in ('RPP','DWB'):raise ValueError('算法无效')
        path=maps()[body['map']]
        if not 1<=len(body['points'])<=24:raise ValueError('请设置 1 至 24 个任务点')
        for i,point in enumerate(body['points']):
            x,y,deg=map(float,point)
            if not (abs(x)<10 and abs(y)<10 and abs(deg)<=180):raise ValueError('坐标或朝向超出范围')
            goals.append(['P'+str(i+1),x,y,math.radians(deg)])
        if body.get('home'):goals.append(['HOME',0.,0.,0.])
        setting=body.get('dockMode','normal')
        flags=body.get('dockFlags',[])
        if setting not in ('normal','all','custom'):raise ValueError('停靠模式无效')
        if setting=='custom' and (not isinstance(flags,list) or len(flags)!=len(body['points']) or any(type(f)!=bool for f in flags)):
            raise ValueError('请逐站选择停靠方式')
        docks=[g[0] for i,g in enumerate(goals) if g[0]!='HOME' and
               (setting=='all' or (setting=='custom' and flags[i]))]
        validate(path,goals,docks)
        cfg.update(dockMode=setting,docks=docks)
        cfg.update(map=body['map'],planner=planner,controller=controller,goals=goals)
    d=JOBS/(datetime.now().strftime('%Y%m%d-%H%M%S-')+uuid.uuid4().hex[:5])
    d.mkdir()
    (d/'config.json').write_text(json.dumps(cfg))
    (d/'goals.json').write_text(json.dumps(goals))
    (d/'docks.json').write_text(json.dumps(cfg.get('docks',[])))
    (d/'status').write_text('running')
    with (d/'run.log').open('w') as log:
        cmd=['python3','console/supervise.py',d.name,mode,WSL+'/'+os.path.relpath(path,LAB).replace(chr(92),'/'),planner,controller]
        if os.name=='nt':cmd=['wsl.exe','-d','Ubuntu-24.04','--cd',WSL,'--']+cmd
        p=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,cwd=LOCAL if os.name=='nt' else LAB,
            creationflags=subprocess.CREATE_NO_WINDOW if os.name=='nt' else 0)
    active=(d,p)
    threading.Thread(target=wait_job,args=(d,p),daemon=True).start()
    return {'id':d.name}

def stop():
    if active:
        d,p=active
        if p.poll() is None:
            (d/'status').write_text('stopping')
            (d/'cancel').touch()

class Handler(BaseHTTPRequestHandler):
    def log_message(self,*args):pass
    def send(self,b,typ='application/json',code=200):
        if not isinstance(b,bytes):b=json.dumps(b,ensure_ascii=False,allow_nan=False).encode()
        self.send_response(code)
        self.send_header('Content-Type',typ)
        self.send_header('Content-Length',str(len(b)))
        self.send_header('Cache-Control','no-store')
        self.send_header('X-Frame-Options','DENY')
        self.end_headers();self.wfile.write(b)
    def do_GET(self):self.handle_api(False)
    def do_POST(self):self.handle_api(True)
    def handle_api(self,write):
        host=self.headers.get('Host')
        if host not in ('localhost:8786','127.0.0.1:8786'):return self.send({},code=403)
        url=urlsplit(self.path)
        try:
            if write:
                if self.headers.get('X-Maze')!='control' or self.headers.get('Origin')!='http://'+host:return self.send({},code=403)
                size=int(self.headers.get('Content-Length',0))
                if not 0<size<=12000:raise ValueError('请求大小无效')
                b=json.loads(self.rfile.read(size))
                with LOCK:
                    if url.path=='/start':return self.send(start(b))
                    if not active or active[0].name!=b['id']:raise ValueError('任务已结束')
                    if url.path=='/stop':stop()
                    elif url.path=='/save' and obj(active[0]/'config.json')['mode']=='mapping':
                        if not (active[0]/'live.grid').exists():raise ValueError('等待首帧地图')
                        (active[0]/'save').touch()
                    else:raise ValueError('操作无效')
                    return self.send({'ok':True})
            if url.path=='/':return self.send((LOCAL/'index.html').read_bytes(),'text/html; charset=utf-8')
            name=parse_qs(url.query).get('id',[''])[0]
            if url.path=='/state':
                with LOCK:
                    fs=folders()
                    d=active[0] if active else next((q for q in fs if q.name==name),None)
                    return self.send(dict(app='maze-console-v1',maps=list(maps()),preset=presets,
                        jobs=[[q.name,obj(q/'config.json').get('mode')] for q in fs[:40]],job=snapshot(d) if d else None))
            if url.path=='/map':return self.send(render(*load_map(maps()[name])))
            if url.path in ('/live','/download'):
                d={q.name:q for q in folders()}[name]
                if url.path=='/live':return self.send(live(d))
                buf=io.BytesIO()
                with zipfile.ZipFile(buf,'w',zipfile.ZIP_DEFLATED) as z:
                    for file in d.iterdir():
                        if file.is_file() and not file.is_symlink() and file.suffix in ('.pgm','.yaml','.csv','.json','.npz','.log','.txt'):z.write(file,file.name)
                return self.send(buf.getvalue(),'application/zip')
            self.send({},code=404)
        except (KeyError,TypeError,ValueError,OSError) as e:self.send({'error':str(e)},code=400)

if __name__=='__main__':
    http=ThreadingHTTPServer(('127.0.0.1',PORT),Handler)
    signal.signal(signal.SIGTERM,lambda *_:exit(0))
    try:http.serve_forever()
    finally:
        with LOCK:stop()
        if active:active[1].wait(timeout=20)
