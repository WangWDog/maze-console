"""Build independent runners from the tested lab programs without changing them."""
from pathlib import Path
import py_compile
import json, shutil

here = Path(__file__).resolve().parent
lab = here.parent
def adapt(src, edits):
    s = (lab/src).read_text(encoding='utf8')
    for a,b in edits:
        if s.count(a)!=1:
            raise ValueError('Unexpected lab source: '+a)
        s=s.replace(a,b)
    dest=here/('ui_'+src)
    dest.write_text(s,encoding='utf8')
    py_compile.compile(str(dest),doraise=True)

adapt('mission.py', [
    ("Path(__file__).with_name('patrol').joinpath('stations.json')","(out/'goals.json')"),
    ("    (out/'result.json').write_text","    (out/'result.tmp').write_text"),
    ("try:\n    goals=", "    (out/'result.tmp').replace(out/'result.json')\ntry:\n    goals="),
])
adapt('survey.py',[
    ("start=time.monotonic(); last=0", """from pathlib import Path
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy
import json
folder=Path(sys.argv[1])
def update_map(grid):
    info=grid.info
    # ROS occupancy bytes are bottom-up. Keep the map and metadata atomic.
    header=json.dumps([info.width,info.height,info.resolution,info.origin.position.x,info.origin.position.y])
    tmp=folder/'live.tmp'
    tmp.write_bytes(header.encode()+bytes([10])+grid.data.tobytes())
    tmp.replace(folder/'live.grid')
n.create_subscription(OccupancyGrid,'/map',update_map,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
start=time.monotonic(); last=0"""),
    ("        if t-since<2:continue","        if (folder/'save').exists():break\n        if t-since<2:continue"),
])

# Expose the two recorded full patrols without altering or re-running them.
for method in ['rpp','dwb']:
    src=lab/'patrol'/method
    if not (src/'result.json').exists():continue
    result=json.loads((src/'result.json').read_text())
    if len(result['stations'])!=7:continue
    dest=here/'jobs'/('sample-'+method)
    if (dest/'config.json').exists():continue
    dest.mkdir(exist_ok=True,parents=True)
    goals=json.loads((lab/'patrol'/'stations.json').read_text())
    for f in src.iterdir():
        if f.is_file() and f.suffix in ('.csv','.npz','.json'):shutil.copyfile(f,dest/f.name)
    (dest/'status').write_text('done')
    (dest/'stage').write_text('closing')
    (dest/'config.json').write_text(json.dumps(dict(mode='navigation',map='original',
        planner=result['planner'],controller=result['controller'],goals=goals)))
