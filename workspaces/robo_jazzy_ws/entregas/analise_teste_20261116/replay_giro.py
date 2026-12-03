import sys,json,math,numpy as np
from pathlib import Path
sys.path.insert(0,'/home/marcos/robo_jazzy_ws/src/robo_navigation/scripts')
import recuperacao_avancada as ra
from giro_abertura import escolher
p=Path(__file__).parent;results=[]
for e in json.loads((p/'episodes.json').read_text()):
 sc=np.load(p/f"scan_{e['t']}.npz");r=ra.Raios(float(sc['angle_min']),float(sc['angle_increment']),tuple(sc['ranges']),float(sc['range_min']),float(sc['range_max']))
 o=e['odom'];tr=e['tf_map_odom'];c,s=math.cos(tr[3]),math.sin(tr[3]);bx=tr[1]+c*o[1]-s*o[2];by=tr[2]+s*o[1]+c*o[2];yaw=ra.ang_norm(o[3]+tr[3]);plan=e.get('plan',{});poses=plan.get('poses',[])
 # Replay so considera um caminho publicado recentemente; nao trata plano antigo como atual.
 fresh=0 <= e['t']-plan.get('t',0) < 1.
 near=min(range(len(poses)),key=lambda i:math.hypot(poses[i][0]-bx,poses[i][1]-by)) if poses else 0
 ahead=next((v for v in poses[near:] if math.hypot(v[0]-bx,v[1]-by)>.35),None)
 ang=ra.ang_norm(math.atan2(ahead[1]-by,ahead[0]-bx)-yaw) if ahead else None
 es=ra.Estado(r,ang,['dwb_sem_trajetoria'],{'retomar','lateral','mover'},planner_ok=fresh)
 result=es.planner_ok and escolher(ra,es,ra.Config())
 results.append({'t':e['t'],'plan_age_s':e['t']-plan.get('t',0),'angle_deg':math.degrees(ang) if ang is not None else None,'candidate':result})
 print(results[-1],flush=True)
(p/'replay_giro.json').write_text(json.dumps(results,indent=2))
