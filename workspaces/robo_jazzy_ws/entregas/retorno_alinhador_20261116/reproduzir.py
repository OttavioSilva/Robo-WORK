import sys,json,numpy as np,math
from pathlib import Path
sys.path.insert(0,'/home/marcos/robo_jazzy_ws/src/robo_navigation/scripts')
import alinhador_passagem as ap
out=Path(__file__).parent;p=Path('/home/marcos/robo_jazzy_ws/entregas/antecipacao_frontal_20261116');z=np.load(p/'map_1794835935.0.npz');g=z['grid'];m=ap.Mapa(float(z['res']),g.shape[1],g.shape[0],float(z['origin'][0]),float(z['origin'][1]),0.,g.ravel().tolist())
start=(1.90,2.51);goal=(.14,.07);route=ap.rota_no_mapa(m,start,goal);print('rota',len(route) if route else None);print('etapas',ap.planejar_etapas(m,route,goal));larg=ap.larguras_no_caminho(m,route);trechos=ap.achar_passagens(route,larg,.9);results=[]
for i,j in trechos:
 geom=ap.geometria_passagem(route,larg,i,j);ax,ay=geom['eixo'];yaw=math.atan2(ay,ax);candidates=[]
 for d in [1.,.9,.8,.7,.6,.5,.45,.4,.35,.3,.25,.2,.15,.1,0.]:
  x,y=geom['entrada'][0]-d*ax,geom['entrada'][1]-d*ay
  candidates.append({'d':d,'x':x,'y':y,'livre_margem3cm':ap.pose_livre(m,x,y,yaw,margem=.03),'livre_sem_margem':ap.pose_livre(m,x,y,yaw,margem=0)})
 results.append({'geom':geom,'distance_from_start':ap._comprimento(route,0,i),'candidates':candidates});print(results[-1])
import importlib.machinery,importlib.util
loader=importlib.machinery.SourceFileLoader('antes_retorno',str(out/'alinhador_passagem.py.antes'));spec=importlib.util.spec_from_loader(loader.name,loader);old=importlib.util.module_from_spec(spec);sys.modules[loader.name]=old;loader.exec_module(old)
(out/'reproducao.json').write_text(json.dumps({'start':start,'goal':goal,'route':route,'passages':results,'antes':old.planejar_etapas(m,route,goal),'depois':ap.planejar_etapas(m,route,goal)},indent=2))
np.savez_compressed(out/'mapa_retorno.npz',grid=g,res=z['res'],origin=z['origin'])
