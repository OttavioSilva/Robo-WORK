import sys,math,importlib.util,importlib.machinery
from pathlib import Path
import numpy as np
import pytest
sys.path.insert(0,'/home/marcos/robo_jazzy_ws/src/robo_navigation/scripts')
import alinhador_passagem as ap
HERE=Path(__file__).parent
loader=importlib.machinery.SourceFileLoader('alinhador_antes_retorno',str(HERE/'alinhador_passagem.py.antes'))
spec=importlib.util.spec_from_loader(loader.name,loader);old=importlib.util.module_from_spec(spec);sys.modules[loader.name]=old;loader.exec_module(old)

def mapa_bag():
 z=np.load(HERE/'mapa_retorno.npz');g=z['grid'];return ap.Mapa(float(z['res']),g.shape[1],g.shape[0],*z['origin'],0.,g.ravel().tolist())

def cenario():
 m=mapa_bag();goal=(.14,.07);r=ap.rota_no_mapa(m,(1.90,2.51),goal);l=ap.larguras_no_caminho(m,r);i,j=ap.achar_passagens(r,l,.9)[0];g=ap.geometria_passagem(r,l,i,j)
 return m,r,goal,i,g

def test_bag_reproduz_recusa_anterior_e_planeja_retorno_sem_mudar_corredor():
 m,r,goal,i,g=cenario();etapas,motivo=old.planejar_etapas(m,r,goal)
 assert not etapas and 'sem espaco livre para a pose de preparo' in motivo
 etapas,info=ap.planejar_etapas(m,r,goal)
 assert etapas and etapas[0]['preparo_no_caminho']
 assert info['entrada']==pytest.approx(g['entrada'])
 assert info['largura_mapa']==g['largura']
 assert info['curva']['tipo']=='curva'
 e=etapas[0];assert (e['x'],e['y']) in r[:i]
 assert ap.pose_livre(m,e['x'],e['y'],e['yaw'],margem=.03,exigir_conhecido=True)
 assert .45<=info['distancia_preparo']<=1.
 assert abs(-(e['x']-g['entrada'][0])*g['eixo'][1]+(e['y']-g['entrada'][1])*g['eixo'][0])<=.2

@pytest.mark.parametrize('valor',[-1,100])
def test_sem_espaco_conhecido_livre_nao_inventa_preparo(valor):
 m,r,goal,i,g=cenario();m.dados=[valor]*(m.w*m.h)
 assert ap._preparo_no_caminho(m,r,i,g,.6) is None

def test_desvio_maximo_respeitado():
 m,r,goal,i,g=cenario()
 assert ap._preparo_no_caminho(m,r,i,g,.6,desvio_max=.05) is None

def test_caminho_no_sentido_oposto_nao_vira_preparo_de_retorno():
 m,r,goal,i,g=cenario()
 assert ap._preparo_no_caminho(m,list(reversed(r)),len(r),g,.6) is None

def test_ida_continua_planejada_como_antes():
 m,r,goal,i,g=cenario();rev=list(reversed(r));destino=(1.90,2.51)
 antes=old.planejar_etapas(m,rev,destino);depois=ap.planejar_etapas(m,rev,destino)
 assert antes[0] and depois==antes

def test_sem_passagem_nao_cria_uma():
 m=ap.Mapa(.05,100,100,0,0,0,[0]*10000);r=[(.5+.05*k,2.) for k in range(60)]
 assert ap.planejar_etapas(m,r,r[-1])==old.planejar_etapas(m,r,r[-1])

def test_pose_livre_padrao_preserva_semantica_e_fallback_exige_conhecido():
 m=ap.Mapa(.05,100,100,0,0,0,[-1]*10000)
 assert ap.pose_livre(m,2,2,0)==old.pose_livre(m,2,2,0)
 assert not ap.pose_livre(m,2,2,0,exigir_conhecido=True)
