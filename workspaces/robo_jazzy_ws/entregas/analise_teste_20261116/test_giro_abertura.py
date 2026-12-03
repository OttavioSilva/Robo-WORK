import sys,math
from pathlib import Path
from dataclasses import replace
import numpy as np
import pytest
sys.path.insert(0,'/home/marcos/robo_jazzy_ws/src/robo_navigation/scripts')
import recuperacao_avancada as ra

def estado():
 z=np.load(Path(__file__).parent/'scan_1794832504.3.npz')
 r=ra.Raios(float(z['angle_min']),float(z['angle_increment']),tuple(z['ranges']),float(z['range_min']),float(z['range_max']))
 return ra.Estado(r,math.radians(-16.922878407089176),['dwb_sem_trajetoria'],{'retomar','lateral','mover'},planner_ok=True)

def test_bag_gira_para_abertura_mesmo_com_caminho_a_menos_de_45_graus():
 es=estado();cfg=ra.Config(giro_abertura=True)
 d=ra.decidir(es,cfg)
 assert d.acao=='giro' and math.degrees(d.mov[2])==pytest.approx(40.)
 assert d.extra['abertura']['folga_depois_m']>=.15
 assert d.extra['abertura']['folga_depois_m']>=d.extra['abertura']['folga_antes_m']+.04
 assert ra.avaliar(es.raios,[d.mov],margem=.045,cobertura_min=cfg.cobertura_giro).livre

@pytest.mark.parametrize('change',[{'planner_ok':False},{'ang_caminho':None},{'cm_ativo':False},{'exclusivo':False},{'bloqueadas':{'giro'}}])
def test_recusa_sem_planejamento_atual_cm_exclusividade_ou_historico(change):
 assert ra._giro_abertura(replace(estado(),**change),ra.Config()) is None

def test_desligado_preserva_decisao_anterior():
 d=ra.decidir(estado(),ra.Config())
 assert 'abertura' not in d.extra
 assert any('menos de 45' in reason for action,reason in d.recusas if action=='giro')

def test_desconhecido_nao_e_espaco_livre():
 es=estado();es.raios=replace(es.raios,ranges=(float('nan'),)*len(es.raios.ranges))
 assert ra._giro_abertura(es,ra.Config()) is None

def test_limite_de_giro_e_desabilitacao_respeitados():
 assert ra._giro_abertura(estado(),ra.Config(permitir_giro=False)) is None
 assert ra._giro_abertura(estado(),ra.Config(giro_max=math.radians(5))) is None

def test_espaco_ja_livre_nao_gira_por_girar():
 es=estado();es.raios=replace(es.raios,ranges=(3.,)*len(es.raios.ranges))
 assert ra._giro_abertura(es,ra.Config()) is None

def test_rotacao_preserva_pontos_no_mesmo_mundo():
 es=estado();g=.4;c,s=math.cos(g),math.sin(g);lx,ly,lt=es.raios.laser
 r=replace(es.raios,angle_min=es.raios.angle_min-g,laser=(c*lx+s*ly,-s*lx+c*ly,lt))
 expected=ra.deslocar(es.raios.pontos(),(0,0,g))
 assert np.asarray(r.pontos())==pytest.approx(np.asarray(expected))

@pytest.mark.parametrize('giro_medido,esperado', [(6, False), (40, True)])
def test_execucao_exige_abertura_real(giro_medido, esperado):
    sys.path.insert(0,'/home/marcos/robo_jazzy_ws/src/robo_navigation/test')
    from sim_recuperacao import SimIO
    original=estado().raios
    class ReplayIO(SimIO):
        def _gerar_scan(self):
            c,s=math.cos(self.th),math.sin(self.th);lx,ly,lt=original.laser
            self._scan=replace(original,angle_min=original.angle_min-self.th,
                               laser=(c*lx+s*ly,-s*lx+c*ly,lt),t=self.t)
            self._t_scan=self.t
        def smart_spin(self,ang,tmax):
            # IMU mede 6 graus, a action responde sucesso, mas nao abriu continuacao.
            self.spins.append(ang);self.th+=math.radians(giro_medido);self.oth=self.th;self.t+=1;self._gerar_scan()
            return True,'parou na primeira abertura frontal'
    io=ReplayIO([],goal=(math.cos(math.radians(-16.922878407089176)),math.sin(math.radians(-16.922878407089176))))
    cfg=ra.Config(giro_abertura=True,permitir_lateral=False)
    rec=ra.Recuperador(io,None,cfg,max_manobras=1)
    ok,msg,rel=rec.executar(.4,.03,20.)
    assert ok is esperado
    assert rel['decisoes'][0]['acao']=='giro'
    assert any('abertura medida' in text for level,text in io.logs)
