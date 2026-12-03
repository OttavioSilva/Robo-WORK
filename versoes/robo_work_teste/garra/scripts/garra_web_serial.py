#!/usr/bin/env python3
"""Pagina web para testar a garra DIRETO PELA SERIAL (sem MoveIt): J1, J2, J3 e a pinca (J4).

    python3 scripts/garra_web_serial.py                      # abre http://localhost:8091
    python3 scripts/garra_web_serial.py --porta-serial /dev/ttyUSB1 --porta 8091

- Um controle por junta em GRAUS do modelo (q = (pulso - zero_us) / us_por_rad, da
  garra_moveit_config/config/calibracao_servos.yaml) e o pulso em us ao lado.
- Pinca: 0 graus = aberta (544 us) ate o maximo da calibracao (1575 us ~ 100 graus).
- Limites: min_us/max_us da calibracao (o slider nao passa deles).
- Comando "M j1 j2 j3 j4*HH" (XOR); o firmware anda na rampa (~73 graus/s), entao mover o
  slider rapido nao da tranco.
- Botoes: Pronta (pose de boot), Abrir/Fechar pinca, ler sensor de cubo (S).

ATENCAO
- SEM checagem de colisao: o braco pode bater no robo/mesa. Mexa devagar e com a mao na emergencia.
- Abrir a serial REINICIA o Mega: os servos vao para home (90 graus) na velocidade maxima e depois
  para a PRONTA. A pagina comeca mostrando a PRONTA (o firmware nao informa a posicao).
- Nao rodar junto com o MoveIt real (garra_real.launch.py / subir_garra.sh): disputam a serial.
"""
import argparse
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import serial
import yaml

AQUI = Path(__file__).resolve().parent
CALIB = AQUI.parent / 'garra_moveit_config' / 'config' / 'calibracao_servos.yaml'
JUNTAS = ['Revolucionar_46', 'Revolucionar_49', 'Revolucionar_72', 'dedos']
NOMES = ['J1 (base)', 'J2 (meio)', 'J3 (ponta)', 'Pinca (J4)']
PRONTA_US = [1681, 1886, 654, 1472]   # = PULSO_PRONTA do firmware (pinca fica no home de boot)
PORTA_PADRAO = '/dev/serial/by-path/pci-0000:00:14.0-usb-0:3.3:1.0-port0'   # = GARRA_PORTA do subir_garra.sh


class Garra:
    def __init__(self, porta, calib):
        self.cal = [calib[j] for j in JUNTAS]
        self.us = list(PRONTA_US)
        self.lock = threading.Lock()
        self.log = []
        self.s = serial.Serial(porta, 115200, timeout=0.3)
        self._anotar('serial aberta em %s; esperando o Mega reiniciar (~3 s)...' % porta)
        time.sleep(3.0)
        self.s.reset_input_buffer()
        self._anotar('versao: %s' % self.pedir('V'))

    def _anotar(self, msg):
        linha = time.strftime('%H:%M:%S ') + msg
        print(linha, flush=True)
        self.log = (self.log + [linha])[-12:]

    def pedir(self, cmd):
        with self.lock:
            self.s.reset_input_buffer()
            self.s.write((cmd + '\n').encode())
            resp = self.s.readline().decode(errors='replace').strip()
        return resp or '(sem resposta)'

    def limitar(self, i, us):
        c = self.cal[i]
        return int(round(min(max(us, c['min_us']), c['max_us'])))

    def graus(self, i, us):
        c = self.cal[i]
        return math.degrees((us - c['zero_us']) / c['us_por_rad'])

    def us_de_graus(self, i, g):
        c = self.cal[i]
        return self.limitar(i, c['zero_us'] + math.radians(g) * c['us_por_rad'])

    def mover(self, novos):
        alvo = [self.limitar(i, u) for i, u in enumerate(novos)]
        corpo = 'M %d %d %d %d' % tuple(alvo)
        soma = 0
        for b in corpo.encode():
            soma ^= b
        resp = self.pedir('%s*%02X' % (corpo, soma))
        if resp == 'K':
            self.us = alvo
        self._anotar('%s -> %s' % (corpo, resp))
        return resp

    def estado(self):
        juntas = []
        for i, nome in enumerate(NOMES):
            c = self.cal[i]
            g = [self.graus(i, c['min_us']), self.graus(i, c['max_us'])]
            juntas.append(dict(nome=nome, us=self.us[i], graus=round(self.graus(i, self.us[i]), 1),
                               gmin=round(min(g), 1), gmax=round(max(g), 1)))
        return dict(juntas=juntas, log=self.log)


PAGINA = """<!doctype html><html lang="pt-BR"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Garra - serial direta</title>
<style>
body{font-family:system-ui,sans-serif;max-width:600px;margin:20px auto;padding:0 14px;background:#f6f6f4;color:#222}
h1{font-size:20px;margin-bottom:4px}.av{background:#fff3cd;border-radius:8px;padding:10px;font-size:14px}
.j{background:#fff;border-radius:8px;padding:12px;margin:10px 0}
.j label{display:flex;justify-content:space-between;font-weight:600}
.j small{color:#666;font-weight:400}input[type=range]{width:100%}input[type=number]{width:80px}
button{font-size:15px;padding:9px 14px;margin:4px 4px 4px 0;border-radius:6px;border:1px solid #888;background:#fff;cursor:pointer}
button.p{background:#1f6feb;color:#fff;border-color:#1f6feb}
#log{background:#fff;border-radius:8px;padding:10px;font-family:monospace;font-size:12px;white-space:pre-line}
</style></head><body>
<h1>Garra: J1-J3 + pinca (serial direta)</h1>
<p class="av">Sem checagem de colisao. Mova devagar, com a mao na emergencia. O firmware anda na rampa (~73 graus/s).</p>
<div id="juntas"></div>
<p><button class="p" onclick="enviar()">Mover</button>
<label><input type="checkbox" id="auto" checked> mover ao soltar o slider</label></p>
<p><button onclick="acao('/pronta')">Pronta</button>
<button onclick="pinca(0)">Abrir pinca</button>
<button onclick="pinca(95)">Fechar pinca (95 graus)</button>
<button onclick="acao('/sensor')">Sensor de cubo</button></p>
<div id="log"></div>
<script>
let J=[];
function desenhar(e){J=e.juntas;let h='';J.forEach((j,i)=>{h+=`<div class="j"><label>${j.nome}
<span><input type="number" step="1" id="n${i}" value="${j.graus}" onchange="sync(${i},this.value,true)"> graus
<small id="u${i}">${j.us} us</small></span></label>
<input type="range" id="r${i}" min="${j.gmin}" max="${j.gmax}" step="0.5" value="${j.graus}"
 oninput="sync(${i},this.value,false)" onchange="if(auto.checked)enviar()">
<small>limite ${j.gmin} a ${j.gmax} graus</small></div>`});
document.getElementById('juntas').innerHTML=h;mostrar(e)}
function mostrar(e){document.getElementById('log').textContent=e.log.join('\\n');
 e.juntas.forEach((j,i)=>{document.getElementById('u'+i).textContent=j.us+' us'})}
function sync(i,v,mover){document.getElementById('r'+i).value=v;document.getElementById('n'+i).value=v;
 if(mover&&auto.checked)enviar()}
function graus(){return J.map((j,i)=>parseFloat(document.getElementById('r'+i).value))}
async function post(u,d){const r=await fetch(u,{method:'POST',body:JSON.stringify(d||{})});return r.json()}
async function enviar(){const e=await post('/mover',{graus:graus()});mostrar(e)}
async function pinca(g){sync(3,g,false);await enviar()}
async function acao(u){const e=await post(u);if(u=='/pronta')desenhar(e);else mostrar(e)}
fetch('/estado').then(r=>r.json()).then(desenhar);
</script></body></html>"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--porta-serial', default=PORTA_PADRAO)
    ap.add_argument('--porta', type=int, default=8091)
    ap.add_argument('--host', default='127.0.0.1', help='0.0.0.0 para abrir de outro computador/celular')
    a = ap.parse_args()
    calib = yaml.safe_load(CALIB.read_text())['juntas']
    g = Garra(a.porta_serial, calib)

    class H(BaseHTTPRequestHandler):
        def log_message(self, *x):
            pass

        def _json(self, d):
            corpo = json.dumps(d).encode()
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.end_headers()
            self.wfile.write(corpo)

        def do_GET(self):
            if self.path == '/estado':
                return self._json(g.estado())
            corpo = PAGINA.encode()
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.end_headers()
            self.wfile.write(corpo)

        def do_POST(self):
            n = int(self.headers.get('Content-Length', 0) or 0)
            d = json.loads(self.rfile.read(n) or b'{}')
            if self.path == '/mover':
                g.mover([g.us_de_graus(i, v) for i, v in enumerate(d['graus'])])
            elif self.path == '/pronta':
                g.mover(PRONTA_US)
            elif self.path == '/sensor':
                g._anotar('sensor de cubo: %s' % g.pedir('S'))
            self._json(g.estado())

    srv = ThreadingHTTPServer((a.host, a.porta), H)
    print('Abra http://%s:%d  (Ctrl+C para sair)' % ('localhost' if a.host == '127.0.0.1' else a.host, a.porta),
          flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        g.s.close()


if __name__ == '__main__':
    main()
