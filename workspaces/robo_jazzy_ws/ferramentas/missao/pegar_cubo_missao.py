"""PEGAR_NA_MISSAO (26/11): pede a coleta do cubo ao alcance_cubo (o mesmo caminho do "pegar ID" do painel web) e
confere pela camera, porque o pegar_cubo roda --sem-sensor e responde 'ok' mesmo se errar.
SEM_SENSOR (26/11): o sensor dos dedos NAO esta conectado. A camera so prova que NAO pegou (cubo ainda a vista perto
do lugar); nao ver o cubo NAO prova que pegou (declarou "pegou" sem ter pegado), entao e 'sem_confirmacao'.
Dominio da garra (42)."""
import json
import math
import time

PERTO = 0.15   # m: cubo ainda visto a menos disso do lugar antigo = ficou na mesa (empurrado ou nao)


def definir_apoio(dominio, altura_m):
    """Altura do tampo em /camera/apoio (latched), como o painel web faz: a camera e o alcance_cubo usam."""
    global _APOIO
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Float64
    ctx = rclpy.Context()
    rclpy.init(context=ctx, domain_id=dominio)
    no = rclpy.create_node('missao_apoio', context=ctx)
    q = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = no.create_publisher(Float64, '/camera/apoio', q)
    fim = time.monotonic() + 4.0
    while time.monotonic() < fim and pub.get_subscription_count() < 2:
        time.sleep(0.1)
    for _ in range(3):
        pub.publish(Float64(data=float(altura_m)))
        time.sleep(0.2)
    n = pub.get_subscription_count()
    _APOIO = (ctx, no, pub)   # fica vivo: o valor latched vale enquanto o no existir
    return n


_APOIO = None


def pegar(dominio, id_cubo, tentativas=2, timeout=150.0, log=print, total=None):
    # GARRA_RAPIDA (26/11 noite): `total` = orcamento de tempo de TODAS as tentativas (s); None = sem limite
    prazo = time.monotonic() + total if total else None
    """-> 'sem_confirmacao' | 'falhou' | 'sem_resposta' (braco em estado desconhecido). Nunca afirma que pegou."""
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from geometry_msgs.msg import Point
    from std_msgs.msg import Float64, String
    ctx = rclpy.Context()
    rclpy.init(context=ctx, domain_id=dominio)
    no = rclpy.create_node('missao_pegar', context=ctx)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(no)
    res, visto = [], [None]
    pub = no.create_publisher(String, '/coleta/pedido', 10)
    pub_cancela = no.create_publisher(String, '/coleta/cancelar', 10)
    pub_plat = no.create_publisher(Float64, '/garra/plataforma_y/alvo', 10)
    no.create_subscription(String, '/coleta/resultado', lambda m: res.append(m.data), 10)
    no.create_subscription(Point, '/cubo_visto', lambda m: visto.__setitem__(0, (time.monotonic(), m.x, m.y)), 10)

    def girar(s, cond=lambda: False):
        fim = time.monotonic() + s
        while time.monotonic() < fim and not cond():
            ex.spin_once(timeout_sec=0.1)
        return cond()

    try:
        if not girar(3.0, lambda: pub.get_subscription_count() > 0):
            log('!!! alcance_cubo nao esta rodando (ninguem em /coleta/pedido)')
            return 'falhou'
        girar(1.0)
        for n in range(1, tentativas + 1):
            t_tent = timeout if prazo is None else min(timeout, prazo - time.monotonic())
            if t_tent < 8.0:
                log('    sem tempo para outra pegada (orcamento de %.0f s)' % total)
                return 'falhou'
            log('    pegada %d de %d do cubo %d (ate %.0f s)...' % (n, tentativas, id_cubo, t_tent))
            res.clear()
            visto[0] = None
            pub.publish(String(data=json.dumps({'area': 'missao', 'objetos': [str(id_cubo)]})))
            antes, fim = None, time.monotonic() + t_tent
            while time.monotonic() < fim and not res:
                ex.spin_once(timeout_sec=0.1)
                if antes is None and visto[0]:
                    antes = visto[0][1:]
            if not res:
                pub_cancela.publish(String(data='cancelar'))
                girar(1.0)
                log('    sem resposta da coleta em %.0f s' % t_tent)
                return 'sem_resposta'
            log('    coleta: ' + res[0])
            if res[0].split()[:1] != ['ok']:
                girar(3.0)
                continue
            if antes is None:
                return 'sem_confirmacao'
            # CONFERE_PEGADA (igual ao painel): tira a plataforma da frente da camera e olha o lugar antigo
            pub_plat.publish(Float64(data=-0.09 if antes[1] > 0 else 0.09))
            girar(2.5)
            t0 = time.monotonic()
            girar(1.5)
            v = visto[0]
            d = math.hypot(v[1] - antes[0], v[2] - antes[1]) if v and v[0] > t0 else None
            if d is not None and d < PERTO:
                log('    a camera ainda ve o cubo a %.0f cm do lugar: NAO pegou' % (100 * d))
                continue
            log('    a camera nao ve o cubo perto do lugar: NAO CONFIRMADO (sem sensor nos dedos)')
            return 'sem_confirmacao'
        return 'falhou'
    finally:
        ex.shutdown()
        no.destroy_node()
        rclpy.shutdown(context=ctx)
