"""AVANCO_FINO (26/11): depois do encosto (10 cm), anda mais um pouco para a frente em pulsos curtos, medindo a folga
pelas PONTAS da face no /scan_front (o meio fica na zona cega do LiDAR).

Publica direto no /cmd_vel (o Collision Monitor pararia a menos de ~6 cm): por isso os limites sao rigidos:
no maximo `pulsos_max` pulsos de 0,2 s a 0,018 m/s, para ao chegar na folga pedida, e NAO anda sem medida da face."""
import math
import time

PARA_CHOQUE_DO_LIDAR = 0.375 - 0.330   # m: frente do robo menos posicao do LiDAR
FOLGA_MINIMA = 0.035                   # m: nunca pedir menos que isso


def folga(scans):
    """Mediana da folga para-choque -> face pelas leituras nas laterais (0,10 <= |y| <= 0,32 m)."""
    xs = []
    for s in scans:
        for i, r in enumerate(s.ranges):
            if not math.isfinite(r) or r <= 0:
                continue
            a = s.angle_min + i * s.angle_increment
            x, y = r * math.cos(a), r * math.sin(a)
            if 0.02 < x < 0.30 and 0.10 <= abs(y) <= 0.32:
                xs.append(x)
    if len(xs) < 8:
        return None
    xs.sort()
    return xs[len(xs) // 2] - PARA_CHOQUE_DO_LIDAR


def avancar(no, pub, avanco, scans_de, log=print, pulsos_max=4, folga_alvo=None):
    """Anda ate `folga_alvo` (FOLGA_ALVO 26/11) ou, sem ele, ate (folga inicial - avanco). no/pub: no rclpy (dominio do robo) e publisher TwistStamped em /cmd_vel."""
    import rclpy
    from geometry_msgs.msg import TwistStamped

    def mandar(v):
        m = TwistStamped()
        m.header.stamp = no.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.twist.linear.x = float(v)
        pub.publish(m)

    def medir():
        scans_de.clear()
        fim = time.monotonic() + 1.5
        while time.monotonic() < fim:
            rclpy.spin_once(no, timeout_sec=0.05)
        return folga(scans_de)

    f0 = medir()
    if f0 is None or not 0.06 <= f0 <= 0.16:
        log('    avanco: NAO ando (folga medida %s fora de 6-16 cm)' % ('nenhuma' if f0 is None else '%.1f cm' % (100 * f0)))
        return False
    alvo = max(FOLGA_MINIMA, folga_alvo if folga_alvo is not None else f0 - avanco)
    log('    avanco: folga %.1f cm, alvo %.1f cm' % (100 * f0, 100 * alvo))
    f, anterior = f0, f0
    for n in range(pulsos_max):
        passo = max(0.0, anterior - f) if n else 0.02
        if f <= alvo + 0.007 or f - passo < FOLGA_MINIMA - 0.005:
            break
        # perto do alvo o pulso e mais curto, para nao passar
        fim = time.monotonic() + (0.2 if f - alvo > 0.018 else 0.13)
        try:
            while time.monotonic() < fim:
                mandar(0.018)
                time.sleep(0.04)
        finally:
            for _ in range(6):
                mandar(0.0)
                time.sleep(0.04)
        anterior, f = f, medir()
        if f is None:
            log('    avanco: perdi a medida da face; parei')
            return False
        log('    avanco: pulso %d -> folga %.1f cm' % (n + 1, 100 * f))
    log('    avanco: fim com folga %.1f cm (andou %.1f cm)' % (100 * f, 100 * (f0 - f)))
    return True
