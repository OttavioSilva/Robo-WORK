"""ALINHAR_SIMPLES (27/11 madrugada): alinhamento na mesa sem precisar ver as PONTAS da face.
Ajusta uma reta aos pontos do LiDAR logo a frente do para-choque (|y| <= 0,25 m) e gira UMA vez o angulo dela
(pela /odom, a IMU entra no yaw), se passar de `tol_graus`. Lado fica para a plataforma Y da garra (+-10 cm).
Publica em /cmd_vel (o Collision Monitor travaria o giro colado na mesa): giro limitado a 25 graus e 6 s."""
import math
import time

LX, LY, PARA_CHOQUE = 0.330, 0.005, 0.375


def medir_reta(scans, y_lim=0.25, x_max=1.0):
    """-> (angulo para girar em rad (+ = esquerda), folga do para-choque no eixo em m, n pontos) ou None."""
    P = []
    for s in scans:
        for i, r in enumerate(s.ranges):
            if not math.isfinite(r) or r < 0.12:
                continue
            a = s.angle_min + i * s.angle_increment
            x, y = LX + r * math.cos(a), LY + r * math.sin(a)
            if PARA_CHOQUE - 0.03 < x < x_max and abs(y) <= y_lim:
                P.append((x, y))
    if len(P) < 15:
        return None
    # reta x = a + b*y; descarta pontos longe (outra coisa atras) e reajusta
    for _ in range(2):
        n = len(P)
        my, mx = sum(p[1] for p in P) / n, sum(p[0] for p in P) / n
        syy = sum((p[1] - my) ** 2 for p in P)
        if syy < 1e-4:
            return None
        b = sum((p[1] - my) * (p[0] - mx) for p in P) / syy
        a = mx - b * my
        P2 = [p for p in P if abs(p[0] - (a + b * p[1])) < 0.03]
        if len(P2) < 15:
            return None
        P = P2
    return -math.atan(b), a - PARA_CHOQUE, len(P)


def alinhar(no, pub, scans_de, log=print, tol_graus=3.0, w=0.18):
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    yaw = [None]

    def ao_odom(m):
        q = m.pose.pose.orientation
        yaw[0] = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    sub = no.create_subscription(Odometry, '/odom', ao_odom, 20)

    def mandar(wz):
        m = TwistStamped()
        m.header.stamp = no.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.twist.angular.z = float(wz)
        pub.publish(m)

    def medir():
        scans_de.clear()
        fim = time.monotonic() + 1.2
        while time.monotonic() < fim:
            rclpy.spin_once(no, timeout_sec=0.05)
        return medir_reta(scans_de)

    try:
        for tentativa in range(2):
            m = medir()
            if m is None:
                log('    alinhar: nao vejo uma face reta a frente; nao giro')
                return False
            ang, fol, n = m
            log('    alinhar: face a %.0f graus, folga %.1f cm (%d pontos)' % (math.degrees(ang), 100 * fol, n))
            if abs(ang) <= math.radians(tol_graus):
                return True
            if abs(ang) > math.radians(25) or yaw[0] is None:
                log('    alinhar: angulo grande demais ou sem /odom; nao giro')
                return False
            y0, alvo = yaw[0], ang - math.copysign(math.radians(1.0), ang)   # para 1 grau antes (inercia)
            t0 = time.monotonic()
            try:
                while time.monotonic() - t0 < 6.0:
                    rclpy.spin_once(no, timeout_sec=0.02)
                    feito = math.atan2(math.sin(yaw[0] - y0), math.cos(yaw[0] - y0))
                    if abs(feito) >= abs(alvo):
                        break
                    mandar(math.copysign(w, ang))
                    time.sleep(0.03)
            finally:
                for _ in range(8):
                    mandar(0.0)
                    time.sleep(0.03)
            log('    alinhar: girei %.1f graus' % math.degrees(math.atan2(math.sin(yaw[0] - y0), math.cos(yaw[0] - y0))))
        return True
    finally:
        no.destroy_subscription(sub)
