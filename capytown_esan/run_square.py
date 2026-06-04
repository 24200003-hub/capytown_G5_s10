#!/usr/bin/env python3
"""
run_square.py - Ejecuta el cuadrado de RC-1 (lazo abierto), graba la trayectoria
de /odom y al terminar grafica trayectoria vs cuadrado ideal + error de cierre.

  >>> TECLA 'q' = PARADA DE EMERGENCIA en cualquier momento <<<

Movimiento: por cada lado avanza `side` metros y gira 90 grados, 4 lados x `laps`
vueltas, SIN detenerse entre vueltas (lazo abierto, por tiempo). El robot NO usa
/odom para corregirse; solo se graba para graficar y medir el error de cierre.

USO (dentro del contenedor, con bringup corriendo y ROS_DOMAIN_ID exportado):
    # para darle play simple:
    python3 run_square.py
    # o como nodo:
    ros2 run capytown_esan run_square
    # si /odom no existe y es /odom_raw:
    ros2 run capytown_esan run_square --ros-args -p odom_topic:=/odom_raw

Parametros (todos opcionales):
    side (1.0 m) · v_lin (0.1 m/s) · v_ang (0.5 rad/s) · laps (3) ·
    odom_topic (/odom) · out_png (trayectoria_cuadrado.png)

NOTA sobre el error: el error que calcula este script es el de CIERRE SEGUN /odom
(inicio vs fin de la trayectoria estimada). El error fisico real se mide aparte con
cinta metrica y va a mano en el informe; los dos no tienen por que coincidir
(esa diferencia es justo parte del analisis del reto).
"""
import math
import os
import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

import matplotlib
if not os.environ.get('DISPLAY'):
    matplotlib.use('Agg')   # headless: solo guarda a archivo
import matplotlib.pyplot as plt


class SquareRunner(Node):
    def __init__(self):
        super().__init__('run_square')
        self.declare_parameter('side', 1.25)
        self.declare_parameter('v_lin', 0.30)
        self.declare_parameter('v_ang', 0.50)
        self.declare_parameter('turn_dir', -1.0)   # 1.0 = izquierda (CCW) · -1.0 = derecha (CW)
        self.declare_parameter('laps', 3)
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('brake_s', 0.4)
        self.declare_parameter('odom_topic', '/odom_raw')
        self.declare_parameter('out_png', 'trayectoria_cuadrado.png')

        self.side = float(self.get_parameter('side').value)
        self.v_lin = float(self.get_parameter('v_lin').value)
        self.v_ang = float(self.get_parameter('v_ang').value)
        self.turn_dir = float(self.get_parameter('turn_dir').value)
        self.laps = int(self.get_parameter('laps').value)
        self.rate = float(self.get_parameter('rate_hz').value)
        self.brake_s = float(self.get_parameter('brake_s').value)
        self.out_png = self.get_parameter('out_png').value
        odom_topic = self.get_parameter('odom_topic').value

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.sub = self.create_subscription(Odometry, odom_topic, self._odom_cb, 50)
        self.xs, self.ys = [], []
        self.abort = False

    def _odom_cb(self, msg):
        self.xs.append(msg.pose.pose.position.x)
        self.ys.append(msg.pose.pose.position.y)

    # ---- parada de emergencia ----
    def _check_q(self):
        dr, _, _ = select.select([sys.stdin], [], [], 0)
        if dr and sys.stdin.read(1) == 'q':
            self.abort = True
            self.get_logger().warn('>>> PARADA DE EMERGENCIA (q) <<<')

    def stop(self):
        for _ in range(10):
            self.pub.publish(Twist())
            rclpy.spin_once(self, timeout_sec=0.02)

    def _drive(self, vx, wz, duration):
        """Publica (vx, wz) por `duration` s de TIEMPO REAL, grabando odom y vigilando 'q'."""
        tw = Twist()
        tw.linear.x = vx
        tw.angular.z = wz
        period = 1.0 / self.rate
        end = time.monotonic() + duration
        while time.monotonic() < end:
            if self.abort:
                return
            self._check_q()
            if self.abort:
                return
            self.pub.publish(tw)
            rclpy.spin_once(self, timeout_sec=0.0)   # procesa /odom sin bloquear ni acelerar el loop
            time.sleep(period)

    def run_square(self):
        t_fwd_1_1 = 1.2 / self.v_lin
        t_fwd_1_4 = 1.4 / self.v_lin
        t_turn = (math.pi / 2.0) / self.v_ang

        self.get_logger().info(
            f'Modo estricto activo. {self.laps} vueltas. Lado 1: 1.1m. Lado 2: 1.4m. Lado 3: 1.4m. Pulsa q para parar.')

        for lap in range(self.laps):
            if self.abort:
                break
            self.get_logger().info(f'--- vuelta {lap + 1}/{self.laps} ---')

            # --- MANIOBRA EXPLICITA ---

            # Lado 1: Avanzar, frenar, girar
            if self.abort: break
            self.get_logger().info('Lado 1: Avanzando 1.1 metros')
            self._drive(self.v_lin, 0.0, 1.37 / self.v_lin)
            self._drive(0.0, 0.0, self.brake_s)
            self._drive(0.0, self.v_ang * self.turn_dir, 3.55)
            self._drive(0.0, 0.0, self.brake_s)

            # Lado 2: Avanzar , frena, gira
            if self.abort: break
            self.get_logger().info('Lado 2: Avanzando 1.4 metros')
            self._drive(self.v_lin, 0.0, 1.45 / self.v_lin)
            self._drive(0.0, 0.0, self.brake_s)
            self._drive(0.0, self.v_ang * self.turn_dir, 3.65)
            self._drive(0.0, 0.0, self.brake_s)

            # Lado 3: Avanzar, frena, gira
            if self.abort: break
            self.get_logger().info('Lado 3: Avanzando 1.4 metros')
            self._drive(self.v_lin, 0.0, 1.41 / self.v_lin)
            self._drive(0.0, 0.0, self.brake_s)
            self._drive(0.0, self.v_ang * self.turn_dir, 3.65)
            self._drive(0.0, 0.0, self.brake_s)

            # Lado 4: Tramo final para cerrar el circuito, frena, gira
            if self.abort: break
            self.get_logger().info('Lado 4: Retorno')
            self._drive(self.v_lin, 0.0, 1.45 / self.v_lin)
            self._drive(0.0, 0.0, self.brake_s)
            self._drive(0.0, self.v_ang * self.turn_dir, 3.75)
            self._drive(0.0, 0.0, self.brake_s)

            #Segunda vuelta
            if self.abort: break
            self.get_logger().info('Lado 1: Avanzando 1.1 metros')
            self._drive(self.v_lin, 0.0, 1.43 / self.v_lin)
            self._drive(0.0, 0.0, self.brake_s)
            self._drive(0.0, self.v_ang * self.turn_dir, 3.68)
            self._drive(0.0, 0.0, self.brake_s)

            # Lado 2: Avanzar, frena, gira
            if self.abort: break
            self.get_logger().info('Lado 2: Avanzando 1.4 metros')
            self._drive(self.v_lin, 0.0, 1.435 / self.v_lin)
            self._drive(0.0, 0.0, self.brake_s)
            self._drive(0.0, self.v_ang * self.turn_dir, 3.8)
            self._drive(0.0, 0.0, self.brake_s)

            # Lado 3: Avanzar, frena, gira
            if self.abort: break
            self.get_logger().info('Lado 3: Avanzando 1.4 metros')
            self._drive(self.v_lin, 0.0, 1.45 / self.v_lin)
            self._drive(0.0, 0.0, self.brake_s)
            self._drive(0.0, self.v_ang * self.turn_dir, 3.75)
            self._drive(0.0, 0.0, self.brake_s)

            # Lado 4: Tramo final para cerrar el circuito, frena, gira
            if self.abort: break
            self.get_logger().info('Lado 4: Retorno')
            self._drive(self.v_lin, 0.0, 1.4 / self.v_lin)
            self._drive(0.0, 0.0, self.brake_s)
            self._drive(0.0, self.v_ang * self.turn_dir, 3.78)
            self._drive(0.0, 0.0, self.brake_s)

            #tercera vuelta
            if self.abort: break
            self.get_logger().info('Lado 1: Avanzando 1.1 metros')
            self._drive(self.v_lin, 0.0, 1.43 / self.v_lin)
            self._drive(0.0, 0.0, self.brake_s)
            self._drive(0.0, self.v_ang * self.turn_dir, 3.7)
            self._drive(0.0, 0.0, self.brake_s)

            # Lado 2: Avanzar, frena, gira
            if self.abort: break
            self.get_logger().info('Lado 2: Avanzando 1.4 metros')
            self._drive(self.v_lin, 0.0, 1.45 / self.v_lin)
            self._drive(0.0, 0.0, self.brake_s)
            self._drive(0.0, self.v_ang * self.turn_dir, 3.8)
            self._drive(0.0, 0.0, self.brake_s)

            # Lado 3: Avanzar, frena, gira
            if self.abort: break
            self.get_logger().info('Lado 3: Avanzando 1.4 metros')
            self._drive(self.v_lin, 0.0, 1.4 / self.v_lin)
            self._drive(0.0, 0.0, self.brake_s)
            self._drive(0.0, self.v_ang * self.turn_dir, 3.8)
            self._drive(0.0, 0.0, self.brake_s)

            # Lado 4: Tramo final para cerrar el circuito, frena, gira
            if self.abort: break
            self.get_logger().info('Lado 4: Retorno')
            self._drive(self.v_lin, 0.0, 1.4 / self.v_lin)
            self._drive(0.0, 0.0, self.brake_s)
            self._drive(0.0, self.v_ang * self.turn_dir, 3.8)
            self._drive(0.0, 0.0, self.brake_s)
        self.stop()

    def plot(self):
        if not self.xs:
            self.get_logger().error(
                'No se grabo ningun punto de odometria. El topico de odom probablemente '
                'no es /odom. Reintenta con: -p odom_topic:=/odom_raw  (o el que aparezca '
                'en `ros2 topic list`).')
            return
        fig, ax = plt.subplots(figsize=(6, 6))
        ax.plot(self.xs, self.ys, '-', color='#B85042', lw=1.5, label='trayectoria /odom')
        s = self.side
        ideal = [(0, 0), (s, 0), (s, s), (0, s), (0, 0)]
        ax.plot([p[0] for p in ideal], [p[1] for p in ideal], '--',
                color='#5C6D3A', label='cuadrado ideal')
        ax.scatter([self.xs[0]], [self.ys[0]], c='green', s=60, zorder=5, label='inicio')
        ax.scatter([self.xs[-1]], [self.ys[-1]], c='red', s=60, zorder=5, label='fin')
        ax.set_aspect('equal')
        ax.grid(True, alpha=0.3)
        ax.legend()
        ax.set_xlabel('x [m]')
        ax.set_ylabel('y [m]')
        title = 'Trayectoria RC-1' + ('  (PARADA DE EMERGENCIA)' if self.abort else '')
        ax.set_title(title)

        dx = self.xs[-1] - self.xs[0]
        dy = self.ys[-1] - self.ys[0]
        err = math.hypot(dx, dy)
        ax.annotate(f'error de cierre (odom) = {err * 100:.1f} cm',
                    xy=(0.05, 0.95), xycoords='axes fraction', fontsize=10,
                    bbox=dict(boxstyle='round', fc='wheat', alpha=0.8))

        out = os.path.abspath(self.out_png)
        fig.savefig(out, dpi=150, bbox_inches='tight')
        print('\n' + '=' * 56)
        print(f' Imagen guardada en: {out}')
        print(f' Error de cierre (segun /odom): dx={dx * 100:+.1f} cm, '
              f'dy={dy * 100:+.1f} cm, total={err * 100:.1f} cm')
        print(' (El error FISICO real se mide con cinta y va a mano en el informe.)')
        print('=' * 56)

        if os.environ.get('DISPLAY'):
            try:
                plt.show()
            except Exception as e:
                print(f'(No se pudo abrir ventana: {e}. Revisa el PNG guardado.)')


def main():
    settings = termios.tcgetattr(sys.stdin)
    rclpy.init()
    node = SquareRunner()
    try:
        tty.setcbreak(sys.stdin.fileno())   # lee teclas sin Enter (para la 'q')
        node.run_square()
    except KeyboardInterrupt:
        node.abort = True
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.stop()
        node.plot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()