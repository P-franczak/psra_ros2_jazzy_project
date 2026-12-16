
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, Twist
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


class LineFollowerStanley(Node):

    DEFAULTS = {
        # Sterowanie Stanley
        'speed': 0.8,
        'min_speed': 0.3,
        'k': 1.0,                    # wzmocnienie regulatora
        'ks': 0.5,                   # stala zmiekczajaca [m/s]
        'curve_speed_gain': 1.0,
        'max_accel': 0.3,            # maksymalne przyspieszenie [m/s^2]
        'max_decel': 1.2,            # maksymalne hamowanie [m/s^2]
        'max_angular_accel': 3.0,    # zmiana predkosci katowej [rad/s^2]
        'wheelbase': 0.325,
        'steering_limit': 0.42,

        # Odzyskiwanie linii
        'lost_timeout': 0.3,
        'recovery_timeout': 4.0,
        'recovery_speed': 0.3,
        'recovery_curvature': 0.8,

        # Detekcja linii
        'line_rgb': [250, 215, 20],
        'color_tolerance': 70,
        'min_line_pixels': 2,
        'roi_top_frac': 0.55,
        'n_scanlines': 24,
        'min_points': 3,
        'max_point_dist': 3.0,

        # Geometria kamery
        'camera_height': 0.12,
        'camera_pitch_deg': 0.0,
        'camera_x_offset': 0.395,
        'camera_y_offset': 0.0,

        'base_frame': 'base_footprint',
    }

    def __init__(self):
        super().__init__('line_follower_stanley')

        for name, default in self.DEFAULTS.items():
            self.declare_parameter(name, default)
            setattr(self, name, self.get_parameter(name).value)

        self.add_on_set_parameters_callback(
            self._parameters_callback)

        self.K = None
        self.track_u = None

        # Aktualnie publikowana, wygladzona komenda
        self.last_cmd = Twist()

        # Docelowa komenda wyznaczona przez regulator
        self.target_cmd = Twist()

        self.last_valid_time = None
        self.last_control_time = None

        # Rzeczywista predkosc wynikajaca z aktualnej komendy
        self.last_v = 0.0

        self.last_far_y = 0.0
        self.recovering = False

        self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self.image_callback,
            qos_profile_sensor_data)

        self.create_subscription(
            CameraInfo,
            '/camera/color/camera_info',
            self.info_callback,
            10)

        self.cmd_pub = self.create_publisher(
            Twist, '/cmd_vel', 10)

        self.target_pub = self.create_publisher(
            PointStamped,
            '/line_follower/target',
            10)

        self.mask_pub = self.create_publisher(
            Image, '/line_follower/mask', 1)

        self.create_timer(
            1.0 / 30.0,
            self.publish_loop)

        self.get_logger().info(
            'Line follower (Stanley) uruchomiony.')

    # ---------------------------------------------------------
    # Parametry
    # ---------------------------------------------------------

    def _parameters_callback(self, params):
        for p in params:
            if p.name in self.DEFAULTS:
                setattr(self, p.name, p.value)
                self.get_logger().info(
                    f'Zaktualizowano {p.name} = {p.value}')

        return SetParametersResult(successful=True)

    # ---------------------------------------------------------
    # Kamera
    # ---------------------------------------------------------

    def info_callback(self, msg):
        self.K = (
            msg.k[0],
            msg.k[4],
            msg.k[2],
            msg.k[5]
        )

    def decode_image(self, msg):
        if msg.encoding not in ('rgb8', 'bgr8'):
            self.get_logger().warning(
                f'Nieobslugiwane kodowanie: {msg.encoding}',
                throttle_duration_sec=2.0)
            return None

        data = np.frombuffer(msg.data, dtype=np.uint8)
        img = data.reshape(
            msg.height, msg.step)[:, :msg.width * 3]

        img = img.reshape(
            msg.height, msg.width, 3)

        if msg.encoding == 'bgr8':
            img = img[:, :, ::-1]

        return img

    def publish_mask(self, mask, v0, h, w, header):
        full = np.zeros((h, w), dtype=np.uint8)
        full[v0:] = mask.astype(np.uint8) * 255

        out = Image()
        out.header = header
        out.height = h
        out.width = w
        out.encoding = 'mono8'
        out.step = w
        out.data = full.tobytes()

        self.mask_pub.publish(out)

    def extract_line_points(self, img, header):
        """
        Zwraca punkty linii (X, Y) w metrach,
        względem tylnej osi pojazdu.
        X - do przodu, Y - w lewo.
        Punkty uporzadkowane od najblizszego.
        """

        h, w, _ = img.shape
        v0 = int(h * self.roi_top_frac)

        target = np.array(
            self.line_rgb, dtype=np.int16)

        diff = np.abs(
            img[v0:].astype(np.int16) - target
        ).max(axis=2)

        mask = diff <= self.color_tolerance

        if self.mask_pub.get_subscription_count() > 0:
            self.publish_mask(mask, v0, h, w, header)

        fx, fy, cx, cy = self.K

        pitch = math.radians(self.camera_pitch_deg)
        sp, cp = math.sin(pitch), math.cos(pitch)

        rows = np.linspace(
            h - 1, v0, self.n_scanlines).astype(int)

        track_u = (
            self.track_u
            if self.track_u is not None
            else w / 2.0
        )

        pts = []

        for r in rows:
            cols = np.flatnonzero(mask[r - v0])

            if len(cols) < self.min_line_pixels:
                continue

            runs = np.split(
                cols,
                np.where(np.diff(cols) > 1)[0] + 1)

            runs = [
                run for run in runs
                if len(run) >= self.min_line_pixels
            ]

            if not runs:
                continue

            centers = np.array(
                [run.mean() for run in runs])

            u = float(
                centers[np.argmin(
                    np.abs(centers - track_u))])

            track_u = u

            xn = (u - cx) / fx
            yn = (float(r) - cy) / fy

            fwd = cp - yn * sp
            down = sp + yn * cp

            if down <= 1e-3:
                continue

            t = self.camera_height / down

            X = t * fwd + self.camera_x_offset
            Y = -t * xn + self.camera_y_offset

            if X <= 0.0:
                continue

            if math.hypot(X, Y) > self.max_point_dist:
                continue

            pts.append((X, Y))

        if pts:
            self.track_u = track_u

        return pts

    # ---------------------------------------------------------
    # Stanley
    # ---------------------------------------------------------

    def calculate_stanley(self, pts, velocity):
        """
        Oblicza kat skretu wedlug regulatora Stanleya.

        Punkty sciezki sa wzgledem tylnej osi.
        Punkt odniesienia Stanleya znajduje sie
        na przedniej osi: (wheelbase, 0).

        Zwraca:
            delta - kat skretu [rad]
            e     - blad poprzeczny [m]
            psi   - blad kursu [rad]
            target - najblizszy punkt sciezki
        """

        p = np.asarray(pts, dtype=float)

        front = np.array(
            [self.wheelbase, 0.0])

        best_dist = float('inf')
        best_point = None
        best_i = None

        # Szukanie najblizszego punktu na odcinkach
        for i in range(len(p) - 1):
            a = p[i]
            b = p[i + 1]

            segment = b - a
            length_sq = float(np.dot(segment, segment))

            if length_sq < 1e-8:
                continue

            t = float(
                np.dot(front - a, segment) / length_sq)

            t = max(0.0, min(1.0, t))

            q = a + t * segment

            dist = float(
                np.linalg.norm(front - q))

            if dist < best_dist:
                best_dist = dist
                best_point = q
                best_i = i

        if best_point is None:
            raise ValueError('Nie mozna wyznaczyc kierunku sciezki')

        # Kierunek wyznaczony z kilku sasiednich punktow
        # zamiast z pojedynczego odcinka
        i0 = max(0, best_i - 1)
        i1 = min(len(p) - 1, best_i + 2)

        tangent = p[i1] - p[i0]

        tangent_norm = np.linalg.norm(tangent)

        if tangent_norm < 1e-8:
            raise ValueError('Niepoprawny kierunek stycznej')

        tangent = tangent / tangent_norm

        # Sciezka powinna byc skierowana do przodu
        if tangent[0] < 0.0:
            tangent = -tangent

        # Kierunek sciezki wzgledem osi pojazdu
        path_heading = math.atan2(
            tangent[1], tangent[0])

        # Blad kursu: orientacja pojazdu minus orientacja sciezki
        psi = path_heading

        # Lewa normalna do kierunku sciezki
        normal_left = np.array([
            -tangent[1],
            tangent[0]
        ])

        # Dodatni e oznacza, ze sciezka jest po lewej
        # stronie przedniej osi pojazdu
        e = float(
            np.dot(best_point - front, normal_left))

        # Prawo sterowania Stanleya
        correction = math.atan2(
            self.k * e,
            self.ks + max(0.0, velocity)
        )

        delta = psi + correction

        # Ograniczenie kata skretu
        delta = max(
            -self.steering_limit,
            min(self.steering_limit, delta)
        )

        return delta, e, psi, best_point

    # ---------------------------------------------------------
    # Callback obrazu
    # ---------------------------------------------------------

    def image_callback(self, msg):
        if self.K is None:
            self.get_logger().warning(
                'Brak camera_info - czekam',
                throttle_duration_sec=1.0)
            return

        img = self.decode_image(msg)

        if img is None:
            return

        pts = self.extract_line_points(img, msg.header)

        if len(pts) < self.min_points:
            self.get_logger().warning(
                'Nie widze linii',
                throttle_duration_sec=1.0)
            return

        try:
            delta, e, psi, target = self.calculate_stanley(
                pts, self.last_v)
        except ValueError as ex:
            self.get_logger().warning(str(ex))
            return

        # Kat skretu -> krzywizna toru
        kappa = (
            math.tan(delta) / self.wheelbase
        )

        # Predkosc zależna od krzywizny
        v = self.speed / (
            1.0 + self.curve_speed_gain * abs(kappa)
        )

        v = max(
            self.min_speed,
            min(self.speed, v)
        )

        # Model kinematyczny:
        # omega = v * tan(delta) / wheelbase
        w = v * kappa

        # Ustawienie komendy docelowej.
        # Publish loop bedzie do niej plynnie dochodzil.
        self.target_cmd = Twist()
        self.target_cmd.linear.x = float(v)
        self.target_cmd.angular.z = float(w)

        self.last_far_y = float(pts[-1][1])
        self.last_valid_time = self.get_clock().now()

        tp = PointStamped()
        tp.header.stamp = msg.header.stamp
        tp.header.frame_id = self.base_frame

        tp.point.x = float(target[0])
        tp.point.y = float(target[1])

        self.target_pub.publish(tp)

        self.get_logger().info(
            f'Stanley: e={e:+.3f} m '
            f'psi={math.degrees(psi):+.1f} deg '
            f'delta={math.degrees(delta):+.1f} deg '
            f'v={v:.2f} w={w:.2f}',
            throttle_duration_sec=0.25)

    # ---------------------------------------------------------
    # Watchdog i odzyskiwanie linii
    # ---------------------------------------------------------

    def publish_loop(self):
      now = self.get_clock().now()

      # Wyznaczenie czasu od poprzedniego cyklu
      if self.last_control_time is None:
          dt = 1.0 / 30.0
      else:
          dt = (
              now - self.last_control_time
          ).nanoseconds / 1e9

      self.last_control_time = now

      # Zabezpieczenie przed skokiem czasu
      dt = max(0.0, min(dt, 0.1))

      desired_cmd = Twist()

      if self.last_valid_time is not None:
          age = (
              now - self.last_valid_time
          ).nanoseconds / 1e9

          if age <= self.lost_timeout:
              self.recovering = False

              desired_cmd = self.target_cmd

          elif age <= self.lost_timeout + self.recovery_timeout:
              side = (
                  1.0 if self.last_far_y >= 0.0 else -1.0
              )

              if not self.recovering:
                  self.recovering = True
                  self.track_u = None

                  self.get_logger().warning(
                      'Linia zgubiona - szukam w '
                      + ('lewo' if side > 0 else 'prawo')
                  )

              desired_cmd.linear.x = float(
                  self.recovery_speed
              )

              desired_cmd.angular.z = float(
                  side
                  * self.recovery_curvature
                  * self.recovery_speed
              )

          else:
              self.track_u = None

      # ------------------------------------------
      # Wygladzanie predkosci liniowej
      # ------------------------------------------

      current_v = self.last_cmd.linear.x
      target_v = desired_cmd.linear.x

      if target_v >= current_v:
          rate = self.max_accel
      else:
          rate = self.max_decel

      max_dv = max(0.0, rate) * dt

      dv = max(
          -max_dv,
          min(max_dv, target_v - current_v)
      )

      self.last_cmd.linear.x = current_v + dv

      # ------------------------------------------
      # Wygladzanie predkosci katowej
      # ------------------------------------------

      current_w = self.last_cmd.angular.z
      target_w = desired_cmd.angular.z

      max_dw = max(
          0.0,
          self.max_angular_accel
      ) * dt

      dw = max(
          -max_dw,
          min(max_dw, target_w - current_w)
      )

      self.last_cmd.angular.z = current_w + dw

      # Aktualizacja rzeczywistej predkosci
      self.last_v = self.last_cmd.linear.x

      # Publikacja wygladzonej komendy
      self.cmd_pub.publish(self.last_cmd)


def main(args=None):
    rclpy.init(args=args)

    node = LineFollowerStanley()

    try:
        rclpy.spin(node)

    except (KeyboardInterrupt, ExternalShutdownException):
        pass

    finally:
        if rclpy.ok():
            node.cmd_pub.publish(Twist())
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
