#!/usr/bin/env python3
# Nœud ROS2 : RFNN pour l'évitement d'obstacles (poids fixes)
#
# Entrée  : position_filtree (std_msgs/Float32MultiArray) = [x, y, th, ox, oy, r]
#           pose du robot (m, rad) dans le repère monde + obstacle circulaire (centre, rayon)
#           -> si aucun obstacle : ox/oy/r = NaN (ou r < 0)
#           Le but (goal_x, goal_y) est passé en paramètre ROS.
#           d_g, d_o, theta_g, theta_o (repère robot) sont calculés dans on_inputs.
# Sorties : /rfnn/cmd_left   (std_msgs/Float32)  vitesse roue gauche [m/s]
#           /rfnn/cmd_right  (std_msgs/Float32)  vitesse roue droite [m/s]
#           /rfnn/goal_reached (std_msgs/Bool)

import math
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Float32MultiArray, Bool

#region paramètres de l'article

# Poids (2 x 16) : ligne 0 = roue droite, ligne 1 = roue gauche
WEIGHTS = {
    "A0": np.array([0.18, 0.14, 0.17, 0.03, 0.57, 0.05, 0.93, 0.73, 0.74, 0.06, 0.86, 0.84, 0.98, 0.86, 0.79, 0.51,
                    0.11, 0.40, 0.13, 0.62, 0.94, 0.30, 0.30, 0.33, 0.47, 0.65, 0.03, 0.93, 0.56, 0.85, 0.35, 0.45]).reshape(2, 16),
    "A1": np.array([0.1734749, 0.139879, 0.16984026, 0.0299983, 0.43537111, -0.07331939,
                    0.97100794, 0.77128382, 0.68365929, 0.05932225, 0.85909265, 0.83999001,
                    0.66929851, 0.66144618, 0.80818405, 0.53131974, 0.14916533, 0.4001343,
                    0.13032638, 0.62000165, 1.11649938, 0.4686799, 0.21782563, 0.24760342,
                    0.62966316, 0.65069059, 0.03144051, 0.93000911, 0.77476436, 0.97172483,
                    0.34377465, 0.44079474]).reshape(2, 16),
    "A2": np.array([1.85788204, -0.04023168, 0.18368025, -0.01531359, -1.0768813, 0.14070483,
                    1.91660431, -0.63342305, 1.59898609, 0.05241809, 0.86040119, 0.84555771,
                    0.03526862, 1.32249967, 1.11188705, 0.54402344, 0.93003762, 0.40132092,
                    0.08812711, 0.5825039, 4.72326241, 2.58296789, -0.47075566, 0.7303241,
                    -1.10055635, 0.62412264, 0.0056669, 0.91058469, 1.6630938, 1.49950611,
                    -0.06847013, 0.31224483]).reshape(2, 16),
    "A3": np.array([0.18000002, 0.14000002, 0.16999998, 0.02999998, 0.78685579, 0.26685579,
                    0.77202739, 0.57202739, 0.73999988, 0.05999988, 0.86000002, 0.84000002,
                    -0.12021532, -0.24021532, 0.9320099, 0.6520099, 0.11000001, 0.40000001,
                    0.13000005, 0.62000005, 1.06411567, 0.42411567, 0.71881253, 0.74881253,
                    0.46999997, 0.64999997, 0.02999997, 0.92999997, 0.33308584, 0.62308584,
                    0.11252788, 0.21252788]).reshape(2, 16),
}

# C donne les limites des 4 entrées : d_g = [0,10], d_o = [0,3], teta_g = [-pi/2,pi/2], teta_o = [-pi/2,pi/2]
C = np.array([[0.0, 0.0, -np.pi / 2, -np.pi / 2],
              [10.0, 3.0, np.pi / 2, np.pi / 2]])
SIGMA = np.array([5.0, 0.75, 1.0, 1.0])

# Règles floues (0 = near = right, 1 = far = left)
RULES = np.array([[(n >> 3) & 1, (n >> 2) & 1, (n >> 1) & 1, n & 1] for n in range(16)])

#endregion


def wrap(angle):
    """Ramène un angle dans [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def rfnn(s, a, alpha=2.4, beta=4.0):
    """Renvoie v = [v_droite, v_gauche] (sortie brute du RFNN), f, phi."""
    s = np.asarray(s, dtype=float)
    # Couche 2 : fonctions gaussiennes (near/far, right/left)
    u = np.exp(-((s[None, :] - C) / SIGMA[None, :]) ** 2)
    # Couche 3 : règles (ET = produit) puis normalisation
    ff = np.array([np.prod(u[RULES[n], np.arange(4)]) for n in range(16)])
    f = ff / (ff.sum() + 1e-12)
    # Couche 4 : w_on = a_on * (s1+s2+s3+s4) -> phi_o = sum_n w_on f_n
    phi = (a * s.sum()) @ f
    # Couche 5 : activation
    v = phi / (beta + alpha * np.abs(phi))
    return v, f, phi


class RFNNNode(Node):
    def __init__(self):
        super().__init__("rfnn_node")

        # Paramètres ROS (modifiables avec --ros-args -p nom:=valeur)
        self.declare_parameter("weights", "A3")      # A0, A1, A2 ou A3
        self.declare_parameter("k", 10.0)             # facteur d'échelle réel -> virtuel
        self.declare_parameter("vmin", 0.04)         # m/s
        self.declare_parameter("vmax", 0.15)         # m/s
        self.declare_parameter("v_ref", 0.38)        # sortie max du RFNN (normalisation)
        self.declare_parameter("alpha", 2.4)
        self.declare_parameter("beta", 4.0)
        self.declare_parameter("stop_dist", 0.13)    # m, distance d'arrivée (unités réelles)
        self.declare_parameter("timeout", 0.5)       # s, arrêt si plus d'entrées reçues
        self.declare_parameter("goal_x", 0.0)        # m, position du but (repère monde)
        self.declare_parameter("goal_y", 0.0)        # m, position du but (repère monde)

        name = self.get_parameter("weights").value
        if name not in WEIGHTS:
            self.get_logger().warn(f"Poids '{name}' inconnus, utilisation de A3")
            name = "A3"
        self.a = WEIGHTS[name]
        self.k = float(self.get_parameter("k").value)
        self.vmin = float(self.get_parameter("vmin").value)
        self.vmax = float(self.get_parameter("vmax").value)
        self.v_ref = float(self.get_parameter("v_ref").value)
        self.alpha = float(self.get_parameter("alpha").value)
        self.beta = float(self.get_parameter("beta").value)
        self.stop_dist = float(self.get_parameter("stop_dist").value)
        self.timeout = float(self.get_parameter("timeout").value)
        self.goal_x = float(self.get_parameter("goal_x").value)
        self.goal_y = float(self.get_parameter("goal_y").value)
        self.do_max = C[1, 1] / self.k   # seuil de détection en unités réelles

        self.sub_pos_filtre = self.create_subscription(Float32MultiArray, "entree_cmd", self.on_inputs, 10)
        self.pub_left = self.create_publisher(Float32, "rfnn/cmd_left", 10)
        self.pub_right = self.create_publisher(Float32, "rfnn/cmd_right", 10)
        self.pub_goal = self.create_publisher(Bool, "rfnn/goal_reached", 10)

        # Watchdog : stoppe le robot si les entrées n'arrivent plus
        self.last_rx = None
        self.create_timer(0.1, self.watchdog)

        self.get_logger().info(
            f"RFNN prêt (poids {name}, k={self.k}, v=[{self.vmin}, {self.vmax}] m/s, "
            f"do_max={self.do_max:.3f} m, but=({self.goal_x}, {self.goal_y}))")

    def compute(self, dg, do, thg, tho):
        """Calcule (vL, vR, arrivé) à partir des entrées en unités réelles."""
        if dg < self.stop_dist:
            return 0.0, 0.0, True

        # Aucun obstacle détecté -> seuil et angle 0 (comme dans la simu)
        if not np.isfinite(do) or do >= self.do_max:
            do, tho = self.do_max, 0.0
        do = max(do, 0.0)

        s = np.array([dg * self.k, do * self.k, thg, tho])   # passage en unités virtuelles
        v, _, _ = rfnn(s, self.a, self.alpha, self.beta)
        v = np.clip(v * self.vmax / self.v_ref, self.vmin, self.vmax)
        vR, vL = float(v[0]), float(v[1])
        return vL, vR, False

    def on_inputs(self, msg):
        if len(msg.data) != 6:
            self.get_logger().warn(f"Entrée de taille {len(msg.data)} au lieu de 6 ignorée")
            return
        x, y, th, ox, oy, r = (float(v) for v in msg.data)
        if not all(np.isfinite([x, y, th])):
            self.get_logger().warn("Pose non finie ignorée")
            return

        # But : distance et angle dans le repère robot
        dxg, dyg = self.goal_x - x, self.goal_y - y
        dg = math.hypot(dxg, dyg)
        thg = wrap(math.atan2(dyg, dxg) - th)
        # Le RFNN est défini pour theta dans [-pi/2, pi/2] : si le but est derrière,
        # on sature (le robot tourne au maximum du bon côté)
        thg = float(np.clip(thg, -math.pi / 2, math.pi / 2))

        # Obstacle : distance au bord et angle dans le repère robot
        if all(np.isfinite([ox, oy, r])) and r >= 0.0:
            dxo, dyo = ox - x, oy - y
            do = math.hypot(dxo, dyo) - r          # négatif si collision -> borné à 0 dans compute()
            tho = wrap(math.atan2(dyo, dxo) - th)
            if abs(tho) > math.pi / 2:             # obstacle derrière le robot -> ignoré
                do, tho = math.inf, 0.0
        else:
            do, tho = math.inf, 0.0

        self.last_rx = self.get_clock().now()
        vL, vR, arrived = self.compute(dg, do, thg, tho)
        self.publish(vL, vR, arrived)

    def publish(self, vL, vR, arrived=False):
        self.pub_left.publish(Float32(data=vL))
        self.pub_right.publish(Float32(data=vR))
        self.pub_goal.publish(Bool(data=arrived))

    def watchdog(self):
        if self.last_rx is None:
            return
        dt = (self.get_clock().now() - self.last_rx).nanoseconds * 1e-9
        if dt > self.timeout:
            self.publish(0.0, 0.0)
            self.get_logger().warn("Plus d'entrées reçues -> arrêt", throttle_duration_sec=2.0)


def main(args=None):
    rclpy.init(args=args)
    node = RFNNNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Arrêt des moteurs à la fermeture
        try:
            node.publish(0.0, 0.0)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
