"""Manœuvre de demi-tour dans le couloir, sans dépendance à ROS (#8, issue 2.4).

Le couloir fait 30 cm. Le Burger (boîte de collision 14 × 14 cm décalée de 3,2 cm
vers l'arrière, roues à ±8 cm) balaie en pivotant sur place un disque de 12,4 cm
de rayon autour du milieu de l'essieu : il tient dans le couloir s'il est à moins
de 2,6 cm du centre. La manœuvre enchaîne :

1. DEGAGEMENT : si un obstacle devant l'essieu entre dans le disque balayé (mur du
   fond trop proche), recul en ligne droite, au plus `distance_recul_max`.
2. ROTATION : pivot de l'angle demandé, mesuré à l'odométrie. Le centre de
   rotation est placé sur l'axe du couloir (v = ω · décalage), ce qui réduit le
   balayage quand le robot n'est pas parfaitement centré.
3. ALIGNEMENT : l'odométrie dérive (glissement des roues), le LiDAR corrige. Le
   robot s'arrête, attend des scans pris à l'arrêt, mesure l'angle des murs
   latéraux (même ajustement que le suivi de couloir) et corrige le cap à
   l'odométrie. Recommence jusqu'à être aligné à `tolerance_alignement_deg`.
4. RECENTRAGE : si le robot est décalé de plus de `tolerance_centrage` (distances
   gauche et droite différentes), il avance doucement en se recentrant (même
   commande que le suivi de couloir), au plus `distance_recentrage_max`, puis
   repasse par l'alignement.

Sans murs (monde vide), les étapes LiDAR sont sautées : seule l'odométrie compte.
Angles en radians, positif = sens trigo (vers la gauche). Repère du robot :
x devant, y à gauche, origine au milieu de l'essieu (base_link).
"""

import math
from dataclasses import dataclass, field, replace

from trafficbot_lane.corridor import Params, Pid, analyse, heading_error, lateral_error

# Phases (publiées dans les journaux et le message de résultat)
DEGAGEMENT = 'degagement'
ROTATION = 'rotation'
ALIGNEMENT = 'alignement'
RECENTRAGE = 'recentrage'
FINI = 'fini'
ECHEC = 'echec'
ANNULE = 'annule'
TERMINALES = (FINI, ECHEC, ANNULE)


@dataclass
class UTurnParams:
    # --- Géométrie du robot (URDF turtlebot3_burger_pi_cam du prof) ---
    rayon_balayage: float = 0.124     # m, point le plus loin de l'essieu (coin arrière)
    marge: float = 0.005              # m, en plus du rayon de balayage
    lidar_x: float = -0.032           # m, position du LiDAR dans base_link
    # --- Dégagement ---
    vitesse_recul: float = 0.04       # m/s
    distance_recul_max: float = 0.10  # m
    # --- Rotation (odométrie) ---
    vitesse_rotation: float = 1.0     # rad/s, maximum
    vitesse_rotation_min: float = 0.25  # rad/s, en dessous le patin arrière accroche
    acceleration: float = 2.0         # rad/s², rampe de départ
    k_rotation: float = 2.5           # rad/s par rad restant (ralentit en fin de rotation)
    tolerance_rotation_deg: float = 2.0
    pivot_centre: bool = True         # centre de rotation sur l'axe du couloir
    decalage_pivot_max: float = 0.03  # m
    # --- Alignement (LiDAR) ---
    alignement: bool = True
    tolerance_alignement_deg: float = 3.0
    correction_max_deg: float = 25.0  # au-delà, la mesure LiDAR n'est pas crue
    scans_attente: int = 2            # scans reçus à l'arrêt avant de mesurer
    essais_alignement: int = 4
    # Secteur de l'ajustement des murs latéraux (±, autour de ±90°). Plus étroit que
    # celui du suivi de couloir (40°) : près du fond d'un cul-de-sac de 60 cm, les
    # rayons à 130° touchent déjà le mur du fond et faussent l'ajustement.
    fit_half_deg_alignement: float = 25.0
    vitesse_alignement_min: float = 0.15  # rad/s
    # --- Recentrage ---
    recentrage: bool = True
    tolerance_centrage: float = 0.02  # m, |dG - dD| / 2
    vitesse_recentrage: float = 0.05  # m/s
    distance_recentrage_max: float = 0.20  # m
    # --- Divers ---
    timeout: float = 25.0             # s, la manœuvre échoue au-delà
    corridor: Params = field(default_factory=Params)


def normaliser(a):
    """Angle ramené dans [-π, π[."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def points_base(scan, lidar_x):
    """Points du scan dans base_link (x, y), rayons valides seulement."""
    pts = []
    for i, r in enumerate(scan.ranges):
        if math.isnan(r) or math.isinf(r) or r < scan.range_min or r >= scan.range_max:
            continue
        a = scan.angle_min + i * scan.angle_increment
        pts.append((r * math.cos(a) + lidar_x, r * math.sin(a)))
    return pts


def degagement_requis(pts, centre_y, p):
    """Vrai si un point devant l'essieu entre dans le disque balayé par la rotation."""
    lim = p.rayon_balayage + p.marge
    return any(x > 0.0 and math.hypot(x, y - centre_y) < lim for x, y in pts)


def jeu_lateral(pts, centre_y, p):
    """Plus petit écart (m) entre le disque balayé et un point du scan."""
    if not pts:
        return math.inf
    return min(math.hypot(x, y - centre_y) for x, y in pts) - p.rayon_balayage


class UTurn:
    """Demi-tour pas à pas : `step` à chaque cycle de commande (20 Hz).

    Entrées de `step` : t (s), pose de l'odométrie (x, y, cap) ou None, dernier
    scan (objet avec ranges, angle_min, angle_increment, range_min, range_max) ou
    None, et son numéro (incrémenté à chaque scan reçu). Sortie : (v, ω).
    """

    def __init__(self, angle=math.pi, params=None, log=None):
        self.p = params or UTurnParams()
        self.angle = angle if abs(angle) > 1e-3 else math.pi
        self.sens = 1.0 if self.angle > 0 else -1.0
        self.log = log or (lambda msg: None)
        self.phase = None
        self.message = ''
        self.t0 = None
        self.cap_prec = None      # cap odométrique au cycle précédent
        self.tourne = 0.0         # angle tourné depuis le début (rad, cumulé)
        self.cible = self.angle   # angle à atteindre (corrigé par le LiDAR)
        self.depart = None        # (x, y) au début de la phase en cours
        self.decalage = 0.0       # m, axe du couloir à gauche de l'essieu
        self.w_prec = 0.0
        self.t_prec = None
        self.scan_vu = None       # numéro du dernier scan traité
        self.scans_arret = 0      # scans reçus depuis l'arrêt (alignement)
        self.mesure = True        # alignement : True = à l'arrêt, on mesure
        self.essais = 0
        self.correction = 0.0     # rad, corrections LiDAR cumulées
        self.recentre = False     # le recentrage a déjà eu lieu
        # analyse des murs : paramètres du suivi de couloir, secteur d'ajustement réduit
        self.analyse_p = replace(self.p.corridor, fit_half_deg=self.p.fit_half_deg_alignement)
        self.pid = Pid(self.p.corridor.kp, self.p.corridor.ki, self.p.corridor.kd,
                       self.p.corridor.max_angular)
        self.jeu_min = math.inf   # plus petit jeu mesuré pendant la rotation (m)
        self.cmd_recentrage = (0.0, 0.0)  # commande du recentrage, recalculée à chaque scan
        self.t_scan_prec = None

    # ------------------------------------------------------------------
    @property
    def fini(self):
        return self.phase in TERMINALES

    @property
    def succes(self):
        return self.phase == FINI

    @property
    def angle_restant(self):
        if self.phase in (None, DEGAGEMENT):
            return abs(self.angle)
        if self.fini:
            return 0.0
        return abs(self.cible - self.tourne)

    def annuler(self):
        if not self.fini:
            self._terminer(ANNULE, 'demi-tour annulé')

    # ------------------------------------------------------------------
    def _aller(self, phase, pose=None):
        self.log(f'demi-tour : {self.phase or "début"} -> {phase}')
        self.phase = phase
        self.depart = (pose[0], pose[1]) if pose else None
        self.w_prec = 0.0

    def _terminer(self, phase, message):
        self.message = message
        self._aller(phase)

    def _distance(self, pose):
        if self.depart is None or pose is None:
            return 0.0
        return math.hypot(pose[0] - self.depart[0], pose[1] - self.depart[1])

    def _rampe(self, w, dt):
        """Limite l'accélération angulaire (le robot ne patine pas au départ)."""
        dw = self.p.acceleration * dt
        w = max(self.w_prec - dw, min(self.w_prec + dw, w)) if dw > 0 else w
        self.w_prec = w
        return w

    def _pivot(self, restant, dt):
        """Rotation commandée à l'odométrie vers `restant` (rad, signé)."""
        w = self.p.k_rotation * restant
        w_min = self.p.vitesse_rotation_min if self.phase == ROTATION \
            else self.p.vitesse_alignement_min
        mag = max(w_min, min(self.p.vitesse_rotation, abs(w)))
        w = self._rampe(math.copysign(mag, restant), dt)
        v = w * self.decalage if self.phase == ROTATION else 0.0
        return v, w

    # ------------------------------------------------------------------
    def step(self, t, pose, scan=None, scan_id=None):
        if self.fini:
            return 0.0, 0.0
        if self.t0 is None:
            self.t0 = t
        dt = 0.0 if self.t_prec is None else max(0.0, t - self.t_prec)
        self.t_prec = t
        if t - self.t0 > self.p.timeout:
            self._terminer(ECHEC, f'délai dépassé ({self.p.timeout:.0f} s) en {self.phase}')
            return 0.0, 0.0
        if pose is None:
            return 0.0, 0.0           # pas encore d'odométrie : on attend

        # angle tourné, cumulé (l'odométrie repasse par ±π)
        if self.cap_prec is not None:
            self.tourne += normaliser(pose[2] - self.cap_prec)
        self.cap_prec = pose[2]

        nouveau = scan is not None and scan_id != self.scan_vu
        if nouveau:
            self.scan_vu = scan_id

        if self.phase is None:
            self._debut(pose, scan)
        if self.phase == DEGAGEMENT:
            return self._degagement(pose, scan, nouveau)
        if self.phase == ROTATION:
            return self._rotation(pose, scan, nouveau, dt)
        if self.phase == ALIGNEMENT:
            return self._alignement(pose, scan, nouveau, dt)
        if self.phase == RECENTRAGE:
            return self._recentrage(pose, scan, nouveau, dt)
        return 0.0, 0.0

    # ------------------------------------------------------------------
    def _debut(self, pose, scan):
        if scan is not None and self.p.pivot_centre:
            an = analyse(scan, self.analyse_p)
            lat = lateral_error(an, self.p.corridor) if an.a_left is not None \
                and an.a_right is not None else None
            if lat is not None:
                # lat = dG - dD : > 0 quand l'axe du couloir est à gauche
                m = self.p.decalage_pivot_max
                self.decalage = max(-m, min(m, lat / 2.0))
        pts = points_base(scan, self.p.lidar_x) if scan is not None else []
        if degagement_requis(pts, self.decalage, self.p):
            self._aller(DEGAGEMENT, pose)
            return
        self._aller(ROTATION, pose)
        jeu = jeu_lateral(pts, self.decalage, self.p)
        if jeu < self.p.marge:
            self.log(f'demi-tour : jeu de {100 * jeu:.1f} cm seulement, '
                     'le robot risque de frotter (pas centré dans le couloir ?)')

    def _degagement(self, pose, scan, nouveau):
        if nouveau:
            pts = points_base(scan, self.p.lidar_x)
            if not degagement_requis(pts, self.decalage, self.p):
                self._aller(ROTATION, pose)
                return 0.0, 0.0
        if self._distance(pose) >= self.p.distance_recul_max:
            self.log('demi-tour : recul maximal atteint, rotation quand même')
            self._aller(ROTATION, pose)
            return 0.0, 0.0
        return -self.p.vitesse_recul, 0.0

    def _rotation(self, pose, scan, nouveau, dt):
        if nouveau:
            pts = points_base(scan, self.p.lidar_x)
            # le centre de rotation est fixe dans le monde : pendant la rotation,
            # il reste à `decalage` à gauche de l'essieu
            self.jeu_min = min(self.jeu_min, jeu_lateral(pts, self.decalage, self.p))
        restant = self.cible - self.tourne
        if abs(restant) < math.radians(self.p.tolerance_rotation_deg):
            if self.p.alignement and scan is not None:
                self._entrer_alignement(pose)
            else:
                self._terminer(FINI, self._bilan('odométrie seule'))
            return 0.0, 0.0
        return self._pivot(restant, dt)

    def _entrer_alignement(self, pose):
        self._aller(ALIGNEMENT, pose)
        self.mesure = True
        self.scans_arret = 0

    def _alignement(self, pose, scan, nouveau, dt):
        if not self.mesure:
            # correction du cap à l'odométrie, vers la cible fixée par le LiDAR
            restant = self.cible - self.tourne
            if abs(restant) < math.radians(1.0):
                self.mesure = True
                self.scans_arret = 0
                self.w_prec = 0.0
                return 0.0, 0.0
            return self._pivot(restant, dt)

        # à l'arrêt : on laisse passer des scans pris pendant le mouvement
        if not nouveau:
            return 0.0, 0.0
        self.scans_arret += 1
        if self.scans_arret < self.p.scans_attente:
            return 0.0, 0.0

        an = analyse(scan, self.analyse_p)
        cap = heading_error(an)
        if cap is None:
            self._terminer(FINI, self._bilan('pas de mur latéral, odométrie seule'))
            return 0.0, 0.0
        if abs(cap) < math.radians(self.p.tolerance_alignement_deg):
            lat = lateral_error(an, self.p.corridor)
            if (self.p.recentrage and not self.recentre and lat is not None
                    and an.a_left is not None and an.a_right is not None
                    and abs(lat) / 2.0 > self.p.tolerance_centrage):
                self.recentre = True
                self.pid.reset()
                self.t_scan_prec = None
                self.cmd_recentrage = (0.0, 0.0)
                self._aller(RECENTRAGE, pose)
                return 0.0, 0.0
            self._terminer(FINI, self._bilan(
                f'aligné à {math.degrees(cap):+.1f}°'
                + (f', décalé de {100 * lat / 2:+.1f} cm' if lat is not None else '')))
            return 0.0, 0.0

        self.essais += 1
        if self.essais > self.p.essais_alignement:
            self._terminer(FINI, self._bilan(
                f'alignement imparfait ({math.degrees(cap):+.1f}°) après '
                f'{self.p.essais_alignement} essais'))
            return 0.0, 0.0
        if abs(self.correction + cap) > math.radians(self.p.correction_max_deg):
            self._terminer(FINI, self._bilan(
                f'correction LiDAR de {math.degrees(cap):+.0f}° refusée '
                '(murs mal vus), odométrie seule'))
            return 0.0, 0.0
        # cap > 0 : le couloir part vers la gauche, il faut tourner à gauche
        self.correction += cap
        self.cible = self.tourne + cap
        self.mesure = False
        return 0.0, 0.0

    def _recentrage(self, pose, scan, nouveau, dt):
        if self._distance(pose) >= self.p.distance_recentrage_max:
            self.log('demi-tour : recentrage incomplet (distance maximale)')
            self._entrer_alignement(pose)
            return 0.0, 0.0
        if not nouveau:
            return self.cmd_recentrage    # commande gardée jusqu'au scan suivant
        an = analyse(scan, self.analyse_p)
        # un seul mur fiable (l'autre rejoint le mur du fond dans le secteur) : on
        # longe celui-là, l'autre est remplacé par un mur virtuel à corridor_width
        lat = lateral_error(an, self.p.corridor)
        if lat is None:
            self._entrer_alignement(pose)
            return 0.0, 0.0
        if abs(lat) / 2.0 <= self.p.tolerance_centrage / 2.0:
            self._entrer_alignement(pose)
            return 0.0, 0.0
        c = self.p.corridor
        err = (heading_error(an) or 0.0) + math.atan(c.k_lateral * lat)
        t_scan = self.t_prec
        dt_scan = 0.0 if self.t_scan_prec is None else t_scan - self.t_scan_prec
        self.t_scan_prec = t_scan
        v = self.p.vitesse_recentrage
        w_lim = max(0.0, (v - c.min_wheel_speed) / (c.wheel_separation / 2))
        w = max(-w_lim, min(w_lim, self.pid(err, dt_scan)))
        self.cmd_recentrage = (v, w)
        return v, w

    def _bilan(self, detail):
        return (f'demi-tour de {math.degrees(self.tourne):+.0f}° '
                f'(odométrie), {detail}')
