"""Tests de la manœuvre de demi-tour (trafficbot_lane/u_turn.py), sans ROS.

Un petit simulateur cinématique fait rouler le Burger dans un couloir fermé de
60 cm (route du circuit) : odométrie (éventuellement faussée, comme quand les roues patinent), LiDAR
à 5 Hz par lancer de rayons sur les murs, commande à 20 Hz. On vérifie que le robot
se retrouve dans l'autre sens, aligné, centré, sans que sa silhouette (boîte de
collision et roues de l'URDF) ne traverse un mur.
"""

import math
import random
from types import SimpleNamespace

import pytest

from trafficbot_lane.u_turn import ANNULE, ECHEC, FINI, UTurn, UTurnParams

H = 0.30          # demi-largeur de la route du circuit (faces intérieures des murs)
FOND = 2.4        # x du mur du fond
LIDAR_X = -0.032

# Silhouette du Burger dans base_link (URDF turtlebot3_burger_pi_cam) :
# boîte de collision 14 × 14 cm centrée en x = -0.032, roues de 6,6 cm à y = ±0.08.
SILHOUETTE = [(-0.102, -0.070), (0.038, -0.070), (0.038, 0.070), (-0.102, 0.070),
              (-0.033, 0.089), (0.033, 0.089), (-0.033, -0.089), (0.033, -0.089)]


def couloir():
    """Faces intérieures des murs : (x0, y0, x1, y1)."""
    return [(-2.0, H, FOND, H), (-2.0, -H, FOND, -H), (FOND, -H, FOND, H)]


def rayon(ox, oy, dx, dy, murs, r_max):
    best = r_max
    for x0, y0, x1, y1 in murs:
        ex, ey = x1 - x0, y1 - y0
        den = dx * ey - dy * ex
        if abs(den) < 1e-12:
            continue
        t = ((x0 - ox) * ey - (y0 - oy) * ex) / den
        u = ((x0 - ox) * dy - (y0 - oy) * dx) / den
        if t > 0 and 0 <= u <= 1:
            best = min(best, t)
    return best


class Sim:
    def __init__(self, x, y, cap, murs, glissement=1.0, bruit=0.003, seed=0):
        self.x, self.y, self.cap = x, y, cap
        self.cap0 = cap
        self.murs = murs
        self.glissement = glissement   # cap odométrique = cap réel × glissement
        self.bruit = bruit
        self.rng = random.Random(seed)
        self.t = 0.0
        self.scan_id = 0
        self.scan = None
        self.jeu_min = math.inf

    def odom(self):
        return (self.x, self.y, self.cap0 + (self.cap - self.cap0) * self.glissement)

    def lidar(self):
        lx = self.x + LIDAR_X * math.cos(self.cap)
        ly = self.y + LIDAR_X * math.sin(self.cap)
        ranges = []
        for i in range(360):
            a = self.cap + math.radians(i)
            r = rayon(lx, ly, math.cos(a), math.sin(a), self.murs, 3.5)
            ranges.append(r + self.rng.gauss(0.0, self.bruit) if r < 3.5 else math.inf)
        self.scan_id += 1
        self.scan = SimpleNamespace(ranges=ranges, angle_min=0.0,
                                    angle_increment=math.radians(1.0),
                                    range_min=0.12, range_max=3.5)

    def jeu(self):
        """Distance minimale entre la silhouette et les murs (< 0 : collision)."""
        c, s = math.cos(self.cap), math.sin(self.cap)
        j = math.inf
        for px, py in SILHOUETTE:
            x = self.x + c * px - s * py
            y = self.y + s * px + c * py
            j = min(j, H - y, y + H, FOND - x)
        return j

    def avancer(self, v, w, dt):
        n = 10
        for _ in range(n):
            self.x += v * math.cos(self.cap) * dt / n
            self.y += v * math.sin(self.cap) * dt / n
            self.cap += w * dt / n
            self.jeu_min = min(self.jeu_min, self.jeu())
        self.t += dt


def executer(sim, manoeuvre, duree=30.0):
    dt = 0.05
    sim.lidar()
    k = 0
    while not manoeuvre.fini and sim.t < duree:
        if k % 4 == 0:                      # LiDAR à 5 Hz
            sim.lidar()
        v, w = manoeuvre.step(sim.t, sim.odom(), sim.scan, sim.scan_id)
        sim.avancer(v, w, dt)
        k += 1
    return manoeuvre


def ecart_cap(sim, cap_vise):
    return math.degrees(abs(math.remainder(sim.cap - cap_vise, 2 * math.pi)))


def depart_fond(dx=0.188, y=0.0, cap_deg=0.0, **kw):
    """Robot arrêté devant le mur du fond (essieu à dx du mur), comme après le suivi."""
    return Sim(FOND - dx, y, math.radians(cap_deg), couloir(), **kw)


# ----------------------------------------------------------------------
def test_demi_tour_centre():
    sim = depart_fond()
    m = executer(sim, UTurn(math.pi))
    assert m.phase == FINI, m.message
    assert ecart_cap(sim, math.pi) < 3.0
    assert abs(sim.y) < 0.02
    assert sim.jeu_min > 0.0
    assert m.angle_restant == 0.0


def test_demi_tour_decale_et_de_travers():
    sim = depart_fond(y=-0.02, cap_deg=6.0)
    m = executer(sim, UTurn(math.pi))
    assert m.phase == FINI, m.message
    assert ecart_cap(sim, math.pi) < 3.0       # aligné sur le couloir, pas sur l'odométrie
    assert abs(sim.y) <= 0.02
    assert sim.jeu_min > 0.0


def test_odometrie_qui_derive_corrigee_par_le_lidar():
    # l'odométrie surestime la rotation de 8 % (roues qui patinent)
    sim = depart_fond(glissement=1.08)
    m = executer(sim, UTurn(math.pi))
    assert m.phase == FINI, m.message
    assert ecart_cap(sim, math.pi) < 3.0
    assert sim.jeu_min > 0.0


def test_trop_pres_du_fond_recule_avant_de_tourner():
    sim = depart_fond(dx=0.11)
    m = executer(sim, UTurn(math.pi))
    assert m.phase == FINI, m.message
    assert ecart_cap(sim, math.pi) < 3.0
    assert sim.jeu_min > 0.0


def test_sens_horaire():
    sim = depart_fond()
    vu = []
    m = UTurn(-math.pi)
    sim.lidar()
    v, w = m.step(0.0, sim.odom(), sim.scan, sim.scan_id)
    vu.append(w)
    m = executer(sim, m)
    assert vu[0] < 0.0 or m.tourne < 0.0
    assert m.tourne < 0.0
    assert m.phase == FINI, m.message
    assert ecart_cap(sim, -math.pi) < 3.0


def test_monde_vide_odometrie_seule():
    sim = Sim(0.0, 0.0, 0.3, murs=[])
    m = executer(sim, UTurn(math.pi))
    assert m.phase == FINI, m.message
    assert 'odométrie seule' in m.message
    assert ecart_cap(sim, 0.3 + math.pi) < 2.5
    assert math.hypot(sim.x, sim.y) < 0.01      # sur place


def test_annulation():
    sim = depart_fond()
    m = UTurn(math.pi)
    sim.lidar()
    for i in range(10):
        m.step(i * 0.05, sim.odom(), sim.scan, sim.scan_id)
    m.annuler()
    assert m.phase == ANNULE
    assert m.step(1.0, sim.odom(), sim.scan, sim.scan_id) == (0.0, 0.0)


def test_delai_depasse_si_le_robot_ne_tourne_pas():
    sim = depart_fond()
    m = UTurn(math.pi, UTurnParams(timeout=2.0))
    sim.lidar()
    t = 0.0
    while not m.fini and t < 5.0:
        m.step(t, sim.odom(), sim.scan, sim.scan_id)   # robot bloqué : pose figée
        t += 0.05
    assert m.phase == ECHEC
    assert 'délai' in m.message
    assert m.step(t, sim.odom()) == (0.0, 0.0)


def test_attend_l_odometrie():
    m = UTurn(math.pi)
    assert m.step(0.0, None) == (0.0, 0.0)
    assert not m.fini


@pytest.mark.parametrize('y, cap_deg', [(0.01, -4.0), (-0.015, 3.0), (0.02, 0.0), (0.08, 3.0), (-0.10, -5.0)])
def test_divers_departs(y, cap_deg):
    sim = depart_fond(y=y, cap_deg=cap_deg, seed=7)
    m = executer(sim, UTurn(math.pi))
    assert m.phase == FINI, m.message
    assert ecart_cap(sim, math.pi) < 3.0
    assert sim.jeu_min > 0.0
