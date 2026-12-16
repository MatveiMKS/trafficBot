"""Tests de l'anti-collision au LiDAR, sans ROS : `python3 -m pytest test`."""

import math

from trafficbot_decision.robots_lidar import AntiCollision, ParametresLidar, chercher_robots

PAS = math.radians(1.0)
RMAX = 3.5
P = ParametresLidar()


def scan(murs=(), robots=(), n=360):
    """Lancer de rayons depuis (0, 0) : murs = segments, robots = disques de 3,5 cm."""
    out = []
    for i in range(n):
        ux, uy = math.cos(i * PAS), math.sin(i * PAS)
        r = math.inf
        for x1, y1, x2, y2 in murs:
            dx, dy = x2 - x1, y2 - y1
            det = ux * -dy + uy * dx
            if abs(det) < 1e-9:
                continue
            k = (x1 * -dy + y1 * dx) / det
            s = (ux * y1 - uy * x1) / det
            if k > 0 and 0 <= s <= 1:
                r = min(r, k)
        for cx, cy in robots:
            b = cx * ux + cy * uy
            h = 0.035 ** 2 - (cx * cx + cy * cy - b * b)
            if b > 0 and h >= 0:
                r = min(r, b - math.sqrt(h))
        out.append(r if r < RMAX else math.inf)
    return out


COULOIR = ((-4, 0.3, 4, 0.3), (-4, -0.3, 4, -0.3))
# entrée d'un carrefour centré à 45 cm devant
CARREFOUR = ((-4, 0.3, 0.15, 0.3), (-4, -0.3, 0.15, -0.3), (0.15, 0.3, 0.15, 4),
             (0.15, -0.3, 0.15, -4), (0.75, 0.3, 4, 0.3), (0.75, -0.3, 4, -0.3),
             (0.75, 0.3, 0.75, 4), (0.75, -0.3, 0.75, -4))


def voir(murs, robots=()):
    return chercher_robots(scan(murs, robots), 0.0, PAS, RMAX, P)


# ----------------------------------------------------------------------
# Reconnaître un robot
# ----------------------------------------------------------------------
def test_robot_devant_dans_le_couloir():
    for d in (0.3, 0.45, 0.6, 1.0):
        vus = voir(COULOIR, [(d, 0.0)])
        assert len(vus) == 1 and math.dist(vus[0], (d, 0.0)) < 0.03, d


def test_robot_derriere_a_cheval_sur_le_debut_et_la_fin_du_scan():
    vus = chercher_robots(scan(COULOIR, [(0.5, 0.0)]), math.pi, PAS, RMAX, P)
    assert len(vus) == 1 and math.dist(vus[0], (-0.5, 0.0)) < 0.03


def test_murs_jamais_pris_pour_un_robot():
    fond = COULOIR + ((0.35, -0.3, 0.35, 0.3),)
    for murs in (COULOIR, fond, CARREFOUR):
        assert voir(murs) == []


def test_robot_a_l_entree_d_une_autre_branche():
    vus = voir(CARREFOUR, [(0.45, -0.45)])
    assert len(vus) == 1 and math.dist(vus[0], (0.45, -0.45)) < 0.03


def test_zero_du_vrai_lidar_vaut_rien_devant():
    s = [0.0 if v == math.inf else v for v in scan((), [(0.5, 0.0)])]
    assert len(chercher_robots(s, 0.0, PAS, RMAX, P)) == 1


def test_amas_au_bord_d_un_trou_ignore():
    s = scan(COULOIR, [(0.5, 0.0)])
    s[5:95] = [-math.inf] * 90              # quart aveugle du gpu_lidar
    assert chercher_robots(s, 0.0, PAS, RMAX, P) == []


# ----------------------------------------------------------------------
# Règles
# ----------------------------------------------------------------------
class Essai:
    """Robot immobile en (0, 0), cap +x ; position(t) donne l'autre robot (LiDAR)."""

    def __init__(self, **kw):
        self.r = AntiCollision(ParametresLidar(decalage_lidar=0.0, **kw))
        self.t = 0.0

    def avancer(self, duree, position, etat='SUIVRE', entree=False, inter=False, pose=None):
        out, t0 = [], self.t
        while self.t < t0 + duree - 1e-9:
            self.t += 0.2
            x, y, cap = pose(self.t - t0) if pose else (0.0, 0.0, 0.0)
            autre = position(self.t - t0) if position else None
            amas = []
            if autre:
                dx, dy = autre[0] - x, autre[1] - y
                amas = [(math.cos(cap) * dx + math.sin(cap) * dy,
                         -math.sin(cap) * dx + math.cos(cap) * dy)]
            out.append(self.r.calculer(self.t, amas, (x, y, cap), etat, entree, inter))
        return out


def test_distance_au_robot_devant_confirmee_au_deuxieme_scan():
    out = Essai().avancer(0.4, lambda t: (0.5, 0.0))
    assert out[0].robot_devant is None
    assert abs(out[1].robot_devant - 0.5) < 1e-6


def test_robot_sur_le_cote_pas_devant():
    assert Essai().avancer(0.6, lambda t: (0.2, 0.5))[-1].robot_devant is None


def test_cede_a_un_robot_au_centre_tant_qu_il_y_est():
    out = Essai().avancer(6.0, lambda t: (0.45, 0.1), 'CEDER_PASSAGE', entree=True)
    assert all(c.ceder for c in out[1:])


def test_ne_cede_pas_hors_des_intersections():
    assert not any(c.ceder for c in Essai().avancer(2.0, lambda t: (0.45, 0.0)))


def test_cede_a_un_robot_qui_arrive_puis_passe_quand_il_est_sorti():
    e = Essai()
    arrive = e.avancer(3.0, lambda t: (0.45, -0.85 + 0.12 * t), 'CEDER_PASSAGE', entree=True)
    assert all(c.ceder for c in arrive[1:])
    sort = e.avancer(5.0, lambda t: (0.45, -0.49 + 0.2 * t), 'CEDER_PASSAGE', entree=True)
    assert not sort[-1].ceder


def test_robot_arrete_a_gauche_on_passe_avant_celui_de_droite():
    def attente(y):
        out = Essai().avancer(5.0, lambda t: (0.45, y), 'CEDER_PASSAGE', entree=True)
        return next(i for i, c in enumerate(out) if i > 1 and not c.ceder) * 0.2
    assert 0.8 <= attente(0.45) <= 1.6
    assert 2.2 <= attente(-0.45) <= 3.2


def test_au_stop_le_delai_ne_compte_qu_une_fois_le_stop_fini():
    e = Essai()
    out = e.avancer(3.0, lambda t: (0.45, -0.45), 'ARRET_STOP', entree=True)
    assert all(c.ceder for c in out[1:])
    out = e.avancer(1.6, lambda t: (0.45, -0.45), 'CEDER_PASSAGE', entree=True)
    assert all(c.ceder for c in out)


def test_engage_dans_l_intersection_on_ne_cede_plus():
    out = Essai().avancer(1.0, lambda t: (0.45, 0.2), 'CHOIX_BRANCHE', entree=True, inter=True)
    assert not any(c.ceder for c in out)


def approche(e):
    """L'autre vient vers nous à 0,1 m/s, puis s'arrête à 45 cm."""
    e.avancer(3.0, lambda t: (0.75 - 0.1 * t, 0.0))


def test_face_a_face_demi_tour_apres_le_delai_du_robot():
    for delai in (2.0, 12.0):
        e = Essai(delai_face_a_face=delai)
        approche(e)
        out = e.avancer(delai + 2.0, lambda t: (0.45, 0.0), 'DISTANCE_SECURITE')
        k = next(i for i, c in enumerate(out) if c.face_a_face) * 0.2
        assert delai - 0.5 <= k <= delai + 1.2, (delai, k)


def test_en_file_derriere_un_robot_arrete_pas_de_demi_tour():
    # on le rattrape : il est immobile dans l'odométrie, donc pas en approche
    e = Essai()
    e.avancer(3.0, lambda t: (0.85, 0.0), pose=lambda t: (0.13 * t, 0.0, 0.0))
    out = e.avancer(20.0, lambda t: (0.85, 0.0), 'DISTANCE_SECURITE',
                    pose=lambda t: (0.4, 0.0, 0.0))
    assert not any(c.face_a_face for c in out)


def test_l_autre_a_fait_demi_tour_et_s_eloigne_on_reste():
    e = Essai(delai_face_a_face=12.0)
    approche(e)
    e.avancer(4.0, lambda t: (0.45, 0.0), 'DISTANCE_SECURITE')
    out = e.avancer(4.0, lambda t: (0.45 + 0.12 * t, 0.0), 'DISTANCE_SECURITE')
    out += e.avancer(15.0, lambda t: (0.93, 0.0), 'DISTANCE_SECURITE')
    assert not any(c.face_a_face for c in out)


def test_blocage_sans_approche_finit_par_un_demi_tour():
    out = Essai().avancer(36.0, lambda t: (0.4, 0.0), 'DISTANCE_SECURITE')
    assert not out[int(28 / 0.2)].face_a_face and out[-1].face_a_face
