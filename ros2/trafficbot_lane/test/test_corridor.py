"""Tests du cœur du suivi de couloir sur des scans synthétiques.

Un petit lancer de rayons sur des murs en segments (repère du robot : x devant,
y à gauche) reproduit les situations du circuit : ligne droite, intersections,
virage, cul-de-sac. Couloir de 60 cm (H = 30 cm de chaque côté de l'axe).
"""

import math
import os
from dataclasses import replace
from types import SimpleNamespace

import pytest

from trafficbot_lane.corridor import (DROITE, GAUCHE, TOUT_DROIT, Debounce, ExitLatch,
                                      IntersectionSettle, Params, Pid, TurnState, analyse, command, fit_wall,
                                      heading_error, lateral_error, mask_inf_blocks)

H = 0.30      # demi-largeur du couloir (faces intérieures des murs)
L = 3.0       # longueur des murs « infinis » (la portée du LiDAR est de 3,5 m)


def raycast(segments, n=360, max_range=3.5, min_range=0.12):
    ranges = []
    for i in range(n):
        a = 2 * math.pi * i / n
        dx, dy = math.cos(a), math.sin(a)
        best = math.inf
        for (x1, y1), (x2, y2) in segments:
            ex, ey = x2 - x1, y2 - y1
            den = dx * ey - dy * ex
            if abs(den) < 1e-12:
                continue
            t = (x1 * ey - y1 * ex) / den            # distance le long du rayon
            u = (x1 * dy - y1 * dx) / den            # position sur le segment
            if t > 0 and 0 <= u <= 1:
                best = min(best, t)
        if best < min_range:
            best = -math.inf
        elif best > max_range:
            best = math.inf
        ranges.append(best)
    return SimpleNamespace(ranges=ranges, angle_min=0.0, angle_increment=2 * math.pi / n,
                           range_min=min_range, range_max=max_range)


def straight(offset=0.0, x0=-L, x1=L):
    """Couloir rectiligne ; offset > 0 : robot décalé vers la droite."""
    return [((x0, H + offset), (x1, H + offset)), ((x0, -H + offset), (x1, -H + offset))]


def rotate(segs, deg):
    """Murs vus par un robot tourné de deg (> 0 : robot tourné vers la gauche)."""
    c, s = math.cos(math.radians(-deg)), math.sin(math.radians(-deg))
    return [((x1 * c - y1 * s, x1 * s + y1 * c), (x2 * c - y2 * s, x2 * s + y2 * c))
            for (x1, y1), (x2, y2) in segs]


def shift(segs, dx):
    """Robot reculé de dx le long de l'axe x (dx > 0 : les murs se rapprochent)."""
    return [((x1 + dx, y1), (x2 + dx, y2)) for (x1, y1), (x2, y2) in segs]


def mirror(segs):
    return [((x1, -y1), (x2, -y2)) for (x1, y1), (x2, y2) in segs]


def t_ouest():
    """J1 depuis l'ouest, robot au centre de l'intersection : mur droit continu,
    ouverture à gauche (branche nord) de x = -H à H."""
    return [((-L, -H), (L, -H)), ((-L, H), (-H, H)), ((H, H), (L, H)),
            ((-H, H), (-H, L)), ((H, H), (H, L))]


def pid():
    return Pid(3.5, 0.0, 0.0, 1.2)


# ------------------------------------------------------------------ suivi de couloir
def test_ligne_droite_centree():
    an = analyse(raycast(straight()))
    assert abs(an.d_left - H) < 0.01 and abs(an.d_right - H) < 0.01
    assert an.openings == [TOUT_DROIT]
    assert not an.dead_end
    assert abs(lateral_error(an)) < 0.01


def test_robot_decale_a_droite_tourne_a_gauche():
    an = analyse(raycast(straight(offset=0.08)))      # murs décalés : robot à droite
    assert lateral_error(an) > 0.1
    v, w = command(an, pid(), 0.2)
    assert w > 0 and v > 0


def test_cap_de_travers_est_corrige():
    an = analyse(raycast(rotate(straight(), -10)))    # robot centré, tourné de 10° à droite
    assert abs(lateral_error(an)) < 0.01
    assert abs(heading_error(an) - math.radians(10)) < math.radians(2)
    v, w = command(an, Pid(2.0, 0.0, 0.0, 1.2), 0.2)
    assert w > 0.2


def test_ouverture_a_gauche_longe_le_mur_droit():
    an = analyse(raycast(t_ouest()))
    assert an.left_open and not an.right_open
    assert an.openings == [GAUCHE, TOUT_DROIT]
    assert abs(lateral_error(an)) < 0.02             # mur virtuel à 60 cm du mur droit


def test_ouverture_pas_encore_confirmee_ne_fait_pas_braquer():
    # ouverture à gauche vue par ce scan, mais pas encore confirmée par l'anti-rebond
    an = replace(analyse(raycast(t_ouest())), left_open=False)
    assert an.a_left is None
    assert abs(lateral_error(an)) < 0.02
    v, w = command(an, pid(), 0.2)
    assert abs(w) < 0.15


def test_ajustement_incline_rejete():
    # points d'un mur incliné de 60° par rapport au cap (bord d'une ouverture) : rejeté
    bs = [(a, 0.40 / math.cos(math.radians(a - 30))) for a in range(50, 75)]
    assert fit_wall(bs, 0.9, 8, 30.0, 0.015) is None


# ------------------------------------------------------------------ cul-de-sac et T
def test_cul_de_sac():
    segs = straight(x1=0.20) + [((0.20, -H), (0.20, H))]
    an = analyse(raycast(segs))
    assert an.dead_end and an.openings == []
    assert command(an, pid(), 0.2) == (0.0, 0.0)     # fond atteint : arrêt


def test_cul_de_sac_approche_le_fond():
    segs = straight(x1=0.70) + [((0.70, -H), (0.70, H))]
    an = analyse(raycast(segs))
    assert an.dead_end and an.openings == []
    v, w = command(an, pid(), 0.2)
    assert 0 < v <= Params().dead_end_speed


def pied_du_t(avant_centre):
    """Robot au pied d'un T, à avant_centre du centre de l'intersection : murs du pied
    jusqu'à avant_centre - H, mur du fond à avant_centre + H, murs proches des branches."""
    c = avant_centre
    return [((-L, H), (c - H, H)), ((-L, -H), (c - H, -H)),
            ((c + H, -L), (c + H, L)),
            ((c - H, H), (c - H, L)), ((c - H, -H), (c - H, -L))]


def test_t_par_le_pied_tourne_du_cote_prefere():
    an = analyse(raycast(pied_du_t(0.0)))             # au centre de l'intersection
    assert an.openings == [GAUCHE, DROITE]
    v, w = command(an, pid(), 0.2, Params(preferred_turn=DROITE), TurnState())
    assert w < 0 and v == 0                           # à droite, sur place
    v, w = command(an, pid(), 0.2, Params(preferred_turn=GAUCHE), TurnState())
    assert w > 0


def test_t_par_le_pied_avance_d_abord_au_centre():
    an = analyse(raycast(pied_du_t(0.25)))            # encore 25 cm avant le centre
    v, w = command(an, pid(), 0.2, Params(), TurnState())
    assert v > 0 and w == 0


def test_pied_du_t_n_est_pas_un_cul_de_sac():
    # robot à 50 cm du centre : murs du pied, mur du fond à 80 cm, branches au-delà
    an = analyse(raycast(pied_du_t(0.50)))
    assert not an.at_intersection
    assert not an.dead_end
    assert an.openings == [TOUT_DROIT]


def test_virage_n_est_pas_un_cul_de_sac():
    # virage à gauche de rayon 1 m (axe), robot qui avance dans le virage
    R = 1.0
    segs = []
    for r in (R - H, R + H):
        pts = [(r * math.sin(math.radians(a)), R - r * math.cos(math.radians(a)))
               for a in range(-30, 181, 3)]
        segs += list(zip(pts, pts[1:]))
    for k in (0.25, 0.5, 0.75):
        ang = k * math.pi / 2
        rx, ry = R * math.sin(ang), R - R * math.cos(ang)
        c, s = math.cos(-ang), math.sin(-ang)
        local = [(((x1 - rx) * c - (y1 - ry) * s, (x1 - rx) * s + (y1 - ry) * c),
                  ((x2 - rx) * c - (y2 - ry) * s, (x2 - rx) * s + (y2 - ry) * c))
                 for (x1, y1), (x2, y2) in segs]
        an = analyse(raycast(local))
        assert not an.dead_end, k
        assert not an.left_open and not an.right_open, k
        assert TOUT_DROIT in an.openings, k
        assert not an.junction_ahead, k


def blind(scan, first, last):
    """Rayons first..last (degrés, peut passer par 0) mis à -inf (secteur aveugle)."""
    ranges = list(scan.ranges)
    for deg in range(first, last + 1):
        ranges[deg % len(ranges)] = -math.inf
    return SimpleNamespace(**{**vars(scan), 'ranges': ranges})


def test_mask_inf_blocks():
    inf = -math.inf
    r = [1.0, inf, 1.0] + [inf] * 5 + [1.0]
    out = mask_inf_blocks(r, 4)
    assert out[1] == inf                                # isolé : gardé
    assert all(math.isnan(v) for v in out[3:8])         # bloc : ignoré
    # bloc qui passe par l'indice 0 (devant du robot)
    r = [inf] * 3 + [1.0] * 4 + [inf] * 2
    out = mask_inf_blocks(r, 5)
    assert all(math.isnan(out[i]) for i in (0, 1, 2, 7, 8))
    assert mask_inf_blocks(r, 0) == r
    assert all(math.isnan(v) for v in mask_inf_blocks([inf] * 6, 3))


DATA = os.path.join(os.path.dirname(__file__), 'data')


def load_scan(name):
    """Scan enregistré dans Gazebo : angle_min angle_increment range_min range_max,
    puis les distances (-INF / INF pour les infinis)."""
    with open(os.path.join(DATA, name)) as f:
        head, ranges = f.read().split('\n')[:2]
    angle_min, angle_increment, range_min, range_max = map(float, head.split())
    conv = {'-INF': -math.inf, 'INF': math.inf}
    return SimpleNamespace(ranges=[conv.get(t) or float(t) for t in ranges.split()],
                           angle_min=angle_min, angle_increment=angle_increment,
                           range_min=range_min, range_max=range_max)


def test_secteur_aveugle_du_gpu_lidar_dans_un_virage():
    # Scan réel de Gazebo à l'entrée du virage SE (3.61, 0.01, cap 8°) : tout le
    # quart avant (315° à 44°) vaut -inf alors que le mur extérieur est à ~20 cm.
    scan = load_scan('scan_virage_se_aveugle.txt')
    assert sum(r == -math.inf for r in scan.ranges) == 90
    # Quand le robot s'est arrêté, le rayon à 45° valait 0.27 m (ici 0.98 m, entre
    # deux segments du mur) : les deux diagonales étaient bouchées.
    stuck = SimpleNamespace(**{**vars(scan), 'ranges': list(scan.ranges)})
    stuck.ranges[45] = 0.27
    pid = Pid(3.5, 0.0, 0.2, 1.2)
    p = Params()
    for s in (scan, stuck):
        an = analyse(s)
        assert an.front_blind
        assert not an.dead_end
        assert TOUT_DROIT in an.openings
        v, w = command(an, pid, 0.2)
        assert v == pytest.approx(p.max_linear * p.blind_speed_ratio)
    # sans la correction (inf_block_min = 0) : -inf = obstacle à 12 cm, cul-de-sac
    # et arrêt, comme observé
    old = Params(inf_block_min=0)
    an0 = analyse(stuck, old)
    assert an0.dead_end and an0.openings == []
    assert command(an0, pid, 0.2, old) == (0.0, 0.0)


def test_cote_aveugle_n_est_pas_une_ouverture():
    # quart gauche aveugle (45° à 134°) dans une ligne droite : pas d'ouverture à
    # gauche (vu en simulation : fausse intersection dans le virage SE)
    an = analyse(blind(raycast(straight()), 45, 134))
    assert not an.left_open and an.a_left is None
    assert not an.at_intersection
    assert an.a_right is not None and an.openings == [TOUT_DROIT]


def test_devant_aveugle_sans_mur_lateral_ne_fonce_pas():
    # carrefour (aucun mur latéral) et devant aveugle : rien ne guide le robot, il
    # ne doit pas supposer la voie libre
    walls = [((0.6, -1.0), (0.6, 1.0))]                 # un mur à 60 cm, rien d'autre
    an = analyse(blind(raycast(walls), -45, 44))
    assert not an.front_blind and not an.front_open
    v, _ = command(an, Pid(3.5, 0.0, 0.2, 1.2), 0.2)
    assert v <= Params().turn_approach_speed


def test_vrai_mur_trop_proche_reste_un_obstacle():
    # Gazebo, rendu logiciel : robot qui tourne contre le mur du fond de la voie
    # est, 36 à 53 rayons -inf (mur réellement à moins de 12 cm) : pas un bug
    scan = blind(raycast(straight()), -26, 26)            # 53 rayons
    an = analyse(scan)
    assert not an.front_blind
    assert an.front_min == pytest.approx(scan.range_min)


def test_inf_isole_reste_un_obstacle_proche():
    scan = blind(raycast(straight()), -2, 2)            # 5 rayons -inf devant
    an = analyse(scan)
    assert not an.front_blind
    assert an.front_min == pytest.approx(scan.range_min)


def t_par_la_gauche(x_lidar):
    """Couloir vers +x, branche à gauche de x=1.70 à 2.30 (J1 venant de l'ouest).

    Murs vus d'un LiDAR placé à x_lidar sur l'axe du couloir.
    """
    segs = [((-1.0, -H), (4.0, -H)),                   # mur droit continu
            ((-1.0, H), (1.70, H)), ((2.30, H), (4.0, H)),   # mur gauche ouvert
            ((1.70, H), (1.70, 2.0)), ((2.30, H), (2.30, 2.0))]  # murs de la branche
    return raycast([((x1 - x_lidar, y1), (x2 - x_lidar, y2)) for (x1, y1), (x2, y2) in segs])


def test_entree_d_intersection_vue_avant_d_y_etre():
    # loin : rien ; ~20 cm avant l'ouverture : junction_ahead, pas encore
    # at_intersection ; dans l'ouverture : at_intersection
    assert not analyse(t_par_la_gauche(0.80)).junction_ahead
    assert not analyse(t_par_la_gauche(1.40)).junction_ahead
    an = analyse(t_par_la_gauche(1.52))
    assert an.junction_ahead and not an.at_intersection
    assert analyse(t_par_la_gauche(2.0)).at_intersection


def test_pas_d_entree_d_intersection_en_ligne_droite():
    assert not analyse(raycast(straight())).junction_ahead
    assert not analyse(raycast(straight(offset=0.08))).junction_ahead


def test_debounce():
    d = Debounce(2)
    assert [d(x) for x in (True, False, True, True, False, True)] == \
        [False, False, False, True, True, True]


# ------------------------------------------------------------------ ouvertures stables
def test_intersection_publiee_seulement_quand_les_ouvertures_sont_stables():
    st = IntersectionSettle(3)
    scans = [(False, 'tout_droit'), (False, 'tout_droit'),
             (True, 'droite'), (True, 'droite'),
             (True, 'gauche,droite'), (True, 'gauche,droite'), (True, 'gauche,droite'),
             (True, 'gauche,droite')]
    at, published = [], []
    for inter, op in scans:
        a, o = st.update(inter, op)
        at.append(a)
        if o is not None:
            published.append(o)
    assert 'droite' not in published                  # ouvertures incomplètes jamais publiées
    assert published == ['tout_droit', 'gauche,droite']
    assert at == [False] * 7 + [True]


def test_intersection_se_termine_sans_attente():
    st = IntersectionSettle(2)
    for _ in range(4):
        st.update(True, 'gauche,tout_droit')
    assert st.update(True, 'gauche,tout_droit')[0]
    at, out = st.update(False, 'tout_droit')          # sortie : immédiat
    assert not at and out == 'tout_droit'


def test_ouvertures_hors_intersection_passent_a_chaque_changement():
    st = IntersectionSettle(3)
    assert st.update(False, 'tout_droit') == (False, 'tout_droit')
    assert st.update(False, 'tout_droit') == (False, None)
    assert st.update(False, '') == (False, '')        # cul-de-sac : publié tout de suite


# ------------------------------------------------------------------ choix de branche (#10)
def test_centre_de_l_ouverture_atteint_90_degres_en_face_de_la_branche():
    au_centre = analyse(raycast(t_ouest()))
    avant = analyse(raycast(shift(t_ouest(), 0.20)))      # robot 20 cm avant le centre
    assert au_centre.gap_left is not None and abs(au_centre.gap_left - 90) < 8
    assert avant.gap_left is not None and avant.gap_left < 80
    assert au_centre.gap_right is None                    # mur droit continu


def test_choix_gauche_pivote_en_face_de_l_ouverture():
    st = TurnState()
    st.choice = GAUCHE
    st.yaw = 0.0
    v, w = command(analyse(raycast(t_ouest())), pid(), 0.2, Params(), st)
    assert v == 0 and w > 0 and st.turning and st.sign > 0


def test_choix_gauche_avant_l_ouverture_continue_en_longeant_le_mur_droit():
    st = TurnState()
    st.choice = GAUCHE
    st.yaw = 0.0
    an = analyse(raycast(shift(t_ouest(), 0.20)))         # ouverture vue, pas encore en face
    assert an.left_open and an.gap_left < 85
    v, w = command(an, pid(), 0.2, Params(), st)
    assert not st.turning and 0 < v <= Params().junction_speed


def test_choix_droite_symetrique():
    st = TurnState()
    st.choice = DROITE
    st.yaw = 0.0
    v, w = command(analyse(raycast(mirror(t_ouest()))), pid(), 0.2, Params(), st)
    assert v == 0 and w < 0 and st.turning and st.sign < 0


def test_choix_tout_droit_ne_pivote_pas():
    st = TurnState()
    st.choice = TOUT_DROIT
    st.yaw = 0.0
    v, w = command(analyse(raycast(t_ouest())), pid(), 0.2, Params(), st)
    assert not st.turning and v > 0 and abs(w) < 0.15


def test_choix_sur_une_ouverture_inexistante_est_ignore():
    st = TurnState()
    st.choice = DROITE                                    # mur droit continu : pas d'ouverture
    st.yaw = 0.0
    v, w = command(analyse(raycast(t_ouest())), pid(), 0.2, Params(), st)
    assert not st.turning and v > 0


def test_la_rotation_s_arrete_a_90_degres_d_odometrie():
    st = TurnState()
    st.choice = GAUCHE
    st.yaw = 10.0
    an = analyse(raycast(t_ouest()))
    command(an, pid(), 0.2, Params(), st)                 # démarre la rotation
    assert st.turning and st.start_yaw == 10.0
    st.yaw = 60.0                                         # 50° faits
    assert command(an, pid(), 0.2, Params(), st)[0] == 0 and st.turning
    st.yaw = 10.0 + 85.0                                  # 85° faits : 90° - marge de 6°
    command(an, pid(), 0.2, Params(), st)
    assert not st.turning and st.choice == ''             # le choix est exécuté


def test_la_rotation_continue_malgre_la_branche_vue_en_diagonale():
    # sans odométrie : la rotation ne s'arrête que sur un mur latéral aligné
    st = TurnState()
    st.turning = True
    segs = rotate([((-H, -L), (-H, L)), ((H, H), (L, H)), ((H, -H), (L, -H))], 45)
    v, w = command(analyse(raycast(segs)), pid(), 0.2, Params(), st)
    assert v == 0 and w != 0 and st.turning
    v, w = command(analyse(raycast(straight())), pid(), 0.2, Params(), st)
    assert not st.turning and v > 0


# ------------------------------------------------------------------ sortie après rotation
def test_sortie_pas_avant_la_distance_apres_la_rotation():
    # Gazebo, J1 par le pied, à gauche : en se recentrant, plus d'ouverture pendant
    # plusieurs scans à 14 cm de la rotation, puis l'ouverture revient
    ex = ExitLatch(4, 0.30)
    assert ex.update(True, True, False, (0.0, 0.0))
    assert all(ex.update(False, False, False, (0.14, 0.0)) for _ in range(8))
    assert ex.update(False, True, False, (0.20, 0.0))
    assert all(ex.update(False, False, False, (0.32, 0.0)) for _ in range(3))
    assert not ex.update(False, False, False, (0.33, 0.0))


def test_sortie_sans_odometrie_sur_les_scans_seuls():
    ex = ExitLatch(2, 0.30)
    ex.update(True, True, False, None)
    assert ex.update(False, False, False, None)
    assert not ex.update(False, False, False, None)


def test_sortie_immediate_en_cul_de_sac():
    ex = ExitLatch(4, 0.30)
    ex.update(True, True, False, (0.0, 0.0))
    assert not ex.update(False, False, True, (0.05, 0.0))


def test_sans_rotation_rien_n_est_retenu():
    assert not ExitLatch(4, 0.30).update(False, True, False, (0.0, 0.0))
