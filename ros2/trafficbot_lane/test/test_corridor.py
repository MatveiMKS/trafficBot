"""Tests du cœur du suivi de couloir sur des scans synthétiques.

Un petit lancer de rayons sur des murs en segments (repère du robot : x devant,
y à gauche) reproduit les situations du circuit : ligne droite, intersections,
virage, cul-de-sac.
"""

import math
import os
from dataclasses import replace
from types import SimpleNamespace

import pytest

from trafficbot_lane.corridor import (DROITE, GAUCHE, TOUT_DROIT, Debounce, Params, Pid, TurnState,
                                      analyse, command, fit_wall, heading_error,
                                      lateral_error, mask_inf_blocks)

H = 0.15      # demi-largeur du couloir (faces intérieures des murs)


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


def straight(offset=0.0, x0=-2.0, x1=2.0):
    """Couloir rectiligne ; offset > 0 : robot décalé vers la droite."""
    return [((x0, H + offset), (x1, H + offset)), ((x0, -H + offset), (x1, -H + offset))]


def test_ligne_droite_centree():
    an = analyse(raycast(straight()))
    assert abs(an.d_left - H) < 0.01 and abs(an.d_right - H) < 0.01
    assert an.openings == [TOUT_DROIT]
    assert not an.dead_end
    assert abs(lateral_error(an)) < 0.01


def test_robot_decale_a_droite_tourne_a_gauche():
    an = analyse(raycast(straight(offset=0.04)))      # murs décalés : robot à droite
    assert lateral_error(an) > 0.05
    v, w = command(an, Pid(3.0, 0.0, 0.0, 1.2), 0.2)
    assert w > 0 and v > 0


def rotate(segs, deg):
    """Murs vus par un robot tourné de deg (> 0 : robot tourné vers la gauche)."""
    c, s = math.cos(math.radians(-deg)), math.sin(math.radians(-deg))
    return [((x1 * c - y1 * s, x1 * s + y1 * c), (x2 * c - y2 * s, x2 * s + y2 * c))
            for (x1, y1), (x2, y2) in segs]


def test_cap_de_travers_est_corrige():
    # robot centré mais tourné de 10° vers la droite : écart latéral nul, il doit
    # quand même tourner à gauche
    an = analyse(raycast(rotate(straight(), -10)))
    assert abs(lateral_error(an)) < 0.01
    assert abs(heading_error(an) - math.radians(10)) < math.radians(2)
    v, w = command(an, Pid(2.0, 0.0, 0.0, 1.2), 0.2)
    assert w > 0.2


def test_ouverture_a_gauche_longe_le_mur_droit():
    # J1 depuis l'ouest : mur droit continu, ouverture à gauche de x=-0.15 à 0.15
    segs = [((-2, -H), (2, -H)), ((-2, H), (-H, H)), ((H, H), (2, H)),
            ((-H, H), (-H, 2)), ((H, H), (H, 2))]
    an = analyse(raycast(segs))
    assert an.left_open and not an.right_open
    assert an.openings == [GAUCHE, TOUT_DROIT]
    assert abs(lateral_error(an)) < 0.02             # mur virtuel à 30 cm du mur droit


def test_ouverture_pas_encore_confirmee_ne_fait_pas_braquer():
    # ouverture à gauche vue par ce scan, mais pas encore confirmée par l'anti-rebond
    # (left_open forcé à False) : la commande longe quand même le mur droit
    segs = [((-2, -H), (2, -H)), ((-2, H), (-H, H)), ((H, H), (2, H)),
            ((-H, H), (-H, 2)), ((H, H), (H, 2))]
    an = replace(analyse(raycast(segs)), left_open=False)
    assert an.a_left is None
    assert abs(lateral_error(an)) < 0.02
    v, w = command(an, Pid(3.5, 0, 0, 1.2), 0.2)
    assert abs(w) < 0.15


def test_ajustement_incline_rejete():
    # points d'un mur incliné de 60° par rapport au cap (bord d'une ouverture) : rejeté
    bs = [(a, 0.20 / math.cos(math.radians(a - 30))) for a in range(50, 75)]
    assert fit_wall(bs, 0.45, 8, 30.0, 0.015) is None


def test_cul_de_sac():
    segs = straight(x1=0.16) + [((0.16, -H), (0.16, H))]
    an = analyse(raycast(segs))
    assert an.dead_end and an.openings == []
    assert command(an, Pid(3, 0, 0, 1.2), 0.2) == (0.0, 0.0)     # fond atteint : arrêt


def test_cul_de_sac_approche_le_fond():
    segs = straight(x1=0.35) + [((0.35, -H), (0.35, H))]
    an = analyse(raycast(segs))
    assert an.dead_end and an.openings == []
    v, w = command(an, Pid(3, 0, 0, 1.2), 0.2)
    assert 0 < v <= Params().dead_end_speed


def test_t_par_le_pied_tourne_du_cote_prefere():
    # J1 depuis le nord : mur devant, ouvertures des deux côtés
    segs = [((0.15, -2), (0.15, 2)), ((-2, H), (-H, H)), ((-2, -H), (-H, -H))]
    an = analyse(raycast(segs))
    assert an.openings == [GAUCHE, DROITE]
    v, w = command(an, Pid(3, 0, 0, 1.2), 0.2, Params(preferred_turn=DROITE))
    assert w < 0 and v == 0                           # à droite, sur place
    v, w = command(an, Pid(3, 0, 0, 1.2), 0.2, Params(preferred_turn=GAUCHE))
    assert w > 0


def test_rotation_continue_malgre_la_branche_vue_en_diagonale():
    # rotation commencée ; le robot est à 45° : la branche est vue devant en
    # diagonale (tout droit ouvert) mais aucun mur latéral aligné -> on continue
    st = TurnState()
    st.turning = True
    segs = rotate([((-H, -2), (-H, 2)), ((H, H), (2, H)), ((H, -H), (2, -H))], 45)
    an = analyse(raycast(segs))
    v, w = command(an, Pid(3, 0, 0, 1.2), 0.2, Params(), st)
    assert v == 0 and w != 0 and st.turning
    # mur aligné retrouvé : fin de la rotation
    an = analyse(raycast(straight()))
    v, w = command(an, Pid(3, 0, 0, 1.2), 0.2, Params(), st)
    assert not st.turning and v > 0


def test_t_par_le_pied_avance_d_abord_au_centre():
    segs = [((0.30, -2), (0.30, 2)), ((-2, H), (-H, H)), ((-2, -H), (-H, -H))]
    an = analyse(raycast(segs))
    v, w = command(an, Pid(3, 0, 0, 1.2), 0.2)
    assert v > 0 and w == 0


def test_pied_du_t_n_est_pas_un_cul_de_sac():
    # robot à 20 cm avant J1 en venant du nord : murs latéraux jusqu'à 5 cm devant,
    # mur du fond à 36 cm, branches ouvertes au-delà
    # murs du pied du T, mur du fond, et murs proches des deux branches
    segs = [((-2, H), (0.05, H)), ((-2, -H), (0.05, -H)),
            ((0.36, -2), (0.36, 2)),
            ((0.05, H), (0.05, 2)), ((0.05, -H), (0.05, -2))]
    an = analyse(raycast(segs))
    assert not an.at_intersection
    assert not an.dead_end
    assert an.openings == [TOUT_DROIT]


def test_virage_n_est_pas_un_cul_de_sac():
    # virage à gauche de rayon 0,5 m (centre à 0,5 m à gauche), robot au début
    segs = []
    for r in (0.5 - H, 0.5 + H):
        pts = [(r * math.sin(math.radians(a)), 0.5 - r * math.cos(math.radians(a)))
               for a in range(-30, 181, 3)]
        segs += list(zip(pts, pts[1:]))
    for k in (0.25, 0.5, 0.75):                        # robot avance dans le virage
        ang = k * math.pi / 2
        # repère du robot placé sur l'axe du virage, tangent à la trajectoire
        rx, ry = 0.5 * math.sin(ang), 0.5 - 0.5 * math.cos(ang)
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
    """Couloir vers +x, branche à gauche de x=0.85 à 1.15 (J1 venant de l'ouest).

    Murs vus d'un LiDAR placé à x_lidar sur l'axe du couloir.
    """
    segs = [((-2.0, -H), (3.0, -H)),                   # mur droit continu
            ((-2.0, H), (0.85, H)), ((1.15, H), (3.0, H)),   # mur gauche ouvert
            ((0.85, H), (0.85, 2.0)), ((1.15, H), (1.15, 2.0))]  # murs de la branche
    return raycast([((x1 - x_lidar, y1), (x2 - x_lidar, y2)) for (x1, y1), (x2, y2) in segs])


def test_entree_d_intersection_vue_avant_d_y_etre():
    # loin : rien ; ~10 cm avant l'ouverture : junction_ahead, pas encore
    # at_intersection ; dans l'ouverture : at_intersection
    assert not analyse(t_par_la_gauche(0.40)).junction_ahead
    assert not analyse(t_par_la_gauche(0.70)).junction_ahead
    an = analyse(t_par_la_gauche(0.76))
    assert an.junction_ahead and not an.at_intersection
    assert analyse(t_par_la_gauche(1.0)).at_intersection


def test_pas_d_entree_d_intersection_en_ligne_droite():
    assert not analyse(raycast(straight())).junction_ahead
    assert not analyse(raycast(straight(offset=0.04))).junction_ahead


def test_debounce():
    d = Debounce(2)
    assert [d(x) for x in (True, False, True, True, False, True)] == \
        [False, False, False, True, True, True]
