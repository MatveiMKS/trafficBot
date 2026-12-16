"""Tests de la coordination de plusieurs robots, sans ROS : `python3 -m pytest test`."""

import math

from trafficbot_decision.arbre import DecisionBT
from trafficbot_decision.contexte import (
    ARRET_STOP, CEDER_PASSAGE, CHOIX_BRANCHE, DEMI_TOUR, DISTANCE_SECURITE, SUIVRE,
    Detection,
)
from trafficbot_decision.flotte import Flotte, ParametresFlotte, Pose
from trafficbot_decision.mux import ARRET, ZERO, Mux

EST, NORD, OUEST = 0.0, math.pi / 2, math.pi
J2 = (4.0, 4.8)   # circuit agrandi ×2


def pj(dx, dy, cap):
    """Pose à (dx, dy) du centre de J2."""
    return Pose(J2[0] + dx, J2[1] + dy, cap)


def flotte(**kw):
    return Flotte(['robot1', 'robot2'], ParametresFlotte(carrefours={'J2': J2}, **kw))


# ----------------------------------------------------------------------
# flotte.py : robot devant, face à face, intersections
# ----------------------------------------------------------------------
def test_robot_devant_dans_le_cone():
    c = flotte().calculer({'robot1': Pose(1.5, 0.0, EST), 'robot2': Pose(1.0, 0.0, EST)})
    assert c['robot2'].robot_devant == 0.5    # robot2 suit robot1
    assert c['robot1'].robot_devant is None   # robot1 ne voit personne devant


def test_robot_sur_le_cote_ou_trop_loin_ignore():
    c = flotte().calculer({'robot1': Pose(1.0, 0.0, EST), 'robot2': Pose(1.0, 0.6, EST)})
    assert c['robot1'].robot_devant is None
    c = flotte().calculer({'robot1': Pose(2.5, 0.0, EST), 'robot2': Pose(1.0, 0.0, EST)})
    assert c['robot2'].robot_devant is None


def test_robot_devant_dans_un_virage():
    # virage de rayon 0,5 : l'autre robot 0,45 m plus loin sur l'arc, à ~26° du cap
    a = 0.45 / 0.5
    devant = Pose(0.5 * math.sin(a), 0.5 - 0.5 * math.cos(a), a)
    c = flotte().calculer({'robot1': devant, 'robot2': Pose(0.0, 0.0, EST)})
    assert c['robot2'].robot_devant is not None


def test_face_a_face_le_moins_prioritaire_fait_demi_tour():
    c = flotte().calculer({'robot1': Pose(1.0, 0.0, EST), 'robot2': Pose(1.6, 0.0, OUEST)})
    assert not c['robot1'].face_a_face
    assert c['robot2'].face_a_face
    assert c['robot1'].robot_devant == c['robot2'].robot_devant


def test_meme_sens_pas_de_face_a_face():
    c = flotte().calculer({'robot1': Pose(1.5, 0.0, EST), 'robot2': Pose(1.0, 0.0, EST)})
    assert not c['robot1'].face_a_face and not c['robot2'].face_a_face


def test_premier_arrive_premier_servi():
    f = flotte()
    # robot1 arrive par l'est, robot2 encore loin au sud
    c = f.calculer({'robot1': pj(0.8, 0.0, OUEST), 'robot2': pj(0.0, -1.6, NORD)})
    assert f.reservations == {'J2': 'robot1'} and not c['robot1'].ceder
    # robot2 arrive à son tour : il cède
    c = f.calculer({'robot1': pj(0.2, 0.0, OUEST), 'robot2': pj(0.0, -0.8, NORD)})
    assert c['robot2'].ceder and not c['robot1'].ceder
    # robot1 est sorti par l'ouest : J2 passe à robot2
    c = f.calculer({'robot1': pj(-1.0, 0.0, OUEST), 'robot2': pj(0.0, -0.8, NORD)})
    assert f.reservations == {'J2': 'robot2'} and not c['robot2'].ceder


def test_robot_au_feu_ou_au_stop_ne_reserve_pas():
    f = flotte()
    poses = {'robot1': pj(0.8, 0.0, OUEST), 'robot2': pj(0.0, -0.8, NORD)}
    c = f.calculer(poses, {'robot1': 'ATTENTE_FEU', 'robot2': SUIVRE})
    assert f.reservations == {'J2': 'robot2'}
    assert c['robot1'].ceder and not c['robot2'].ceder
    c = f.calculer(poses, {'robot1': 'ARRET_STOP', 'robot2': CHOIX_BRANCHE})
    assert f.reservations == {'J2': 'robot2'}


def test_arret_au_stop_libere_une_reservation_deja_prise():
    # Gazebo, J1 : robot1 réservait à 90 cm, avant de marquer le stop à 42 cm, et
    # faisait attendre robot2 sur la route prioritaire pendant tout son arrêt.
    f = flotte()
    f.calculer({'robot1': pj(0.85, 0.0, OUEST), 'robot2': pj(0.0, -1.5, NORD)})
    assert f.reservations == {'J2': 'robot1'}
    poses = {'robot1': pj(0.42, 0.0, OUEST), 'robot2': pj(0.0, -0.85, NORD)}
    c = f.calculer(poses, {'robot1': 'ARRET_STOP', 'robot2': CEDER_PASSAGE})
    assert f.reservations == {'J2': 'robot2'}
    assert c['robot1'].ceder and not c['robot2'].ceder
    # stop fini, robot2 engagé : robot1 cède encore
    c = f.calculer({**poses, 'robot2': pj(0.0, -0.2, NORD)}, {'robot1': SUIVRE})
    assert c['robot1'].ceder and f.reservations == {'J2': 'robot2'}


def test_en_file_au_stop_seul_le_premier_reserve():
    # Gazebo, J1 : pendant le stop de robot2, robot1 arrivait derrière et réservait ;
    # robot2 cédait à robot1, qui attendait derrière lui : bloqués.
    f = flotte()
    poses = {'robot1': pj(0.88, 0.0, OUEST), 'robot2': pj(0.42, 0.0, OUEST)}
    f.calculer(poses, {'robot1': DISTANCE_SECURITE, 'robot2': ARRET_STOP})
    assert f.reservations == {}
    c = f.calculer(poses, {'robot1': DISTANCE_SECURITE, 'robot2': SUIVRE})
    assert f.reservations == {'J2': 'robot2'} and not c['robot2'].ceder
    # robot2 sorti par l'ouest : au tour de robot1
    c = f.calculer({**poses, 'robot2': pj(-0.5, 0.0, OUEST)})
    assert f.reservations == {'J2': 'robot1'} and not c['robot1'].ceder


def test_arret_dans_l_intersection_garde_la_reservation():
    f = flotte()
    f.calculer({'robot1': pj(0.6, 0.0, OUEST)})
    poses = {'robot1': pj(0.2, 0.0, OUEST), 'robot2': pj(0.0, -0.8, NORD)}
    c = f.calculer(poses, {'robot1': 'ARRET_STOP'})
    assert f.reservations == {'J2': 'robot1'} and c['robot2'].ceder


def test_arrivee_simultanee_le_plus_proche_passe():
    f = flotte()
    c = f.calculer({'robot1': pj(0.85, 0.0, OUEST), 'robot2': pj(0.0, -0.7, NORD)})
    assert f.reservations == {'J2': 'robot2'} and c['robot1'].ceder


def test_jamais_ceder_dans_l_intersection():
    f = flotte()
    f.reservations['J2'] = 'robot1'
    c = f.calculer({'robot1': pj(0.2, 0.0, OUEST), 'robot2': pj(0.0, -0.2, NORD)})
    assert not c['robot2'].ceder


def test_robot_qui_s_eloigne_ne_reserve_pas():
    f = flotte()
    f.calculer({'robot1': pj(-0.6, 0.0, OUEST), 'robot2': Pose(0.0, 0.0, NORD)})
    assert f.reservations == {}


def test_robot_disparu_libere_l_intersection():
    f = flotte()
    f.calculer({'robot1': pj(0.6, 0.0, OUEST), 'robot2': Pose(0.0, 0.0, NORD)})
    f.calculer({'robot2': Pose(0.0, 0.0, NORD)})
    assert f.reservations == {}


# ----------------------------------------------------------------------
# Behavior tree : branches « Robot devant », « Céder », face à face
# ----------------------------------------------------------------------
def test_sans_flotte_rien_ne_change():
    bt = DecisionBT()
    assert bt.cycle(0.0).etat == SUIVRE
    bt.maj_robot_devant(0.2, 0.0)
    assert bt.cycle(5.0).etat == SUIVRE    # info périmée (timeout_flotte)


def test_distance_de_securite_avec_hysteresis():
    bt = DecisionBT()
    bt.maj_robot_devant(0.40, 0.0)
    assert bt.cycle(0.0).etat == DISTANCE_SECURITE
    bt.maj_robot_devant(0.55, 0.1)          # entre les deux seuils : on attend encore
    assert bt.cycle(0.1).etat == DISTANCE_SECURITE
    bt.maj_robot_devant(0.65, 0.2)
    assert bt.cycle(0.2).etat == SUIVRE
    bt.maj_robot_devant(0.55, 0.3)          # pas de redémarrage de l'arrêt
    assert bt.cycle(0.3).etat == SUIVRE


def test_robot_devant_n_est_pas_un_cul_de_sac():
    bt = DecisionBT()
    bt.maj_ouvertures([])                   # le suivi de couloir voit un « mur »...
    bt.maj_distance_avant(0.25)
    bt.maj_robot_devant(0.40, 0.0)          # ... qui est l'autre robot
    assert bt.cycle(0.0).etat == DISTANCE_SECURITE
    bt.maj_robot_devant(None, 0.1)          # sans robot devant, c'est bien un cul-de-sac
    assert bt.cycle(0.1).etat == DEMI_TOUR


def test_face_a_face_demande_un_demi_tour():
    bt = DecisionBT()
    bt.maj_robot_devant(0.40, 0.0)
    bt.maj_face_a_face(True, 0.0)
    s = bt.cycle(0.0)
    assert s.etat == DEMI_TOUR and s.demander_demi_tour


def test_ceder_le_passage_puis_traverser():
    bt = DecisionBT()
    bt.maj_ceder(True, 0.0)
    assert bt.cycle(0.0).etat == CEDER_PASSAGE
    bt.maj_ceder(False, 0.5)
    bt.maj_intersection(True)
    bt.maj_ouvertures(['gauche'])
    assert bt.cycle(0.5).etat == CHOIX_BRANCHE


def test_stop_avant_de_ceder():
    bt = DecisionBT()
    for _ in range(3):
        bt.maj_detections([Detection('stop', 0.9, 0.5, 0.05)])
    bt.maj_ceder(True, 0.0)
    assert bt.cycle(0.0).etat == ARRET_STOP
    bt.maj_ceder(True, 3.0)
    assert bt.cycle(3.0).etat == CEDER_PASSAGE   # stop fini, l'autre est engagé


def test_mux_arrete_le_robot_en_distance_et_en_ceder():
    for etat in (DISTANCE_SECURITE, CEDER_PASSAGE):
        m = Mux()
        m.maj_etat(etat, 0.0)
        assert m.calculer(0.0) == (ARRET, ZERO)
