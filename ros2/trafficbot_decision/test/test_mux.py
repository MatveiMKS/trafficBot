"""Tests de l'arbitrage de /cmd_vel, sans ROS : `python3 -m pytest test`."""

import pytest

from trafficbot_decision.contexte import (
    ARRET_STOP, ATTENTE_FEU, CHOIX_BRANCHE, DEMI_TOUR, SUIVRE,
)
from trafficbot_decision.mux import (
    ARRET, CORRIDOR, DEMI_TOUR_SIMULE, U_TURN, ZERO, ZERO_ETAT_INCONNU,
    ZERO_TIMEOUT_ETAT, ZERO_TIMEOUT_SOURCE, Commande, Mux, ParametresMux,
)

AVANCE = Commande(0.1, 0.2)
PIVOTE = Commande(0.0, 1.5)


def mux_en(etat, t=0.0, **params):
    m = Mux(ParametresMux(**params))
    m.maj_etat(etat, t)
    return m


def test_arret_avant_le_premier_etat():
    m = Mux()
    m.maj_commande(CORRIDOR, AVANCE, 0.0)
    assert m.calculer(0.0) == (ARRET, ZERO_TIMEOUT_ETAT)


@pytest.mark.parametrize('etat', [SUIVRE, CHOIX_BRANCHE])
def test_suivi_de_couloir_recopie(etat):
    m = mux_en(etat)
    m.maj_commande(CORRIDOR, AVANCE, 0.1)
    m.maj_commande(U_TURN, PIVOTE, 0.1)
    assert m.calculer(0.1) == (AVANCE, CORRIDOR)


@pytest.mark.parametrize('etat', [ARRET_STOP, ATTENTE_FEU])
def test_arret_au_stop_et_au_feu(etat):
    m = mux_en(SUIVRE)
    m.maj_commande(CORRIDOR, AVANCE, 0.1)
    m.maj_etat(etat, 0.2)
    m.maj_commande(CORRIDOR, AVANCE, 0.25)   # le suivi de couloir continue de publier
    assert m.calculer(0.25) == (ARRET, ZERO)


def test_demi_tour_recopie_le_serveur():
    m = mux_en(DEMI_TOUR)
    m.maj_commande(CORRIDOR, AVANCE, 0.1)
    m.maj_commande(U_TURN, PIVOTE, 0.1)
    assert m.calculer(0.1, serveur_u_turn=True) == (PIVOTE, U_TURN)


def test_demi_tour_simule_sans_serveur():
    m = mux_en(DEMI_TOUR)
    cmd, raison = m.calculer(0.1, serveur_u_turn=False)
    assert raison == DEMI_TOUR_SIMULE
    assert cmd.lineaire == 0.0 and cmd.angulaire == pytest.approx(1.047)


def test_demi_tour_simule_desactive():
    m = mux_en(DEMI_TOUR, demi_tour_simule=False)
    assert m.calculer(0.1, serveur_u_turn=False) == (ARRET, ZERO_TIMEOUT_SOURCE)


def test_etat_inconnu_arrete():
    m = mux_en('DANSER')
    m.maj_commande(CORRIDOR, AVANCE, 0.1)
    assert m.calculer(0.1) == (ARRET, ZERO_ETAT_INCONNU)


def test_timeout_de_l_etat():
    m = mux_en(SUIVRE)
    for i in range(1, 11):                   # le couloir publie à 20 Hz, la décision se tait
        m.maj_commande(CORRIDOR, AVANCE, i * 0.05)
    assert m.calculer(0.5) == (AVANCE, CORRIDOR)
    assert m.calculer(0.51) == (ARRET, ZERO_TIMEOUT_ETAT)


def test_etat_republie_garde_le_robot_en_mouvement():
    m = mux_en(SUIVRE)
    for i in range(1, 41):                   # 2 s, tout publie à 20 Hz
        t = i * 0.05
        m.maj_etat(SUIVRE, t)
        m.maj_commande(CORRIDOR, AVANCE, t)
        assert m.calculer(t) == (AVANCE, CORRIDOR)


def test_republier_le_meme_etat_ne_compte_pas_comme_changement():
    m = mux_en(SUIVRE)
    assert m.maj_etat(SUIVRE, 0.05) is False
    assert m.maj_etat(ARRET_STOP, 0.1) is True


def test_timeout_de_la_source():
    m = mux_en(SUIVRE)
    m.maj_commande(CORRIDOR, AVANCE, 0.0)    # puis le suivi de couloir se tait
    m.maj_etat(SUIVRE, 0.5)
    assert m.calculer(0.5) == (AVANCE, CORRIDOR)
    m.maj_etat(SUIVRE, 0.55)
    assert m.calculer(0.55) == (ARRET, ZERO_TIMEOUT_SOURCE)


def test_source_jamais_recue():
    m = mux_en(SUIVRE)
    assert m.calculer(0.1) == (ARRET, ZERO_TIMEOUT_SOURCE)


def test_commande_recue_avant_le_changement_de_source_ignoree():
    m = mux_en(ARRET_STOP)
    m.maj_commande(CORRIDOR, AVANCE, 0.1)    # reçue pendant l'arrêt
    m.maj_etat(SUIVRE, 0.2)
    assert m.calculer(0.2) == (ARRET, ZERO_TIMEOUT_SOURCE)
    m.maj_commande(CORRIDOR, AVANCE, 0.25)   # nouvelle commande : on repart
    assert m.calculer(0.25) == (AVANCE, CORRIDOR)


def test_pas_de_coupure_entre_suivre_et_choix_branche():
    m = mux_en(SUIVRE)
    m.maj_commande(CORRIDOR, AVANCE, 0.1)
    m.maj_etat(CHOIX_BRANCHE, 0.15)
    assert m.calculer(0.15) == (AVANCE, CORRIDOR)


def test_vieille_commande_de_demi_tour_ignoree():
    m = mux_en(DEMI_TOUR)
    m.maj_commande(U_TURN, PIVOTE, 0.1)
    m.maj_etat(SUIVRE, 0.2)
    m.maj_commande(CORRIDOR, AVANCE, 0.2)
    m.maj_etat(DEMI_TOUR, 0.3)               # second demi-tour : PIVOTE date du premier
    assert m.calculer(0.3, serveur_u_turn=True) == (ARRET, ZERO_TIMEOUT_SOURCE)
