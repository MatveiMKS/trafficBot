"""Tests du behavior tree de décision, sans ROS : `python3 -m pytest test`."""

from trafficbot_decision.arbre import DecisionBT
from trafficbot_decision.contexte import (
    ARRET_STOP, ATTENTE_FEU, CHOIX_BRANCHE, DEMI_TOUR, SUIVRE,
    DROITE, GAUCHE, TOUT_DROIT,
    Detection, Parametres,
)

DecisionFSM = DecisionBT   # mêmes scénarios que l'ancienne FSM


def voir(fsm, classe, n=3, cx=0.5, aire=0.05, score=0.9):
    """Simule n images consécutives contenant la même détection."""
    for _ in range(n):
        fsm.maj_detections([Detection(classe, score, cx, aire)])


def rien(fsm):
    fsm.maj_detections([])


def test_demarre_en_suivre():
    fsm = DecisionFSM()
    assert fsm.cycle(0.0).etat == SUIVRE


def test_stop_arrete_trois_secondes_puis_repart():
    fsm = DecisionFSM()
    voir(fsm, 'stop')
    s = fsm.cycle(1.0)
    assert s.etat == ARRET_STOP and s.transition == (SUIVRE, ARRET_STOP)
    assert fsm.cycle(3.9).etat == ARRET_STOP
    assert fsm.cycle(4.0).etat == SUIVRE


def test_stop_pas_redeclenche_pendant_le_delai_de_grace():
    fsm = DecisionFSM()
    voir(fsm, 'stop')
    fsm.cycle(0.0)
    fsm.cycle(3.0)                       # repart
    voir(fsm, 'stop')                    # panneau encore visible
    assert fsm.cycle(4.0).etat == SUIVRE
    assert fsm.cycle(8.5).etat == ARRET_STOP   # délai de 5 s écoulé


def test_detection_isolee_ignoree():
    fsm = DecisionFSM()
    voir(fsm, 'stop', n=2)
    assert fsm.cycle(0.0).etat == SUIVRE


def test_score_faible_ignore():
    fsm = DecisionFSM()
    voir(fsm, 'stop', score=0.2)
    assert fsm.cycle(0.0).etat == SUIVRE


def test_stop_lointain_ignore():
    fsm = DecisionFSM()
    voir(fsm, 'stop', aire=0.005)
    assert fsm.cycle(0.0).etat == SUIVRE


def test_feu_rouge_attend_le_vert():
    fsm = DecisionFSM()
    fsm.maj_feu('rouge')
    voir(fsm, 'feu_rouge')
    assert fsm.cycle(0.0).etat == ATTENTE_FEU
    assert fsm.cycle(10.0).etat == ATTENTE_FEU
    fsm.maj_feu('vert')
    assert fsm.cycle(11.0).etat == SUIVRE


def test_topic_du_feu_fait_foi_sur_la_vision():
    fsm = DecisionFSM()
    fsm.maj_feu('vert')
    voir(fsm, 'feu_rouge')            # la vision se trompe de couleur
    assert fsm.cycle(0.0).etat == SUIVRE


def test_feu_orange_traite_comme_rouge():
    fsm = DecisionFSM()
    fsm.maj_feu('orange')
    voir(fsm, 'feu_vert')
    assert fsm.cycle(0.0).etat == ATTENTE_FEU


def test_feu_rouge_lointain_ignore():
    fsm = DecisionFSM()
    fsm.maj_feu('rouge')
    assert fsm.cycle(0.0).etat == SUIVRE


def test_intersection_sans_interdiction_prend_la_preference():
    fsm = DecisionFSM()
    fsm.maj_intersection(True)
    s = fsm.cycle(0.0)
    assert s.etat == CHOIX_BRANCHE and s.branche_choisie == TOUT_DROIT
    fsm.maj_intersection(False)
    assert fsm.cycle(1.0).etat == SUIVRE


def test_interdictions_excluent_les_branches():
    fsm = DecisionFSM()
    voir(fsm, 'sens_interdit', cx=0.5, aire=0.005)   # vu de loin, au centre
    voir(fsm, 'interdit_droite')
    rien(fsm)
    fsm.maj_intersection(True)
    s = fsm.cycle(0.0)
    assert s.branche_choisie == GAUCHE
    assert s.branches_interdites == [DROITE, TOUT_DROIT]


def test_interdictions_oubliees_apres_l_intersection():
    fsm = DecisionFSM()
    voir(fsm, 'interdit_gauche')
    fsm.maj_intersection(True)
    fsm.cycle(0.0)
    fsm.maj_intersection(False)
    s = fsm.cycle(1.0)
    assert s.etat == SUIVRE and s.branches_interdites == []


def test_sens_interdit_a_gauche_de_l_image():
    fsm = DecisionFSM()
    voir(fsm, 'sens_interdit', cx=0.1)
    assert fsm.branches_interdites == {GAUCHE}


def test_toutes_branches_interdites_donne_demi_tour():
    fsm = DecisionFSM(Parametres(preference_branches=(TOUT_DROIT, DROITE)))
    voir(fsm, 'sens_interdit', cx=0.5)
    voir(fsm, 'interdit_droite')
    fsm.maj_intersection(True)
    s = fsm.cycle(0.0)
    assert s.etat == DEMI_TOUR and s.demander_demi_tour


def test_mur_declenche_demi_tour_puis_suivre():
    fsm = DecisionFSM()
    fsm.maj_distance_avant(0.2)
    s = fsm.cycle(0.0)
    assert s.etat == DEMI_TOUR and s.demander_demi_tour
    s = fsm.cycle(1.0)
    assert s.etat == DEMI_TOUR and not s.demander_demi_tour
    fsm.maj_distance_avant(2.0)
    fsm.signaler_demi_tour_fini()
    assert fsm.cycle(2.0).etat == SUIVRE


def test_mur_prioritaire_sur_le_stop():
    fsm = DecisionFSM()
    voir(fsm, 'stop')
    fsm.cycle(0.0)
    fsm.maj_distance_avant(0.2)
    assert fsm.cycle(0.5).etat == DEMI_TOUR


def test_feu_prioritaire_sur_le_stop():
    fsm = DecisionFSM()
    fsm.maj_feu('rouge')
    for _ in range(3):
        fsm.maj_detections([Detection('stop', 0.9, 0.5, 0.05),
                            Detection('feu_rouge', 0.9, 0.5, 0.05)])
    assert fsm.cycle(0.0).etat == ATTENTE_FEU


# --- Comportements propres à l'arbre -----------------------------------


def test_stop_interrompt_la_traversee_puis_la_reprend():
    fsm = DecisionBT()
    fsm.maj_intersection(True)
    assert fsm.cycle(0.0).etat == CHOIX_BRANCHE
    voir(fsm, 'stop')
    assert fsm.cycle(0.5).etat == ARRET_STOP
    assert fsm.cycle(3.5).etat == CHOIX_BRANCHE


def test_interdictions_gardees_si_un_stop_interrompt_la_traversee():
    fsm = DecisionBT(Parametres(preference_branches=(GAUCHE, TOUT_DROIT, DROITE)))
    voir(fsm, 'interdit_gauche')
    rien(fsm)
    fsm.maj_intersection(True)
    assert fsm.cycle(0.0).branche_choisie == TOUT_DROIT
    voir(fsm, 'stop')
    fsm.cycle(0.5)
    s = fsm.cycle(3.5)
    assert s.etat == CHOIX_BRANCHE and s.branche_choisie == TOUT_DROIT


def test_mur_pendant_l_attente_au_feu():
    fsm = DecisionBT()
    fsm.maj_feu('rouge')
    voir(fsm, 'feu_rouge')
    assert fsm.cycle(0.0).etat == ATTENTE_FEU
    fsm.maj_distance_avant(0.2)
    assert fsm.cycle(0.5).etat == DEMI_TOUR


def test_demi_tour_va_au_bout_meme_sans_mur():
    fsm = DecisionBT()
    fsm.maj_distance_avant(0.2)
    fsm.cycle(0.0)
    fsm.maj_distance_avant(2.0)          # le mur sort du cône pendant la rotation
    assert fsm.cycle(1.0).etat == DEMI_TOUR
    fsm.signaler_demi_tour_fini()
    assert fsm.cycle(2.0).etat == SUIVRE


def test_dessin_de_l_arbre():
    fsm = DecisionBT()
    fsm.cycle(0.0)
    assert 'Décision' in fsm.dessin() and 'Suivre' in fsm.dessin()


# --- Murs en carton : ouvertures du couloir (/traffic/openings) ---------


def test_mur_dans_un_virage_n_est_pas_un_cul_de_sac():
    fsm = DecisionBT()
    fsm.maj_ouvertures([GAUCHE])
    fsm.maj_distance_avant(0.2)
    assert fsm.cycle(0.0).etat == SUIVRE


def test_mur_sans_ouverture_est_un_cul_de_sac():
    fsm = DecisionBT()
    fsm.maj_ouvertures([])
    fsm.maj_distance_avant(0.2)
    s = fsm.cycle(0.0)
    assert s.etat == DEMI_TOUR and s.demander_demi_tour


def test_choix_parmi_les_ouvertures_non_interdites():
    fsm = DecisionBT()
    fsm.maj_ouvertures([GAUCHE, DROITE])     # intersection en T
    voir(fsm, 'interdit_droite')
    rien(fsm)
    fsm.maj_intersection(True)
    assert fsm.cycle(0.0).branche_choisie == GAUCHE


def test_seule_ouverture_interdite_donne_demi_tour():
    fsm = DecisionBT()
    fsm.maj_ouvertures([GAUCHE])
    voir(fsm, 'interdit_gauche')
    rien(fsm)
    fsm.maj_intersection(True)
    s = fsm.cycle(0.0)
    assert s.etat == DEMI_TOUR and s.demander_demi_tour


# --- Feu : topic muet ou périmé -----------------------------------------


def test_topic_muet_la_vision_suffit_pour_repartir_au_vert():
    fsm = DecisionBT()
    voir(fsm, 'feu_rouge')
    assert fsm.cycle(0.0).etat == ATTENTE_FEU
    voir(fsm, 'feu_vert')
    assert fsm.cycle(1.0).etat == SUIVRE


def test_etat_du_feu_perime_ignore():
    fsm = DecisionBT()
    fsm.maj_feu('rouge', 0.0)
    voir(fsm, 'feu_rouge')
    assert fsm.cycle(0.0).etat == ATTENTE_FEU
    # Le nœud du feu s'est arrêté au rouge ; la vision voit maintenant le vert.
    voir(fsm, 'feu_vert')
    assert fsm.cycle(1.0).etat == ATTENTE_FEU     # topic encore frais : il fait foi
    assert fsm.cycle(3.0).etat == SUIVRE          # plus de 2 s sans message


def test_etat_du_feu_rafraichi_reste_valable():
    fsm = DecisionBT()
    voir(fsm, 'feu_vert')
    for t in range(6):
        fsm.maj_feu('rouge', float(t))
        assert fsm.cycle(float(t) + 0.5).etat == ATTENTE_FEU
