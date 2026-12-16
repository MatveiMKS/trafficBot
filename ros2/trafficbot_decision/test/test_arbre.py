"""Tests du behavior tree de décision, sans ROS : `python3 -m pytest test`."""

import pytest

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


def voir_a(fsm, classe, distance, n=3, cx=0.6, hauteur_reelle=0.10, coupee=False):
    """n images d'un panneau à `distance` m (hauteur de boîte par le modèle sténopé)."""
    h = Parametres().focale_y * hauteur_reelle / distance
    for _ in range(n):
        fsm.maj_detections([Detection(classe, 0.9, cx, h * h, hauteur=h, coupee=coupee)])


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
    rien(fsm)                            # panneau perdu de vue...
    fsm.cycle(4.5)
    voir(fsm, 'stop')                    # ... puis revu pendant le délai de grâce
    assert fsm.cycle(5.0).etat == SUIVRE
    assert fsm.cycle(8.5).etat == ARRET_STOP   # délai de 5 s écoulé


def test_stop_respecte_pas_redeclenche_tant_qu_il_est_visible():
    # Gazebo, simulation chargée : le robot avançait lentement après le stop de J1 ;
    # à la fin du délai de grâce le même panneau était encore proche, deuxième arrêt
    # dans l'intersection, puis demi-tour dans le mur.
    fsm = DecisionFSM()
    voir(fsm, 'stop')
    fsm.cycle(0.0)
    assert fsm.cycle(3.0).etat == SUIVRE
    for k in range(40):                  # visible pendant 10 s
        t = 3.0 + 0.25 * k
        fsm.cycle(t)
        voir(fsm, 'stop', n=1)
        assert fsm.cycle(t).etat == SUIVRE, t


def test_stop_suivant_respecte_apres_l_avoir_perdu_de_vue():
    fsm = DecisionFSM()
    voir(fsm, 'stop')
    fsm.cycle(0.0)
    fsm.cycle(3.0)
    for t in (9.0, 9.5, 10.1):           # plus aucun stop vu
        rien(fsm)
        fsm.cycle(t)
    voir(fsm, 'stop')                    # le stop suivant
    assert fsm.cycle(10.5).etat == ARRET_STOP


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
    assert fsm.cycle(0.0).etat != DEMI_TOUR      # impasse à confirmer (delai_impasse)
    s = fsm.cycle(1.0)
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
    fsm.cycle(0.0)
    s = fsm.cycle(1.0)
    assert s.etat == DEMI_TOUR and s.demander_demi_tour


def test_pied_du_t_attend_la_deuxieme_ouverture():
    # Gazebo, J2 par le sud : « droite » (interdite) est vue 0,2 s avant « gauche ».
    # Avant : demi-tour immédiat sur l'ouverture incomplète.
    fsm = DecisionBT()
    voir(fsm, 'interdit_droite')
    rien(fsm)
    fsm.maj_ouvertures([DROITE])
    fsm.maj_intersection(True)
    assert fsm.cycle(0.0).etat == SUIVRE
    fsm.maj_ouvertures([GAUCHE, DROITE])
    s = fsm.cycle(0.2)
    assert s.etat == CHOIX_BRANCHE and s.branche_choisie == GAUCHE


def test_impasse_remise_a_zero_en_sortant_de_l_intersection():
    fsm = DecisionBT()
    fsm.maj_ouvertures([GAUCHE])
    voir(fsm, 'interdit_gauche')
    rien(fsm)
    fsm.maj_intersection(True)
    fsm.cycle(0.0)
    fsm.maj_intersection(False)
    fsm.cycle(0.5)
    fsm.maj_intersection(True)
    voir(fsm, 'interdit_gauche')
    rien(fsm)
    assert fsm.cycle(1.2).etat != DEMI_TOUR      # le chrono repart de 1.2 s
    assert fsm.cycle(2.2).etat == DEMI_TOUR


def test_sens_interdit_seule_la_vue_la_plus_proche_compte():
    # Gazebo, J3 par le nord : à 0,8 m le panneau (posé à gauche de
    # l'intersection) paraît au centre, puis à gauche en approchant. Avant :
    # tout_droit et gauche interdits, donc demi-tour.
    fsm = DecisionBT()
    voir(fsm, 'sens_interdit', cx=0.4, aire=0.004)
    assert fsm.branches_interdites == {TOUT_DROIT}
    voir(fsm, 'sens_interdit', cx=0.15, aire=0.02)
    assert fsm.branches_interdites == {GAUCHE}
    voir(fsm, 'sens_interdit', cx=0.5, aire=0.005)   # revu de plus loin : ignoré
    assert fsm.branches_interdites == {GAUCHE}
    fsm.maj_ouvertures([GAUCHE, TOUT_DROIT])
    fsm.maj_intersection(True)
    assert fsm.cycle(0.0).branche_choisie == TOUT_DROIT


def test_sens_interdit_ne_retire_pas_une_autre_interdiction():
    fsm = DecisionBT()
    voir(fsm, 'interdit_gauche')
    voir(fsm, 'sens_interdit', cx=0.1, aire=0.004)       # gauche, de loin
    voir(fsm, 'sens_interdit', cx=0.9, aire=0.02)        # puis droite, de près
    assert fsm.branches_interdites == {GAUCHE, DROITE}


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


# --- Où s'arrêter : la caméra arme, le LiDAR dit où ---------------------


def test_stop_arme_de_loin_arret_a_l_entree_de_l_intersection():
    fsm = DecisionBT()
    fsm.ctx.maj_odometrie(0.0)
    voir_a(fsm, 'stop', 0.8)
    assert fsm.cycle(0.0).etat == SUIVRE          # armé, mais pas encore à la ligne
    fsm.ctx.maj_odometrie(0.5)
    voir_a(fsm, 'stop', 0.3, n=1)
    assert fsm.cycle(1.0).etat == SUIVRE
    fsm.ctx.maj_jonction_devant(True)              # LiDAR : l'intersection commence
    assert fsm.cycle(1.5).etat == ARRET_STOP


def test_stop_lointain_n_arme_pas():
    fsm = DecisionBT()
    fsm.ctx.maj_odometrie(0.0)
    voir_a(fsm, 'stop', 1.5)
    fsm.ctx.maj_jonction_devant(True)
    assert fsm.cycle(0.0).etat == SUIVRE


def test_stop_sans_intersection_arret_de_secours_a_l_odometrie():
    fsm = DecisionBT()
    fsm.ctx.maj_odometrie(0.0)
    voir_a(fsm, 'stop', 0.6)                       # panneau à 0,6 m
    rien(fsm)                                      # puis sorti de l'image
    fsm.ctx.maj_odometrie(0.70)
    assert fsm.cycle(1.0).etat == SUIVRE           # 0,6 + 0,15 pas encore atteint
    fsm.ctx.maj_odometrie(0.76)
    assert fsm.cycle(2.0).etat == ARRET_STOP


def test_panneau_coupe_ne_fausse_pas_la_distance():
    fsm = DecisionBT()
    fsm.ctx.maj_odometrie(0.0)
    voir_a(fsm, 'stop', 0.5)
    fsm.ctx.maj_odometrie(0.2)
    voir_a(fsm, 'stop', 0.9, coupee=True)         # boîte coupée : paraît plus loin
    assert fsm.ctx.armes['stop'] == pytest.approx(0.5)


def test_feu_rouge_arret_a_l_intersection_puis_vert():
    fsm = DecisionBT()
    fsm.ctx.maj_odometrie(0.0)
    fsm.maj_feu('rouge', 0.0)
    voir_a(fsm, 'feu_rouge', 0.8, hauteur_reelle=0.125)
    assert fsm.cycle(0.1).etat == SUIVRE           # feu vu de loin : on avance
    fsm.ctx.maj_jonction_devant(True)
    assert fsm.cycle(0.2).etat == ATTENTE_FEU
    fsm.maj_feu('vert', 5.0)
    assert fsm.cycle(5.0).etat == SUIVRE
    fsm.maj_intersection(True)
    fsm.maj_feu('rouge', 6.0)                      # repasse au rouge pendant la traversée
    assert fsm.cycle(6.0).etat != ATTENTE_FEU


def test_feu_vert_a_l_arrivee_puis_rouge_dans_l_intersection():
    fsm = DecisionBT()
    fsm.ctx.maj_odometrie(0.0)
    fsm.maj_feu('vert', 0.0)
    voir_a(fsm, 'feu_vert', 0.7, hauteur_reelle=0.125)
    fsm.ctx.maj_jonction_devant(True)
    assert fsm.cycle(0.1).etat == SUIVRE
    fsm.maj_intersection(True)                     # engagé
    fsm.cycle(0.5)
    fsm.maj_feu('rouge', 1.0)
    assert fsm.cycle(1.0).etat != ATTENTE_FEU


# --- Feu par la caméra seule (source_feu = vision, détecteur ONNX) --------


def test_feu_vision_seule_ignore_le_topic():
    fsm = DecisionBT(Parametres(source_feu='vision'))
    fsm.ctx.maj_odometrie(0.0)
    fsm.maj_feu('vert', 0.0)                       # le topic dit vert : ignoré
    voir_a(fsm, 'feu_rouge', 0.6, hauteur_reelle=0.125)
    fsm.ctx.maj_jonction_devant(True)
    assert fsm.cycle(0.1).etat == ATTENTE_FEU
    fsm.maj_feu('vert', 1.0)
    voir_a(fsm, 'feu_rouge', 0.5, n=1, hauteur_reelle=0.125)
    assert fsm.cycle(1.0).etat == ATTENTE_FEU      # la caméra voit toujours rouge


def test_feu_vision_repart_apres_cinq_images_de_vert():
    fsm = DecisionBT(Parametres(source_feu='vision'))
    fsm.ctx.maj_odometrie(0.0)
    voir_a(fsm, 'feu_rouge', 0.6, hauteur_reelle=0.125)
    fsm.ctx.maj_jonction_devant(True)
    assert fsm.cycle(0.1).etat == ATTENTE_FEU
    for k in range(4):                             # 4 images de vert : pas assez
        voir_a(fsm, 'feu_vert', 0.5, n=1, hauteur_reelle=0.125)
        assert fsm.cycle(0.2 + 0.1 * k).etat == ATTENTE_FEU
    voir_a(fsm, 'feu_vert', 0.5, n=1, hauteur_reelle=0.125)
    assert fsm.cycle(0.7).etat == SUIVRE


def test_feu_vision_confusion_isolee_ne_fait_pas_repartir():
    fsm = DecisionBT(Parametres(source_feu='vision'))
    fsm.ctx.maj_odometrie(0.0)
    voir_a(fsm, 'feu_rouge', 0.6, hauteur_reelle=0.125)
    fsm.ctx.maj_jonction_devant(True)
    fsm.cycle(0.1)
    for k in range(20):                            # vert 3 images sur 4
        classe = 'feu_rouge' if k % 4 == 3 else 'feu_vert'
        voir_a(fsm, classe, 0.5, n=1, hauteur_reelle=0.125)
        assert fsm.cycle(0.2 + 0.1 * k).etat == ATTENTE_FEU


def test_feu_vision_hors_champ_reste_arrete():
    fsm = DecisionBT(Parametres(source_feu='vision'))
    fsm.ctx.maj_odometrie(0.0)
    voir_a(fsm, 'feu_rouge', 0.6, hauteur_reelle=0.125)
    fsm.ctx.maj_jonction_devant(True)
    fsm.cycle(0.1)
    for k in range(50):                            # 5 s sans aucune détection
        rien(fsm)
        assert fsm.cycle(0.2 + 0.1 * k).etat == ATTENTE_FEU


def test_feu_arret_a_distance_avant_l_intersection():
    # feu de l'autre côté de l'intersection : arrêt à 0,50 m de lui, sans attendre
    # l'entrée de l'intersection (sinon il sort du haut de l'image)
    fsm = DecisionBT(Parametres(source_feu='vision'))
    fsm.ctx.maj_odometrie(0.0)
    voir_a(fsm, 'feu_rouge', 0.9, hauteur_reelle=0.125)       # feu à odométrie 0,9
    fsm.ctx.maj_odometrie(0.35)
    voir_a(fsm, 'feu_rouge', 0.55, n=1, hauteur_reelle=0.125)
    assert fsm.cycle(1.0).etat == SUIVRE                      # encore à 0,55 m
    fsm.ctx.maj_odometrie(0.41)
    voir_a(fsm, 'feu_rouge', 0.49, n=1, hauteur_reelle=0.125)
    assert fsm.cycle(1.5).etat == ATTENTE_FEU                 # 0,49 m : arrêt


def test_feu_coupe_en_haut_garde_le_point_d_arret():
    fsm = DecisionBT(Parametres(source_feu='vision'))
    fsm.ctx.maj_odometrie(0.0)
    voir_a(fsm, 'feu_rouge', 0.9, hauteur_reelle=0.125)
    fsm.ctx.maj_odometrie(0.3)
    voir_a(fsm, 'feu_rouge', 1.2, n=1, hauteur_reelle=0.125, coupee=True)  # paraît loin
    assert fsm.ctx.armes['feu'] == pytest.approx(0.9)


def test_feu_jonction_reste_un_garde_fou():
    fsm = DecisionBT(Parametres(source_feu='vision'))
    fsm.ctx.maj_odometrie(0.0)
    voir_a(fsm, 'feu_rouge', 0.9, hauteur_reelle=0.125)
    fsm.ctx.maj_odometrie(0.1)                                # odométrie en retard
    fsm.ctx.maj_jonction_devant(True)
    voir_a(fsm, 'feu_rouge', 0.8, n=1, hauteur_reelle=0.125)
    assert fsm.cycle(0.5).etat == ATTENTE_FEU


def test_fausse_intersection_pendant_le_demi_tour_ne_le_relance_pas():
    # Gazebo, cul-de-sac : at_intersection passait à vrai pendant la rotation, la
    # décision concluait à une impasse et enchaînait jusqu'à 7 demi-tours.
    fsm = DecisionFSM()
    fsm.maj_ouvertures([])
    fsm.maj_distance_avant(0.2)
    assert fsm.cycle(0.0).etat == DEMI_TOUR
    fsm.maj_intersection(True)
    fsm.maj_distance_avant(2.0)
    fsm.cycle(3.0)
    fsm.signaler_demi_tour_fini()
    for t in (7.0, 7.5, 8.5, 10.0):
        s = fsm.cycle(t)
        assert s.etat == SUIVRE and not s.demander_demi_tour


def test_stop_vu_pendant_le_demi_tour_respecte_a_l_intersection():
    # Gazebo, face à face avant J1 : le stop était marqué 1 m trop tôt, sur une fausse
    # intersection, puis ignoré à J1.
    fsm = DecisionFSM()
    fsm.ctx.maj_odometrie(0.0)
    fsm.maj_ouvertures([])
    fsm.maj_distance_avant(0.2)
    assert fsm.cycle(0.0).etat == DEMI_TOUR
    fsm.maj_intersection(True)
    fsm.ctx.maj_jonction_devant(True)
    fsm.maj_distance_avant(2.0)
    voir_a(fsm, 'stop', 0.95)
    fsm.signaler_demi_tour_fini()
    assert fsm.cycle(4.0).etat == SUIVRE
    voir_a(fsm, 'stop', 0.9)
    assert fsm.cycle(4.5).etat == SUIVRE     # encore loin de l'intersection
    fsm.ctx.maj_odometrie(0.85)
    fsm.ctx.maj_jonction_devant(True)
    assert fsm.cycle(9.0).etat == ARRET_STOP
