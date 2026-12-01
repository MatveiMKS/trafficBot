"""Logique pure de la machine à états de décision (sans ROS).

Le nœud ROS (`decision_node.py`) ne fait que traduire les messages en appels
à cette classe. Séparer la logique permet de la tester avec pytest sans
lancer ROS ni Gazebo. La spécification complète est dans `docs/FSM.md`.
"""

from dataclasses import dataclass, field

# --- États ---
SUIVRE = 'SUIVRE'
ARRET_STOP = 'ARRET_STOP'
ATTENTE_FEU = 'ATTENTE_FEU'
CHOIX_BRANCHE = 'CHOIX_BRANCHE'
DEMI_TOUR = 'DEMI_TOUR'

ETATS = (SUIVRE, ARRET_STOP, ATTENTE_FEU, CHOIX_BRANCHE, DEMI_TOUR)

# --- Branches d'une intersection ---
GAUCHE = 'gauche'
TOUT_DROIT = 'tout_droit'
DROITE = 'droite'
BRANCHES = (GAUCHE, TOUT_DROIT, DROITE)

# --- Classes du modèle (contrat avec trafficbot-model) ---
STOP = 'stop'
SENS_INTERDIT = 'sens_interdit'
INTERDIT_GAUCHE = 'interdit_gauche'
INTERDIT_DROITE = 'interdit_droite'
FEU_ROUGE = 'feu_rouge'
FEU_VERT = 'feu_vert'
CLASSES_FEU = (FEU_ROUGE, FEU_VERT)


@dataclass
class Detection:
    """Une détection déjà normalisée.

    cx : abscisse du centre de la boîte, dans [0, 1] (0 = bord gauche).
    aire : aire de la boîte divisée par l'aire de l'image, dans [0, 1].
    """

    classe: str
    score: float
    cx: float
    aire: float


@dataclass
class Parametres:
    score_min: float = 0.5           # score minimal d'une détection
    aire_min: float = 0.02           # panneau « proche » : boîte >= 2 % de l'image
    images_confirmation: int = 3     # images consécutives avant de croire un panneau
    duree_stop: float = 3.0          # s d'arrêt au stop
    delai_grace_stop: float = 5.0    # s pendant lesquelles on ignore le stop après être reparti
    distance_mur: float = 0.35       # m, mur devant => demi-tour
    preference_branches: tuple = (TOUT_DROIT, DROITE, GAUCHE)


@dataclass
class Sorties:
    """Ce que la FSM demande au reste du système après un cycle."""

    etat: str
    transition: tuple = None              # (ancien, nouveau) si l'état a changé
    branche_choisie: str = None           # publiée en entrant dans CHOIX_BRANCHE
    branches_interdites: list = field(default_factory=list)
    demander_demi_tour: bool = False      # vrai au cycle où l'on entre dans DEMI_TOUR


class DecisionFSM:
    """Machine à états de décision du trafficBot.

    Toutes les méthodes reçoivent le temps `t` (en secondes) en argument :
    la classe ne lit jamais l'horloge elle-même, ce qui la rend testable.
    """

    def __init__(self, params=None):
        self.p = params or Parametres()
        self.etat = SUIVRE
        self.t_entree = 0.0

        # Entrées mémorisées (dernière valeur reçue)
        self.etat_feu = None          # 'rouge', 'orange', 'vert' ou None
        self.distance_avant = None    # m, None si pas de LiDAR
        self.a_intersection = False
        self.demi_tour_fini = False

        # Mémoire de travail
        self.compteurs = {}           # classe -> nb d'images consécutives
        self.proches = set()          # classes confirmées et proches à l'instant t
        self.feu_proche = False
        self.branches_interdites = set()
        self.t_fin_dernier_stop = None
        self.branche_choisie = None

    # ------------------------------------------------------------------
    # Entrées
    # ------------------------------------------------------------------
    def maj_detections(self, detections):
        """À appeler à chaque message /traffic/detections."""
        vues = {}
        for d in detections:
            if d.score < self.p.score_min:
                continue
            # On garde, par classe, la détection la plus grande (la plus proche)
            if d.classe not in vues or d.aire > vues[d.classe].aire:
                vues[d.classe] = d

        # Compteur d'images consécutives par classe : un faux positif isolé
        # ne déclenche rien.
        self.compteurs = {c: self.compteurs.get(c, 0) + 1 for c in vues}

        self.proches = set()
        for classe, d in vues.items():
            if self.compteurs[classe] < self.p.images_confirmation:
                continue
            # Les interdictions sont mémorisées dès qu'elles sont confirmées,
            # même de loin : elles serviront à la prochaine intersection.
            self._memoriser_interdiction(d)
            if d.aire >= self.p.aire_min:
                self.proches.add(classe)

        self.feu_proche = any(c in self.proches for c in CLASSES_FEU)

    def maj_feu(self, etat):
        """À appeler à chaque message /traffic_light/state."""
        self.etat_feu = etat.strip().lower()

    def maj_distance_avant(self, distance):
        """Distance minimale devant le robot, calculée depuis /scan."""
        self.distance_avant = distance

    def maj_intersection(self, valeur):
        """Le suivi de ligne signale qu'il est (ou n'est plus) à l'intersection."""
        self.a_intersection = bool(valeur)

    def signaler_demi_tour_fini(self):
        """Le serveur d'action de demi-tour a terminé."""
        self.demi_tour_fini = True

    # ------------------------------------------------------------------
    # Cycle de décision
    # ------------------------------------------------------------------
    def cycle(self, t):
        """Un pas de la FSM. Retourne les Sorties de ce cycle."""
        ancien = self.etat
        sorties = Sorties(etat=self.etat)

        nouveau = self._prochain_etat(t)
        if nouveau != ancien:
            self._sortir(ancien, t)
            self._entrer(nouveau, t, sorties)
            sorties.transition = (ancien, nouveau)

        sorties.etat = self.etat
        sorties.branches_interdites = sorted(self.branches_interdites)
        return sorties

    def _prochain_etat(self, t):
        e = self.etat
        duree = t - self.t_entree

        # Priorité 1 : un mur devant interrompt tout (sauf un demi-tour en cours).
        if e != DEMI_TOUR and self._mur_devant():
            return DEMI_TOUR

        if e == DEMI_TOUR:
            return SUIVRE if self.demi_tour_fini else DEMI_TOUR

        if e == ARRET_STOP:
            return SUIVRE if duree >= self.p.duree_stop else ARRET_STOP

        if e == ATTENTE_FEU:
            return SUIVRE if self.etat_feu == 'vert' else ATTENTE_FEU

        # Depuis SUIVRE ou CHOIX_BRANCHE, par ordre de priorité.
        if self._feu_bloquant():
            return ATTENTE_FEU
        if STOP in self.proches and not self._en_grace_stop(t):
            return ARRET_STOP

        if e == CHOIX_BRANCHE:
            return CHOIX_BRANCHE if self.a_intersection else SUIVRE

        if self.a_intersection:
            # Aucune branche autorisée : on ne force pas, on fait demi-tour.
            return CHOIX_BRANCHE if self._branches_autorisees() else DEMI_TOUR
        return SUIVRE

    def _entrer(self, etat, t, sorties):
        self.etat = etat
        self.t_entree = t
        if etat == CHOIX_BRANCHE:
            self.branche_choisie = self._branches_autorisees()[0]
            sorties.branche_choisie = self.branche_choisie
        elif etat == DEMI_TOUR:
            self.demi_tour_fini = False
            sorties.demander_demi_tour = True

    def _sortir(self, etat, t):
        if etat == ARRET_STOP:
            self.t_fin_dernier_stop = t
        elif etat == CHOIX_BRANCHE:
            # L'intersection est passée : les interdictions ne valent plus.
            self.branches_interdites.clear()
            self.branche_choisie = None
        elif etat == DEMI_TOUR:
            # On repart dans l'autre sens : les panneaux vus avant ne s'appliquent pas.
            self.branches_interdites.clear()

    # ------------------------------------------------------------------
    # Prédicats
    # ------------------------------------------------------------------
    def _mur_devant(self):
        return (self.distance_avant is not None
                and self.distance_avant < self.p.distance_mur)

    def _feu_bloquant(self):
        """On s'arrête si un feu est proche et qu'il est rouge (ou orange).

        Le topic du feu connecté fait foi. La vision ne sert qu'à savoir que
        le robot est arrivé au feu, et de secours si le topic est muet.
        """
        if not self.feu_proche:
            return False
        if self.etat_feu is not None:
            return self.etat_feu in ('rouge', 'orange')
        return FEU_ROUGE in self.proches

    def _en_grace_stop(self, t):
        return (self.t_fin_dernier_stop is not None
                and t - self.t_fin_dernier_stop < self.p.delai_grace_stop)

    def _branches_autorisees(self):
        return [b for b in self.p.preference_branches
                if b not in self.branches_interdites]

    def _memoriser_interdiction(self, d):
        if d.classe == INTERDIT_GAUCHE:
            self.branches_interdites.add(GAUCHE)
        elif d.classe == INTERDIT_DROITE:
            self.branches_interdites.add(DROITE)
        elif d.classe == SENS_INTERDIT:
            # Le panneau est posé à l'entrée de la branche interdite :
            # sa position dans l'image dit de quelle branche il s'agit.
            self.branches_interdites.add(branche_depuis_position(d.cx))


def branche_depuis_position(cx):
    """Tiers gauche de l'image -> gauche, tiers central -> tout droit, sinon droite."""
    if cx < 1 / 3:
        return GAUCHE
    if cx > 2 / 3:
        return DROITE
    return TOUT_DROIT
