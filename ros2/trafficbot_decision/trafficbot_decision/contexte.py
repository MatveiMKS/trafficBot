"""Contexte du behavior tree de décision : entrées, mémoire et prédicats (sans ROS).

Le contexte joue le rôle de « blackboard » : le nœud ROS y écrit les dernières
entrées reçues, les nœuds de l'arbre (`arbre.py`) y lisent les conditions et y
écrivent ce qu'ils décident. Rien ici ne dépend de ROS ni de py_trees, ce qui
permet de tout tester avec pytest. La spécification est dans `docs/BEHAVIOR_TREE.md`.
"""

from dataclasses import dataclass, field

# --- États publiés sur /decision/state (nom de l'action active de l'arbre) ---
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
    distance_mur: float = 0.35       # m, mur devant (cul-de-sac si aucune ouverture)
    timeout_feu: float = 2.0         # s sans message du feu : topic considéré muet
    preference_branches: tuple = (TOUT_DROIT, DROITE, GAUCHE)


@dataclass
class Sorties:
    """Ce que l'arbre demande au reste du système après un tick."""

    etat: str
    transition: tuple = None              # (ancien, nouveau) si l'action active a changé
    branche_choisie: str = None           # publiée en entrant dans CHOIX_BRANCHE
    branches_interdites: list = field(default_factory=list)
    demander_demi_tour: bool = False      # vrai au tick où l'on entre dans DEMI_TOUR


class Contexte:
    """Blackboard de l'arbre : entrées, mémoire de travail et prédicats.

    Le temps `t` est fourni par l'appelant (jamais lu sur l'horloge), ce qui
    rend la logique testable.
    """

    def __init__(self, params=None):
        self.p = params or Parametres()
        self.t = 0.0

        # Entrées mémorisées (dernière valeur reçue)
        self.etat_feu = None          # 'rouge', 'orange', 'vert' ou None
        self.t_feu = None             # date du dernier message du feu
        self.distance_avant = None    # m, None si pas de LiDAR
        self.a_intersection = False
        self.ouvertures = None        # set de branches ouvertes, None tant que rien n'est reçu
        self.demi_tour_fini = False

        # Mémoire de travail
        self.compteurs = {}           # classe -> nb d'images consécutives
        self.proches = set()          # classes confirmées et proches à l'instant t
        self.feu_proche = False
        self.branches_interdites = set()
        self.t_fin_dernier_stop = None

        # Écrit par les actions de l'arbre
        self.etat = SUIVRE
        self.branche_choisie = None
        self.demi_tour_demande = False   # une impasse a demandé un demi-tour
        self.sorties = Sorties(etat=SUIVRE)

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

    def maj_feu(self, etat, t=None):
        """À appeler à chaque message /traffic_light/state.

        t : date de réception ; par défaut, le temps du dernier tick.
        """
        self.etat_feu = etat.strip().lower()
        self.t_feu = self.t if t is None else t

    def maj_distance_avant(self, distance):
        """Distance minimale devant le robot, calculée depuis /scan."""
        self.distance_avant = distance

    def maj_intersection(self, valeur):
        """Le suivi de couloir signale qu'il est (ou n'est plus) à l'intersection."""
        self.a_intersection = bool(valeur)

    def maj_ouvertures(self, branches):
        """Ouvertures réelles vues par le suivi de couloir (/traffic/openings)."""
        self.ouvertures = {b for b in branches if b in BRANCHES}

    def signaler_demi_tour_fini(self):
        """Le serveur d'action de demi-tour a terminé."""
        self.demi_tour_fini = True

    # ------------------------------------------------------------------
    # Prédicats (lus par les conditions de l'arbre)
    # ------------------------------------------------------------------
    def mur_devant(self):
        return (self.distance_avant is not None
                and self.distance_avant < self.p.distance_mur)

    def cul_de_sac(self):
        """Mur devant et aucune ouverture.

        Avec les murs en carton, un mur devant est normal dans un virage : on ne
        fait demi-tour que s'il n'y a aucune ouverture. Tant que /traffic/openings
        n'a rien publié, un mur devant suffit (ancien comportement).
        """
        if not self.mur_devant():
            return False
        return self.ouvertures is None or not self.ouvertures

    def couleur_feu(self):
        """Couleur publiée par le feu connecté, ou None si le topic est muet.

        Un état plus vieux que `timeout_feu` ne compte plus : si le nœud du feu
        s'arrête pendant le rouge, le robot ne doit pas rester bloqué.
        """
        if self.etat_feu is None or self.t_feu is None:
            return None
        if self.t - self.t_feu > self.p.timeout_feu:
            return None
        return self.etat_feu

    def feu_bloquant(self):
        """Un feu est proche et il est rouge (ou orange).

        Le topic du feu connecté fait foi. La vision ne sert qu'à savoir que
        le robot est arrivé au feu, et de secours si le topic est muet.
        """
        if not self.feu_proche:
            return False
        couleur = self.couleur_feu()
        if couleur is not None:
            return couleur in ('rouge', 'orange')
        return FEU_ROUGE in self.proches

    def feu_vert(self):
        """Le feu est passé au vert (topic, ou vision si le topic est muet)."""
        couleur = self.couleur_feu()
        if couleur is not None:
            return couleur == 'vert'
        return FEU_VERT in self.proches

    def stop_a_respecter(self):
        return STOP in self.proches and not self.en_grace_stop()

    def en_grace_stop(self):
        return (self.t_fin_dernier_stop is not None
                and self.t - self.t_fin_dernier_stop < self.p.delai_grace_stop)

    def branches_autorisees(self):
        """Branches de preference_branches ouvertes et non interdites, dans l'ordre."""
        return [b for b in self.p.preference_branches
                if b not in self.branches_interdites
                and (self.ouvertures is None or b in self.ouvertures)]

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
