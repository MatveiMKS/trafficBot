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
IMMEDIAT = 'immediat'


@dataclass
class Detection:
    """Une détection déjà normalisée.

    cx : abscisse du centre de la boîte, dans [0, 1] (0 = bord gauche).
    aire : aire de la boîte divisée par l'aire de l'image, dans [0, 1].
    hauteur : hauteur de la boîte divisée par celle de l'image (0 : inconnue).
    coupee : la boîte touche le haut de l'image (panneau coupé : hauteur fausse).
    """

    classe: str
    score: float
    cx: float
    aire: float
    hauteur: float = 0.0
    coupee: bool = False


@dataclass
class Parametres:
    score_min: float = 0.5           # score minimal d'une détection
    aire_min: float = 0.02           # sans hauteur de boîte : panneau « proche » à 2 % de l'image
    # Où s'arrêter au stop et au feu : la caméra arme l'arrêt, le LiDAR dit où.
    # Un stop ou un feu confirmé à moins de distance_armement (distance estimée par la
    # taille du panneau) est armé ; le robot s'arrête à l'entrée de l'intersection
    # (/traffic/junction_ahead ou at_intersection). Si aucune intersection ne vient, il
    # s'arrête après avoir parcouru la distance estimée du panneau + marge_sans_jonction
    # (odométrie).
    distance_armement: float = 1.0   # m
    marge_sans_jonction: float = 0.15  # m
    # Feu : arrêt à cette distance de la caméra, avant l'intersection si besoin, pour
    # que le feu (de l'autre côté de l'intersection, à 27 cm du sol) reste dans l'image
    distance_arret_feu: float = 0.50  # m
    focale_y: float = 1.155          # focale verticale / hauteur de l'image (camera_info)
    hauteur_stop: float = 0.10       # m, hauteur réelle du panneau stop
    hauteur_feu: float = 0.125       # m, hauteur du boîtier du feu
    images_confirmation: int = 3     # images consécutives avant de croire un panneau
    duree_stop: float = 3.0          # s d'arrêt au stop
    delai_grace_stop: float = 5.0    # s pendant lesquelles on ignore le stop après être reparti
    # Un stop respecté reste ignoré tant qu'il est visible : il ne redéclenche un arrêt
    # qu'après oubli_stop sans le voir. Le délai de grâce seul ne suffit pas quand le
    # robot avance lentement (simulation chargée) : à la fin du délai, le même panneau
    # était encore proche et le robot s'arrêtait une deuxième fois, dans l'intersection.
    oubli_stop: float = 1.0          # s
    distance_mur: float = 0.35       # m, mur devant (cul-de-sac si aucune ouverture)
    timeout_feu: float = 2.0         # s sans message du feu : topic considéré muet
    # Couleur du feu : 'topic' (feu connecté /traffic_light/state, la vision de secours)
    # ou 'vision' (caméra seule : le topic est ignoré, utilisé avec le détecteur ONNX).
    source_feu: str = 'topic'
    # Vision seule : le vert doit être vu sur plus d'images que le rouge pour repartir
    # (une confusion rouge/vert ne doit pas lancer le robot dans l'intersection).
    images_confirmation_vert: int = 5
    # Au pied d'un T, une ouverture latérale apparaît quelques scans avant l'autre :
    # l'impasse (aucune branche autorisée) doit durer delai_impasse avant le demi-tour
    delai_impasse: float = 1.0       # s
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
        self.confirmees = set()       # classes confirmées à l'instant t
        # 'stop' / 'feu' armés -> odométrie du point d'arrêt de secours (None : inconnue),
        # ou IMMEDIAT (détecteur sans hauteur de boîte : arrêt dès l'armement)
        self.armes = {}
        self.jonction_devant = False  # /traffic/junction_ahead
        self.odometrie = None         # m parcourus depuis le démarrage
        self.branches_interdites = set()
        self.interdites_par_panneau = set()   # gauche / droite des panneaux d'interdiction
        self.sens_interdit = None             # (aire, branche) de la vue la plus proche
        self.t_debut_impasse = None
        self.t_fin_dernier_stop = None
        self.stop_respecte = False    # le stop visible a déjà été respecté
        self.t_dernier_stop_vu = None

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

        if STOP in vues:
            self.t_dernier_stop_vu = self.t

        # Compteur d'images consécutives par classe : un faux positif isolé
        # ne déclenche rien.
        self.compteurs = {c: self.compteurs.get(c, 0) + 1 for c in vues}

        self.confirmees = set()
        for classe, d in vues.items():
            if self.compteurs[classe] < self.p.images_confirmation:
                continue
            self.confirmees.add(classe)
            # Les interdictions sont mémorisées dès qu'elles sont confirmées,
            # même de loin : elles serviront à la prochaine intersection.
            self._memoriser_interdiction(d)
            if classe == STOP and not self.stop_respecte:
                self._armer('stop', d, self.p.hauteur_stop)
            elif classe in CLASSES_FEU:
                self._armer('feu', d, self.p.hauteur_feu)

    def distance_panneau(self, d, hauteur_reelle):
        """Distance caméra -> panneau (m) par le modèle sténopé, None si inconnue."""
        if d.hauteur <= 0 or d.coupee:
            return None
        return self.p.focale_y * hauteur_reelle / d.hauteur

    def _armer(self, cle, d, hauteur_reelle):
        """Arme l'arrêt au stop ou au feu ; garde le point d'arrêt de secours.

        Sans hauteur de boîte (ancien détecteur), on retombe sur l'aire : arrêt
        immédiat dès que la boîte dépasse aire_min.
        """
        if d.hauteur <= 0:
            if d.aire >= self.p.aire_min:
                self.armes[cle] = IMMEDIAT
            return
        dist = self.distance_panneau(d, hauteur_reelle)
        if dist is None:                      # panneau coupé en haut : déjà armé de plus loin
            return
        if dist <= self.p.distance_armement or cle in self.armes:
            self.armes[cle] = None if self.odometrie is None else self.odometrie + dist

    def au_point_d_arret(self, cle):
        """Le robot est là où il doit s'arrêter pour ce stop ou ce feu armé."""
        if cle not in self.armes:
            return False
        panneau = self.armes[cle]            # odométrie à laquelle la caméra arrive au panneau
        if panneau == IMMEDIAT or self.jonction_devant or self.a_intersection:
            return True
        if panneau is None or self.odometrie is None:
            return False
        if cle == 'feu':
            # Le feu est de l'autre côté de l'intersection, au-dessus du robot : on
            # s'arrête à distance_arret_feu de lui pour le voir en entier pendant
            # l'attente (plus près, son haut sort de l'image). L'entrée de
            # l'intersection reste un garde-fou.
            return self.odometrie >= panneau - self.p.distance_arret_feu
        return self.odometrie >= panneau + self.p.marge_sans_jonction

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
        """Le suivi de couloir signale qu'il est (ou n'est plus) à l'intersection.

        Ignoré pendant un demi-tour : les murs vus de travers pendant la rotation
        ressemblent à une intersection.
        """
        if self.etat == DEMI_TOUR:
            return
        if valeur and not self.a_intersection and self.etat != ATTENTE_FEU:
            # engagé dans l'intersection : le feu ne compte plus (sinon un passage au
            # rouge pendant la traversée arrêterait le robot au milieu)
            self.armes.pop('feu', None)
        self.a_intersection = bool(valeur)
        if not self.a_intersection:
            self.t_debut_impasse = None

    def maj_jonction_devant(self, valeur):
        """L'entrée d'une intersection est juste devant (/traffic/junction_ahead)."""
        self.jonction_devant = bool(valeur) and self.etat != DEMI_TOUR

    def maj_odometrie(self, distance):
        """Distance parcourue depuis le démarrage (m), intégrée depuis /odom."""
        self.odometrie = distance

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
        if self.p.source_feu == 'vision':
            return None                       # caméra seule : le topic est ignoré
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
        if not self.au_point_d_arret('feu'):
            return False
        couleur = self.couleur_feu()
        if couleur is not None:
            return couleur in ('rouge', 'orange')
        return FEU_ROUGE in self.confirmees

    def feu_vert(self):
        """Le feu est passé au vert (topic, ou vision si le topic est muet)."""
        couleur = self.couleur_feu()
        if couleur is not None:
            return couleur == 'vert'
        if FEU_VERT not in self.confirmees:
            return False
        if self.p.source_feu == 'vision':
            return self.compteurs.get(FEU_VERT, 0) >= self.p.images_confirmation_vert
        return True

    def stop_a_respecter(self):
        if self.stop_respecte:
            # « pas vu » compte depuis la fin de l'arrêt au plus tôt
            vu = max(self.t_dernier_stop_vu or 0.0, self.t_fin_dernier_stop or 0.0)
            if self.t - vu >= self.p.oubli_stop:
                self.stop_respecte = False  # panneau perdu de vue : le prochain compte
        return (self.au_point_d_arret('stop') and not self.en_grace_stop()
                and not self.stop_respecte)

    def en_grace_stop(self):
        return (self.t_fin_dernier_stop is not None
                and self.t - self.t_fin_dernier_stop < self.p.delai_grace_stop)

    def impasse_confirmee(self):
        """Aucune branche autorisée depuis au moins delai_impasse.

        Appelée à chaque tick où l'arbre constate l'impasse ; une branche autorisée
        ou la sortie de l'intersection remet le chrono à zéro.
        """
        if self.t_debut_impasse is None:
            self.t_debut_impasse = self.t
        return self.t - self.t_debut_impasse >= self.p.delai_impasse

    def effacer_interdictions(self):
        """Intersection passée ou demi-tour : les panneaux vus ne s'appliquent plus."""
        self.branches_interdites.clear()
        self.interdites_par_panneau.clear()
        self.sens_interdit = None

    def oublier_intersection(self):
        """Après un demi-tour : l'intersection et les arrêts armés étaient dans l'autre sens.

        Sans cela, une impasse ou un stop vus avant ou pendant la rotation
        redéclenchent un demi-tour, ou un arrêt loin du panneau.
        """
        self.a_intersection = False
        self.jonction_devant = False
        self.t_debut_impasse = None
        self.armes.clear()

    def branches_autorisees(self):
        """Branches de preference_branches ouvertes et non interdites, dans l'ordre."""
        return [b for b in self.p.preference_branches
                if b not in self.branches_interdites
                and (self.ouvertures is None or b in self.ouvertures)]

    def _memoriser_interdiction(self, d):
        if d.classe == INTERDIT_GAUCHE:
            self.interdites_par_panneau.add(GAUCHE)
            self.branches_interdites.add(GAUCHE)
        elif d.classe == INTERDIT_DROITE:
            self.interdites_par_panneau.add(DROITE)
            self.branches_interdites.add(DROITE)
        elif d.classe == SENS_INTERDIT:
            # Le panneau est posé à l'entrée de la branche interdite : sa position
            # dans l'image dit de quelle branche il s'agit. De loin, un panneau posé
            # sur le côté de l'intersection paraît au centre : seule la vue la plus
            # proche (la plus grande boîte) compte.
            branche = branche_depuis_position(d.cx)
            if self.sens_interdit is not None:
                aire, ancienne = self.sens_interdit
                if d.aire < aire:
                    return
                if ancienne != branche and ancienne not in self.interdites_par_panneau:
                    self.branches_interdites.discard(ancienne)
            self.sens_interdit = (d.aire, branche)
            self.branches_interdites.add(branche)


def branche_depuis_position(cx):
    """Tiers gauche de l'image -> gauche, tiers central -> tout droit, sinon droite."""
    if cx < 1 / 3:
        return GAUCHE
    if cx > 2 / 3:
        return DROITE
    return TOUT_DROIT
