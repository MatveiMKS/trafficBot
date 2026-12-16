"""Behavior tree de décision du trafficBot (py_trees, sans ROS).

L'arbre est un sélecteur de priorités, ré-évalué à chaque tick (20 Hz) :

    Décision (Selector, sans mémoire)
    ├─ Demi-tour     (Sequence) : Cul-de-sac ou face à face ? → DemiTour
    ├─ Robot devant  (Sequence) : Robot trop proche ? ───────→ GarderDistance
    ├─ Feu           (Sequence) : Feu bloquant ? ────────────→ AttendreVert
    ├─ Stop          (Sequence) : Stop à respecter ? ────────→ ArretStop
    ├─ Céder         (Sequence) : Intersection occupée ? ────→ CederPassage
    ├─ Intersection  (Sequence) : À l'intersection ? ─→ Selector
    │                                ├─ Branche autorisée ? → ChoisirBranche
    │                                └─ DemanderDemiTour (impasse)
    └─ Suivre

Un sélecteur sans mémoire repart du premier enfant à chaque tick : une branche
plus prioritaire qui devient vraie interrompt l'action en cours (py_trees
appelle alors son `terminate`). Les actions qui durent (arrêt 3 s, attente du
vert, demi-tour, traversée) renvoient RUNNING. Chaque garde vaut « la condition
est vraie, ou l'action qu'elle protège est déjà en cours », pour qu'une action
commencée aille au bout même si le panneau sort de l'image.

Toutes les données passent par le `Contexte` (contexte.py), qui joue le rôle
de blackboard. `DecisionBT` garde la même interface que l'ancienne FSM
(`maj_*`, `cycle(t)` -> `Sorties`), donc le nœud ROS change à peine.

Les branches « Robot devant » et « Céder » ne servent qu'avec plusieurs robots :
leurs conditions lisent les topics flotte/* (nœud `flotte`, flotte.py). Avec un
seul robot, ces topics sont muets et les deux branches ne se déclenchent jamais.
"""

import py_trees
from py_trees.common import Status

from trafficbot_decision.contexte import (
    ARRET_STOP, ATTENTE_FEU, CEDER_PASSAGE, CHOIX_BRANCHE, DEMI_TOUR,
    DISTANCE_SECURITE, SUIVRE, Contexte, Sorties,
)


# ----------------------------------------------------------------------
# Feuilles génériques
# ----------------------------------------------------------------------
class Condition(py_trees.behaviour.Behaviour):
    """SUCCESS si le prédicat est vrai, FAILURE sinon."""

    def __init__(self, nom, predicat):
        super().__init__(nom)
        self.predicat = predicat

    def update(self):
        return Status.SUCCESS if self.predicat() else Status.FAILURE


class Action(py_trees.behaviour.Behaviour):
    """Action de l'arbre : publie son nom d'état tant qu'elle est active."""

    etat = None

    def __init__(self, nom, ctx):
        super().__init__(nom)
        self.ctx = ctx
        self.en_cours = False

    def initialise(self):
        self.en_cours = True
        self.entrer()

    def update(self):
        self.ctx.etat = self.etat
        return self.avancer()

    def terminate(self, new_status):
        # Appelé quand l'action finit (SUCCESS) ou est interrompue (INVALID).
        if self.en_cours:
            self.en_cours = False
            self.sortir()

    # À surcharger
    def entrer(self):
        pass

    def avancer(self):
        return Status.RUNNING

    def sortir(self):
        pass


# ----------------------------------------------------------------------
# Actions
# ----------------------------------------------------------------------
class Suivre(Action):
    """Laisse le suivi de couloir conduire. Ne se termine jamais."""

    etat = SUIVRE


class ArretStop(Action):
    """Arrêt de `duree_stop` secondes au panneau stop."""

    etat = ARRET_STOP

    def entrer(self):
        self.t_debut = self.ctx.t

    def avancer(self):
        if self.ctx.t - self.t_debut >= self.ctx.p.duree_stop:
            return Status.SUCCESS
        return Status.RUNNING

    def sortir(self):
        # Le délai de grâce part de là : le stop est encore dans l'image.
        self.ctx.t_fin_dernier_stop = self.ctx.t
        self.ctx.stop_respecte = True
        self.ctx.armes.pop('stop', None)


class AttendreVert(Action):
    """Arrêt au feu rouge ou orange jusqu'au vert."""

    etat = ATTENTE_FEU

    def avancer(self):
        return Status.SUCCESS if self.ctx.feu_vert() else Status.RUNNING

    def sortir(self):
        # Vert : on passe. Le feu ne doit plus arrêter le robot dans l'intersection.
        if self.ctx.feu_vert():
            self.ctx.armes.pop('feu', None)


class GarderDistance(Action):
    """Arrêt derrière un autre robot trop proche, jusqu'à ce qu'il s'éloigne.

    Hystérésis : on s'arrête sous distance_securite et on ne repart qu'au-delà de
    distance_reprise, pour ne pas avancer et freiner à chaque tick.
    """

    etat = DISTANCE_SECURITE

    def avancer(self):
        return Status.SUCCESS if self.ctx.robot_degage() else Status.RUNNING


class CederPassage(Action):
    """Arrêt avant une intersection réservée par un autre robot."""

    etat = CEDER_PASSAGE

    def avancer(self):
        return Status.RUNNING if self.ctx.doit_ceder() else Status.SUCCESS


class ChoisirBranche(Action):
    """Traverse l'intersection par la première branche autorisée.

    Reste RUNNING tant que /traffic/at_intersection vaut true ; c'est la garde
    « À l'intersection ? » qui l'interrompt à la sortie.
    """

    etat = CHOIX_BRANCHE

    def entrer(self):
        self.ctx.t_debut_impasse = None
        branche = self.ctx.branches_autorisees()[0]
        self.ctx.branche_choisie = branche
        self.ctx.sorties.branche_choisie = branche

    def sortir(self):
        self.ctx.branche_choisie = None
        # Interrompue par un stop ou un feu au milieu de l'intersection : on garde
        # les interdictions pour la reprise. Sinon l'intersection est passée.
        if not self.ctx.a_intersection:
            self.ctx.effacer_interdictions()


class DemanderDemiTour(py_trees.behaviour.Behaviour):
    """Impasse à l'intersection : lève le drapeau lu par la branche Demi-tour."""

    def __init__(self, ctx):
        super().__init__('Impasse : demander un demi-tour')
        self.ctx = ctx

    def update(self):
        # attendre que les ouvertures se stabilisent (pied d'un T) avant de conclure
        if not self.ctx.impasse_confirmee():
            return Status.RUNNING
        self.ctx.demi_tour_demande = True
        return Status.SUCCESS


class DemiTour(Action):
    """Demi-tour via l'action /u_turn ; finit quand le serveur a répondu."""

    etat = DEMI_TOUR

    def entrer(self):
        self.ctx.demi_tour_fini = False
        self.ctx.sorties.demander_demi_tour = True

    def avancer(self):
        return Status.SUCCESS if self.ctx.demi_tour_fini else Status.RUNNING

    def sortir(self):
        # On repart dans l'autre sens : les panneaux vus avant ne s'appliquent pas.
        self.ctx.demi_tour_demande = False
        self.ctx.effacer_interdictions()
        self.ctx.oublier_intersection()


# ----------------------------------------------------------------------
# Construction de l'arbre
# ----------------------------------------------------------------------
def _garde(nom, action, predicat):
    """Sequence réactive : condition (ou action déjà en cours) puis action."""
    return py_trees.composites.Sequence(nom, memory=False, children=[
        Condition(nom + ' ?', lambda: predicat() or action.en_cours),
        action,
    ])


def construire_arbre(ctx):
    demi_tour = DemiTour('Demi-tour', ctx)
    attente = AttendreVert('Attendre le vert', ctx)
    arret = ArretStop('Arrêt 3 s', ctx)
    choix = ChoisirBranche('Choisir la branche', ctx)
    distance = GarderDistance('Garder la distance', ctx)
    ceder = CederPassage('Céder le passage', ctx)

    intersection = py_trees.composites.Sequence('Intersection', memory=False, children=[
        Condition("À l'intersection ?", lambda: ctx.a_intersection),
        py_trees.composites.Selector('Branche ou impasse', memory=False, children=[
            _garde('Branche autorisée', choix, lambda: bool(ctx.branches_autorisees())),
            DemanderDemiTour(ctx),
        ]),
    ])

    return py_trees.composites.Selector('Décision', memory=False, children=[
        _garde('Cul-de-sac', demi_tour,
               lambda: (ctx.cul_de_sac() or ctx.demi_tour_demande
                        or ctx.doit_faire_demi_tour_face_a_face())),
        _garde('Robot trop proche', distance, ctx.robot_trop_proche),
        _garde('Feu bloquant', attente, ctx.feu_bloquant),
        _garde('Stop à respecter', arret, ctx.stop_a_respecter),
        _garde('Intersection occupée', ceder, ctx.doit_ceder),
        intersection,
        Suivre('Suivre', ctx),
    ])


class DecisionBT:
    """Behavior tree de décision, avec l'interface de l'ancienne FSM."""

    def __init__(self, params=None):
        self.ctx = Contexte(params)
        self.arbre = construire_arbre(self.ctx)

    # Entrées : délégation au contexte
    def maj_detections(self, detections):
        self.ctx.maj_detections(detections)

    def maj_feu(self, etat, t=None):
        self.ctx.maj_feu(etat, t)

    def maj_distance_avant(self, distance):
        self.ctx.maj_distance_avant(distance)

    def maj_intersection(self, valeur):
        self.ctx.maj_intersection(valeur)

    def maj_ouvertures(self, branches):
        self.ctx.maj_ouvertures(branches)

    def maj_robot_devant(self, distance, t=None):
        self.ctx.maj_robot_devant(distance, t)

    def maj_ceder(self, valeur, t=None):
        self.ctx.maj_ceder(valeur, t)

    def maj_face_a_face(self, valeur, t=None):
        self.ctx.maj_face_a_face(valeur, t)

    def signaler_demi_tour_fini(self):
        self.ctx.signaler_demi_tour_fini()

    @property
    def etat(self):
        return self.ctx.etat

    @property
    def branches_interdites(self):
        return self.ctx.branches_interdites

    def cycle(self, t):
        """Un tick de l'arbre. Retourne les Sorties de ce tick."""
        ctx = self.ctx
        ctx.t = t
        ancien = ctx.etat
        ctx.sorties = Sorties(etat=ancien)

        # Une action qui vient de finir (SUCCESS) laisse la main : on re-tique
        # pour que l'action suivante démarre dans le même cycle. Suivre ne
        # finissant jamais, deux ou trois ticks suffisent toujours.
        for _ in range(4):
            self.arbre.tick_once()
            if self.arbre.status != Status.SUCCESS:
                break

        s = ctx.sorties
        s.etat = ctx.etat
        if s.etat != ancien:
            s.transition = (ancien, s.etat)
        s.branches_interdites = sorted(ctx.branches_interdites)
        return s

    def dessin(self):
        """Arbre en texte, avec l'état de chaque nœud au dernier tick."""
        return py_trees.display.unicode_tree(self.arbre, show_status=True)
