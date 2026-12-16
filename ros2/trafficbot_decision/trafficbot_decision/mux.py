"""Arbitrage de /cmd_vel selon l'action du behavior tree (sans ROS).

Le nœud `cmd_vel_mux` est le seul à publier sur /cmd_vel. Il recopie la
commande de la source que l'action active de l'arbre (`/decision/state`) désigne,
ou publie une vitesse nulle. Toute la logique est ici, sans ROS, pour être testée
avec pytest ; le nœud ROS (`cmd_vel_mux.py`) ne fait que brancher les topics.
Spécification : `docs/BEHAVIOR_TREE.md`, section « Arbitrage de /cmd_vel ».
"""

from dataclasses import dataclass

from trafficbot_decision.contexte import (
    ARRET_STOP, ATTENTE_FEU, CEDER_PASSAGE, CHOIX_BRANCHE, DEMI_TOUR,
    DISTANCE_SECURITE, SUIVRE,
)

# --- Sources de commande (topics /cmd_vel/<source>) ---
CORRIDOR = 'corridor'   # suivi de couloir (#5)
U_TURN = 'u_turn'       # serveur de l'action /u_turn (#8)
SOURCES = (CORRIDOR, U_TURN)

# Source recopiée pour chaque action ; None = vitesse nulle.
SOURCE_PAR_ETAT = {
    SUIVRE: CORRIDOR,
    CHOIX_BRANCHE: CORRIDOR,   # le suivi de couloir longe la branche choisie (#10)
    ARRET_STOP: None,
    ATTENTE_FEU: None,
    DEMI_TOUR: U_TURN,
    DISTANCE_SECURITE: None,   # un autre robot est juste devant
    CEDER_PASSAGE: None,       # intersection réservée par un autre robot
}

# --- Raison de la commande publiée (topic de débogage /cmd_vel_mux/source) ---
ZERO = 'zero'                                 # action à l'arrêt (stop, feu)
ZERO_TIMEOUT_ETAT = 'zero_timeout_etat'       # /decision/state muet (ou jamais reçu)
ZERO_TIMEOUT_SOURCE = 'zero_timeout_source'   # la source active est muette
ZERO_ETAT_INCONNU = 'zero_etat_inconnu'       # nom d'action inconnu
DEMI_TOUR_SIMULE = 'demi_tour_simule'         # pas de serveur /u_turn : rotation sur place


@dataclass
class Commande:
    """Vitesse du robot : linéaire (m/s, axe x) et angulaire (rad/s, axe z)."""

    lineaire: float = 0.0
    angulaire: float = 0.0


ARRET = Commande()


@dataclass
class ParametresMux:
    timeout_etat: float = 0.5               # s sans /decision/state : vitesse nulle
    timeout_source: float = 0.5             # s sans commande de la source active : vitesse nulle
    demi_tour_simule: bool = True           # pivoter sur place si personne ne publie /cmd_vel/u_turn
    vitesse_demi_tour_simule: float = 1.047  # rad/s ; π/3 : 180° en 3 s (duree_demi_tour_simule)


class Mux:
    """Choisit la commande à publier sur /cmd_vel.

    Le temps `t` est fourni par l'appelant (jamais lu sur l'horloge), comme dans
    `Contexte`, ce qui rend la logique testable.
    """

    def __init__(self, params=None):
        self.p = params or ParametresMux()
        self.etat = None              # dernière action reçue sur /decision/state
        self.t_etat = None            # instant du dernier message /decision/state
        self.source = None            # source désignée par l'action courante
        self.t_entree_source = None   # instant où cette source a été choisie
        self.commandes = {}           # source -> (Commande, instant de réception)

    # ------------------------------------------------------------------
    def maj_etat(self, etat, t):
        """Message reçu sur /decision/state. Renvoie vrai si l'action a changé."""
        change = etat != self.etat
        self.etat = etat
        self.t_etat = t
        source = SOURCE_PAR_ETAT.get(etat)
        if source != self.source:
            # Changement de source : les commandes reçues avant sont périmées.
            # SUIVRE <-> CHOIX_BRANCHE garde le suivi de couloir sans coupure.
            self.source = source
            self.t_entree_source = t
        return change

    def maj_commande(self, source, commande, t):
        """Message reçu sur /cmd_vel/<source>."""
        self.commandes[source] = (commande, t)

    # ------------------------------------------------------------------
    def calculer(self, t, serveur_u_turn=False):
        """Commande à publier à l'instant t et sa raison.

        serveur_u_turn : vrai si un nœud publie sur /cmd_vel/u_turn (serveur #8
        lancé) ; sinon, en DEMI_TOUR, le mux simule la rotation.
        """
        if self.etat is None or t - self.t_etat > self.p.timeout_etat:
            return ARRET, ZERO_TIMEOUT_ETAT
        if self.etat not in SOURCE_PAR_ETAT:
            return ARRET, ZERO_ETAT_INCONNU
        if self.source is None:
            return ARRET, ZERO

        if self.source == U_TURN and not serveur_u_turn and self.p.demi_tour_simule:
            return Commande(0.0, self.p.vitesse_demi_tour_simule), DEMI_TOUR_SIMULE

        recue = self.commandes.get(self.source)
        if recue is None:
            return ARRET, ZERO_TIMEOUT_SOURCE
        commande, t_commande = recue
        if t_commande < self.t_entree_source or t - t_commande > self.p.timeout_source:
            return ARRET, ZERO_TIMEOUT_SOURCE
        return commande, self.source
