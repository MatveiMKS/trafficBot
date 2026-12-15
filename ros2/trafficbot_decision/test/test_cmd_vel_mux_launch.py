"""Test de bout en bout du nœud cmd_vel_mux avec ROS (launch_testing).

    colcon test --packages-select trafficbot_decision --event-handlers console_direct+

Sans ROS (`python3 -m pytest test`), ce fichier est ignoré.
"""

import time
import unittest

import pytest

launch_testing = pytest.importorskip('launch_testing')

import launch  # noqa: E402
import launch_ros.actions  # noqa: E402
import launch_testing.actions  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from std_msgs.msg import String  # noqa: E402


@pytest.mark.launch_test
def generate_test_description():
    mux = launch_ros.actions.Node(
        package='trafficbot_decision', executable='cmd_vel_mux', name='cmd_vel_mux',
        parameters=[{'demi_tour_simule': True}],
    )
    return launch.LaunchDescription([mux, launch_testing.actions.ReadyToTest()])


class TestCmdVelMux(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('test_cmd_vel_mux')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_etat = self.node.create_publisher(String, '/decision/state', latched)
        self.pub_corridor = self.node.create_publisher(Twist, '/cmd_vel/corridor', 10)
        self.recus = []
        self.node.create_subscription(Twist, '/cmd_vel', self.recus.append, 10)
        self.sources = []
        self.node.create_subscription(String, '/cmd_vel_mux/source',
                                      lambda m: self.sources.append(m.data), latched)

    def tearDown(self):
        self.node.destroy_node()

    def faire_tourner(self, duree, etat=None, vitesse=None):
        """Publie l'état et la commande du couloir à 20 Hz pendant `duree` s."""
        fin = time.time() + duree
        while time.time() < fin:
            if etat is not None:
                self.pub_etat.publish(String(data=etat))
            if vitesse is not None:
                cmd = Twist()
                cmd.linear.x = vitesse
                self.pub_corridor.publish(cmd)
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def derniere(self):
        self.assertTrue(self.recus, 'rien reçu sur /cmd_vel')
        return self.recus[-1]

    def test_1_suivre_recopie_le_couloir(self):
        self.faire_tourner(1.5, etat='SUIVRE', vitesse=0.1)
        self.assertAlmostEqual(self.derniere().linear.x, 0.1, places=5)
        self.assertEqual(self.sources[-1], 'corridor')

    def test_2_stop_arrete(self):
        self.faire_tourner(0.5, etat='SUIVRE', vitesse=0.1)
        self.faire_tourner(0.5, etat='ARRET_STOP', vitesse=0.1)
        self.assertEqual(self.derniere().linear.x, 0.0)
        self.assertEqual(self.sources[-1], 'zero')

    def test_3_decision_muette_arrete(self):
        self.faire_tourner(0.5, etat='SUIVRE', vitesse=0.1)
        self.faire_tourner(1.0, vitesse=0.1)          # plus d'état pendant 1 s
        self.assertEqual(self.derniere().linear.x, 0.0)
        self.assertEqual(self.sources[-1], 'zero_timeout_etat')

    def test_4_demi_tour_simule(self):
        self.faire_tourner(0.5, etat='DEMI_TOUR', vitesse=0.1)
        self.assertEqual(self.derniere().linear.x, 0.0)
        self.assertAlmostEqual(self.derniere().angular.z, 1.047, places=3)
        self.assertEqual(self.sources[-1], 'demi_tour_simule')
