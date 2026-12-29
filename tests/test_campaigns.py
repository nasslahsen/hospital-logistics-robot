"""Checks that do not need ROS: the saved test campaigns still give the README's numbers, and the
arm's inverse kinematics reaches the point it is asked for."""
import importlib.util
import math
import sys
from pathlib import Path
from unittest.mock import MagicMock

import pytest

SIM = Path(__file__).resolve().parents[1] / "09_simulation-ros2"
SCRIPTS = SIM / "robot_logistique_sim" / "scripts"


def load(name):
    spec = importlib.util.spec_from_file_location(name, SCRIPTS / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def mission():
    """mission.py with ROS replaced by stand-ins: only its geometry is used here."""
    class Node:
        pass

    ros = ["rclpy", "rclpy.executors", "rclpy.node", "rclpy.qos", "geometry_msgs", "geometry_msgs.msg",
           "nav_msgs", "nav_msgs.msg", "sensor_msgs", "sensor_msgs.msg", "nav2_msgs", "nav2_msgs.msg",
           "std_msgs", "std_msgs.msg", "nav2_simple_commander", "nav2_simple_commander.robot_navigator"]
    with pytest.MonkeyPatch.context() as patch:
        for name in ros:
            patch.setitem(sys.modules, name, MagicMock())
        sys.modules["rclpy.node"].Node = Node
        yield load("mission")


def test_ten_door_openings_out_of_ten():
    essais = load("essais")
    runs = essais.noter_porte(*essais.lire(SIM / "resultats" / "campagne_porte"))
    assert len(runs) == 10
    assert all(r["reussi"] for r in runs)
    tightest = min(min(r["marge_battant_m"], r["marge_montants_m"], r["marge_retour_m"]) for r in runs)
    assert tightest == pytest.approx(0.095, abs=0.001)


def test_four_door_openings_with_the_guard():
    essais = load("essais")
    runs = essais.noter_porte(*essais.lire(SIM / "resultats" / "campagne_porte_garde"))
    finished = [r for r in runs if "marge_battant_m" in r]  # the time limit cut the fifth one short
    assert len(runs) == 5 and len(finished) == 4
    assert all(r["reussi"] and r["retour_nav"] for r in finished)


def test_one_person_crossing_out_of_fifteen_with_one_contact():
    essais = load("essais")
    runs = essais.noter_personne(*essais.lire(SIM / "resultats" / "campagne_personne" / "avant"))
    assert len(runs) == 15
    assert sum(r["reussi"] for r in runs) == 1
    assert sum(r["contact"] for r in runs) == 1


def test_every_person_crossing_succeeds_with_the_guard():
    essais, folder = load("essais"), SIM / "resultats" / "campagne_personne"
    runs = [r for name in ("apres", "apres_2") for r in essais.noter_personne(*essais.lire(folder / name))]
    assert len(runs) == 21
    assert all(r["reussi"] and not r["contact"] for r in runs)


def test_arm_dh_table_matches_the_simulated_arm():
    dh = load("verifier_dh")
    assert dh.ecart_max() < 1e-12


@pytest.mark.parametrize("target", [(0.60, 0.272, 1.32), (0.80, 0.10, 1.32), (0.70, 0.50, 1.20)])
def test_arm_reaches_its_target(mission, target):
    (q1, q2, q3, q4), _ = mission.mgi(*target)
    assert q2 + q3 + q4 == pytest.approx(0)  # the gripper stays level
    reach = mission.L1 * math.cos(q2) + mission.L2 * math.cos(q2 + q3) + mission.L_PINCE
    x, y, z = mission.EPAULE
    tip = (x + reach * math.cos(q1), y + reach * math.sin(q1),
           z - mission.L1 * math.sin(q2) - mission.L2 * math.sin(q2 + q3))
    assert tip == pytest.approx(target, abs=1e-6)
