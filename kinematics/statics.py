"""Gravity load on every servo, from the CAD mass properties (robot_mass.py).

Units: torque in kg*cm (the unit used on servo datasheets), payload in grams.
"""
from __future__ import annotations

import numpy as np

import kinematics as K
from robot_mass import LINK_COM_MM, LINK_MASS_G

# Datasheet stall torque at 6.0 V (kg*cm)
STALL_KGCM = np.array([11.0, 11.0, 11.0, 2.2, 2.2])
SERVO_NAMES = ["MG996R", "MG996R", "MG996R", "MG90S", "MG90S"]
_AXES = [(K.AX_Z, np.zeros(3)), (K.AX_Y, K.P_J2), (K.AX_Y, K.P_J3), (K.AX_J4, K.P_W), (K.AX_J5, K.P_W)]
_DOWN = np.array([0.0, 0.0, -1.0])


def gravity_torques(q_deg, payload_g: float = 0.0, j6_deg: float = 10.0) -> np.ndarray:
    """Gravity torque (kg*cm) about each joint axis at pose q; the servo must supply the opposite. J1 ~ 0."""
    Ts = [np.eye(4)] + K.joint_frames(q_deg)
    coms = [Ts[i][:3, :3] @ LINK_COM_MM[i] + Ts[i][:3, 3] for i in range(6)]
    masses = list(LINK_MASS_G)
    if payload_g > 0:
        coms.append(K.fk(q_deg, j6_deg)[0])
        masses.append(payload_g)
    tau = np.zeros(5)
    for k in range(5):
        T = Ts[k + 1]                       # joint k+1 axis moves with its own link
        ax = T[:3, :3] @ _AXES[k][0]
        p = T[:3, :3] @ _AXES[k][1] + T[:3, 3]
        for j in range(k + 1, len(masses)):  # links (and payload) carried by joint k+1
            tau[k] += masses[j] * np.cross(coms[j] - p, _DOWN) @ ax
    return tau / 10000.0                     # g*mm -> kg*cm


def load_ratio(q_deg, payload_g: float = 0.0) -> np.ndarray:
    """|gravity torque| / stall torque for J1..J5 (1.0 = the servo stalls)."""
    return np.abs(gravity_torques(q_deg, payload_g)) / STALL_KGCM
