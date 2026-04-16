



import sys

from PySide6.QtWidgets import QApplication

from robot_sim.events import Signals
from robot_sim.providers.combined import Combined
from robot_sim.providers.ekf import EKF
from robot_sim.providers.odometry import Odometry
from robot_sim.providers.pdop import PDOP
from robot_sim.providers.reality import Reality
from robot_sim.providers.uwb_ranging import UWBRanging
from robot_sim.view_control import ControlWindow
from robot_sim.view_graph import GraphWindow


def run() -> int:
    app = QApplication(sys.argv)
    signals = Signals()

    graph_window = GraphWindow(signals)
    control_window = ControlWindow(signals)

    Reality(signals)
    Odometry(signals)
    UWBRanging(signals)
    PDOP(signals)
    Combined(signals)
    EKF(signals)

    graph_window.show()
    control_window.show()

    return app.exec()
