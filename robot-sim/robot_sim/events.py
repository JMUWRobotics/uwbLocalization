from PySide6.QtCore import QObject, Signal

from robot_sim.providers.provider import Provider


class Signals(QObject):
    update_path = Signal()
    move = Signal()

    tag_anchor = Signal(object)
    inter_anchor = Signal(object)

    draw_scene = Signal(Provider)
