"""Venom: a 12-servo quadruped, its gait code, and its MuJoCo twin."""
import logging as _logging

__version__ = "0.2.0"
_logging.getLogger("venom").addHandler(_logging.NullHandler())   # a library: the app decides what is shown
