"""Phoenix helpers shared by every subsystem and simulation model."""

import copy

from phoenix6 import configs

# Phoenix 6 27.0.0b1 shares the inner settings of every configuration it creates.
# Editing one would change the next, so keep untouched copies and hand out new ones.
_TALON_FX_DEFAULTS = copy.deepcopy(configs.TalonFXConfiguration())
_CANCODER_DEFAULTS = copy.deepcopy(configs.CANcoderConfiguration())


def new_talon_fx_config() -> configs.TalonFXConfiguration:
    """Return default settings that belong to one motor only."""
    return copy.deepcopy(_TALON_FX_DEFAULTS)


def new_cancoder_config() -> configs.CANcoderConfiguration:
    """Return default settings that belong to one encoder only."""
    return copy.deepcopy(_CANCODER_DEFAULTS)


def check_status(status, operation: str) -> None:
    """Report failed Phoenix configuration and control requests."""
    if not status.is_ok():
        raise RuntimeError(f"{operation} failed: {status}")
