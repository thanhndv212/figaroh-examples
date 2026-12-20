"""TIAGo adapter for the optional calibrated FK verifier (core #287)."""

from figaroh.tools import export_validation

TOLERANCE_M = 1e-9
TOLERANCE_RAD = 1e-9


def verify_files(
    calib, nominal_urdf, exported_urdf=None, pal_yaml=None, configurations=None
):
    """Return None only on older cores. Propagate invalid files and inputs."""
    verify = getattr(export_validation, "verify_calibration_export", None)
    if verify is None:
        return None
    return verify(
        calib,
        nominal_urdf=nominal_urdf,
        exported_urdf=exported_urdf,
        pal_yaml=pal_yaml,
        configurations=configurations,
        atol_position=TOLERANCE_M,
        atol_orientation=TOLERANCE_RAD,
    )
