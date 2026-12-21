"""Static pitch only. Inputs in g; positive down. Fit fixed from relative_20261221_205941."""
from math import atan2, degrees, hypot, isfinite
BX = 0.0721106874378529
BZ = 0.004729702879924358
def corrected_pitch(ax, az, ref_ax, ref_az):
    def angle(x,z):
        x,z = x-BX,z-BZ
        if not (isfinite(x) and isfinite(z) and 0.92 < hypot(x,z) < 1.08):
            raise ValueError('invalid gravity vector')
        return degrees(atan2(-x,z))
    return angle(ax,az)-angle(ref_ax,ref_az)
