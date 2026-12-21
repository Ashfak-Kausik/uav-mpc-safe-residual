"""Committed Crazyflie 2.1+ parameters (notebook entry 01, "The committed vehicle parameters"; decision Q5).

Same values as notebook/checks/params.py, which stays the source of truth; tests/test_plant.py asserts that the
two agree exactly. SI units. Sources (verified in notebook/99_audit.md, section E):
  FW = Bitcraze crazyflie-firmware, src/platform/interface/platform_defaults_cf2.h (2.1+ propellers)
  FO = J. Foerster, "System identification of the Crazyflie 2.0 nano quadrocopter", BSc thesis, ETH Zurich,
       2015, DOI 10.3929/ethz-b-000214143, Appendix A. Note: identified on the 2.0, not the 2.1+.
Only what the plant and its simulator interface need is here. Drag (entry 07) and the MPC's diagonal inertia
(entry 06) are deliberately absent.
"""
import numpy as np

g = 9.81                       # m/s^2, standard value (entry 02)
m = 0.029                      # kg, FW CF_MASS (to be weighed on arrival)
arm = 0.046                    # m, FW ARM_LENGTH, centre of mass to rotor
a = arm / np.sqrt(2)           # m, derived: effective moment arm of the X configuration (entry 01)
f_max = 0.12                   # N per rotor, FW THRUST_MAX: firmware cap, not the physical maximum (bench re-identification)
f_min = 0.012817578393224994   # N per rotor, FW THRUST_MIN: the firmware switches the motor off below it (bench re-identification)
c_tf = 0.0069928948992470565   # m, FW THRUST2TORQUE: reaction torque per unit thrust

# kg m^2, FO Appendix A: full identified inertia about the body axes. The plant uses the full matrix (entry 03).
I_full = np.array([[16.571710, 0.830806, 0.718277],
                   [0.830806, 16.655602, 1.800197],
                   [0.718277, 1.800197, 29.261652]]) * 1e-6

# s, derived from FO eq. 3.16: command-to-thrust pole 0.9695404 sampled at 500 Hz, about 0.0647 s (bench re-identification)
tau_m = -(1 / 500) / np.log(0.9695404)

f_hover = m * g / 4            # N per rotor, derived: hover thrust (entry 04)
h = 0.001                      # s, plant step (decision in entry 05)
