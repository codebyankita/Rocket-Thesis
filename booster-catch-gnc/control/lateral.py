"""Linear analysis of the horizontal (translation) loop around the attitude loop (Chapter 16).

Small-angle model per horizontal axis:  y'' = a (theta + delta),  theta'' = -b delta,
so y'' = a (theta - theta''/b): the gimbal side force first pushes the vehicle the
wrong way ("tail wags dog"), a right-half-plane zero at s = sqrt(b). The loop gain is
L = C_pos(s) F(s) T_att(s) (1 - s^2/b) / s^2, with T_att the closed attitude loop
(PID on angular acceleration, actuator lag 50 ms, delay 30 ms).
"""
import numpy as np
from control.attitude import pid_gains
def lateral_margins(wa, wp, tau_f, b=0.82, ff=0, zeta_a=0.7, zeta_p=1.0, wi_frac=0.3, w=None):
    w=np.logspace(-3,2,60000) if w is None else w; s=1j*w
    kp,kd,ki=pid_gains(1.0,wa,zeta_a,wi=0.2*wa)
    act=1/(0.05*s+1)*np.exp(-0.03*s)
    G=act/s**2
    Tatt=(kp+ki/s+ff*kd*s/(0.2*s+1))*G/(1+(kp+ki/s+kd*s)*G)
    kpt,kdt,kit=pid_gains(1.0,wp,zeta_p,wi=wi_frac*wp)
    F=1/(tau_f*s+1)**2
    L=(kpt+kdt*s+kit/s)*F*Tatt*(1-s**2/b)/s**2
    mag=np.abs(L); ph=np.degrees(np.unwrap(np.angle(L)))
    ic=np.where(np.diff(np.sign(mag-1))!=0)[0]
    pm=min([((ph[i]+180+180)%360)-180 for i in ic]) if len(ic) else np.inf
    g=(ph+360)%360-180
    ip=[i for i in np.where(np.diff(np.sign(g))!=0)[0] if abs(g[i])<20]
    gms=[-20*np.log10(mag[i]) for i in ip if mag[i]<1]
    gm=min(gms) if gms else np.inf
    return pm, gm, [round(w[i],3) for i in ic]
