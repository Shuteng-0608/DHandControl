"""Numerical translations of the supplied MATLAB finger kinematics (radians)."""
import math
import numpy as np

PARAMETERS = {
    'common': {'l':[45,43,6,6,38,37,6,7,27.29,7,6.5], 'phi9':64.19,'zeta':150},
    'little': {'l':[35,33.5,6,6,29.5,28.7,6,7,21.46,7,6.5], 'phi9':58.41,'zeta':150},
    'thumb': {'l':[52.5,50.5,6,6,32.62,7.5,6.5], 'phi9':50.34,'zeta':155},
}


def first_branch(A,B,C):
    radius=math.hypot(A,B)
    if radius < 1e-14 or abs(C/radius)>1+1e-10:
        raise ValueError('Finger linkage has no real solution')
    return math.asin(float(np.clip(-C/radius,-1,1)))-math.atan2(B,A)


def fold(angle):
    return abs((angle+math.pi)%(2*math.pi)-math.pi)


def pip(l,alpha,theta):
    a=l[0]*math.sin(theta)+l[2]*math.sin(alpha)
    b=l[0]*math.cos(theta)-l[2]*math.cos(alpha)
    epsilon=first_branch(2*a*l[3],-2*b*l[3],a*a+b*b+l[3]**2-l[1]**2)
    phi1=alpha+theta
    phi3=epsilon+theta
    phi2=math.atan2(a+l[3]*math.sin(epsilon),-b+l[3]*math.cos(epsilon))-alpha
    return [fold(v) for v in [phi1,phi2,phi3,phi1+phi2-phi3]]


def finger_angles(kind,input_rad):
    """Return s and anatomical angles, matching MATLAB's selected branch."""
    p=PARAMETERS[kind]
    l=p['l'];alpha=math.pi/6;beta=math.pi/3;gamma=3*math.pi/4
    phi1,phi2,phi3,phi4=pip(l,alpha,input_rad)
    if kind=='thumb':
        distal=math.pi-phi3-math.radians(p['phi9'])
        angles=[input_rad,distal]
        crank,rod=l[5:7]
    else:
        phi5=2*math.pi-phi3-beta-gamma
        delta=beta-(phi4-(phi2-(math.pi/2-alpha)))
        u=l[4]*math.cos(delta)-l[6]*math.cos(phi5+delta)
        v=l[4]*math.sin(delta)-l[6]*math.sin(phi5+delta)
        epsilon=first_branch(-2*v*l[7],-2*u*l[7],u*u+v*v+l[7]**2-l[5]**2)
        phi7=fold(epsilon-delta)
        angles=[input_rad,math.pi-phi3-beta,math.pi-phi7-math.radians(p['phi9'])]
        crank,rod=l[9:11]
    angle=math.radians(p['zeta'])-phi1-(math.pi/2-alpha)
    discriminant=rod*rod-(crank*math.cos(angle)-2.7)**2
    if discriminant < -1e-10:
        raise ValueError('Actuator linkage has no real solution')
    s=12.5-crank*math.sin(angle)-math.sqrt(max(0,discriminant))
    return np.array([s]+angles)
