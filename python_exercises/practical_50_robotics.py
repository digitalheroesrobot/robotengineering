
"""Fifty self-contained educational robotics answers. Requires NumPy only.

All functions are offline mathematical examples. They are not safety-rated
robot controllers or substitutes for MoveIt, validated collision engines,
or manufacturer limits.
"""
from __future__ import annotations
import time
import numpy as np

_EPS = 1e-9

def _v(x, n):
    a = np.asarray(x, dtype=float).reshape(-1)
    if a.size != n or not np.all(np.isfinite(a)):
        raise ValueError(f"expected {n} finite values")
    return a

# 01-10: coordinate frames and orientation
def ex01_rot_x(a):
    c,s=np.cos(a),np.sin(a); return np.array([[1,0,0],[0,c,-s],[0,s,c]],float)
def ex02_rot_y(a):
    c,s=np.cos(a),np.sin(a); return np.array([[c,0,s],[0,1,0],[-s,0,c]],float)
def ex03_rot_z(a):
    c,s=np.cos(a),np.sin(a); return np.array([[c,-s,0],[s,c,0],[0,0,1]],float)
def ex04_rpy_matrix(roll,pitch,yaw):
    return ex03_rot_z(yaw) @ ex02_rot_y(pitch) @ ex01_rot_x(roll)
def ex05_make_transform(R,p):
    R=np.asarray(R,float); p=_v(p,3)
    if R.shape!=(3,3) or not np.allclose(R.T@R,np.eye(3),atol=1e-6) or not np.isclose(np.linalg.det(R),1,atol=1e-6):
        raise ValueError("R must be a proper rotation matrix")
    T=np.eye(4); T[:3,:3]=R; T[:3,3]=p; return T
def ex06_inverse_transform(T):
    T=np.asarray(T,float)
    if T.shape!=(4,4): raise ValueError("T must be 4x4")
    R=T[:3,:3]; p=T[:3,3]; out=np.eye(4); out[:3,:3]=R.T; out[:3,3]=-R.T@p; return out
def ex07_transform_point(T,p):
    return (np.asarray(T,float) @ np.r_[_v(p,3),1.0])[:3]
def ex08_quaternion_normalize(q):
    q=_v(q,4); n=np.linalg.norm(q)
    if n<_EPS: raise ValueError("zero quaternion")
    return q/n
def ex09_quaternion_multiply(q1,q2):
    x1,y1,z1,w1=ex08_quaternion_normalize(q1); x2,y2,z2,w2=ex08_quaternion_normalize(q2)
    return np.array([w1*x2+x1*w2+y1*z2-z1*y2,w1*y2-x1*z2+y1*w2+z1*x2,w1*z2+x1*y2-y1*x2+z1*w2,w1*w2-x1*x2-y1*y2-z1*z2])
def ex10_slerp(q0,q1,u):
    a=ex08_quaternion_normalize(q0); b=ex08_quaternion_normalize(q1); u=float(u)
    if not 0<=u<=1: raise ValueError("u must be in [0,1]")
    d=float(a@b)
    if d<0: b=-b; d=-d
    if d>0.9995: return ex08_quaternion_normalize((1-u)*a+u*b)
    th=np.arccos(np.clip(d,-1,1)); return np.sin((1-u)*th)/np.sin(th)*a+np.sin(u*th)/np.sin(th)*b

# 11-18: kinematics and redundancy
def ex11_dh_transform(theta,d,a,alpha):
    ct,st,ca,sa=np.cos(theta),np.sin(theta),np.cos(alpha),np.sin(alpha)
    return np.array([[ct,-st*ca,st*sa,a*ct],[st,ct*ca,-ct*sa,a*st],[0,sa,ca,d],[0,0,0,1]],float)
def ex12_fk_2r(q,l1=1.0,l2=1.0):
    q1,q2=_v(q,2); return np.array([l1*np.cos(q1)+l2*np.cos(q1+q2),l1*np.sin(q1)+l2*np.sin(q1+q2)])
def ex13_jacobian_2r(q,l1=1.0,l2=1.0):
    q1,q2=_v(q,2); return np.array([[-l1*np.sin(q1)-l2*np.sin(q1+q2),-l2*np.sin(q1+q2)],[l1*np.cos(q1)+l2*np.cos(q1+q2),l2*np.cos(q1+q2)]])
def ex14_manipulability(J):
    J=np.asarray(J,float); return float(np.sqrt(max(0,np.linalg.det(J@J.T))))
def ex15_ik_2r(target,l1=1.0,l2=1.0,elbow=1):
    x,y=_v(target,2); c2=(x*x+y*y-l1*l1-l2*l2)/(2*l1*l2)
    if c2 < -1-1e-9 or c2 > 1+1e-9: raise ValueError("target unreachable")
    q2=np.arccos(np.clip(c2,-1,1))* (1 if elbow>=0 else -1)
    q1=np.arctan2(y,x)-np.arctan2(l2*np.sin(q2),l1+l2*np.cos(q2))
    return np.array([q1,q2])
def ex16_dls_step(J,error,damping=0.05):
    J=np.asarray(J,float); e=np.asarray(error,float)
    if damping<=0: raise ValueError("damping must be positive")
    return J.T @ np.linalg.solve(J@J.T+damping**2*np.eye(J.shape[0]),e)
def ex17_nullspace_velocity(J,primary,secondary,damping=1e-4):
    J=np.asarray(J,float); pinv=J.T@np.linalg.solve(J@J.T+damping**2*np.eye(J.shape[0]),np.eye(J.shape[0]))
    return pinv@np.asarray(primary,float)+(np.eye(J.shape[1])-pinv@J)@np.asarray(secondary,float)
def ex18_joint_limit_cost(q,lower,upper):
    q=np.asarray(q,float); lo=np.asarray(lower,float); hi=np.asarray(upper,float)
    if np.any(hi<=lo) or np.any(q<lo) or np.any(q>hi): return float("inf")
    margin=np.minimum(q-lo,hi-q); return float(np.sum(1/np.maximum(margin,1e-6)**2))

# 19-27: paths and trajectory timing
def ex19_line_path(start,end,n):
    a=_v(start,3); b=_v(end,3)
    if n<2: raise ValueError("n must be >=2")
    return np.linspace(a,b,int(n))
def ex20_polyline_length(points):
    p=np.asarray(points,float)
    if p.ndim!=2 or p.shape[1]!=3 or len(p)<2: raise ValueError("expected Nx3 points")
    return float(np.linalg.norm(np.diff(p,axis=0),axis=1).sum())
def ex21_quintic(s):
    s=np.asarray(s,float)
    if np.any((s<0)|(s>1)): raise ValueError("normalized time must be in [0,1]")
    return 10*s**3-15*s**4+6*s**5
def ex22_quintic_velocity(s,duration=1.0):
    if duration<=0: raise ValueError("duration must be positive")
    s=np.asarray(s,float); return (30*s**2-60*s**3+30*s**4)/duration
def ex23_quintic_acceleration(s,duration=1.0):
    if duration<=0: raise ValueError("duration must be positive")
    s=np.asarray(s,float); return (60*s-180*s**2+120*s**3)/duration**2
def ex24_resample_by_spacing(points,spacing):
    p=np.asarray(points,float)
    if spacing<=0: raise ValueError("spacing must be positive")
    seg=np.linalg.norm(np.diff(p,axis=0),axis=1); cum=np.r_[0,np.cumsum(seg)]
    if cum[-1]<_EPS: return p[:1].copy()
    d=np.arange(0,cum[-1],spacing); d=np.r_[d,cum[-1]]
    return np.column_stack([np.interp(d,cum,p[:,k]) for k in range(3)])
def ex25_finite_difference(values,dt):
    a=np.asarray(values,float)
    if dt<=0 or len(a)<2: raise ValueError("positive dt and >=2 samples required")
    return np.gradient(a,dt,axis=0,edge_order=1)
def ex26_joint_speed(q,dt):
    return np.max(np.abs(ex25_finite_difference(q,dt)),axis=0)
def ex27_speed_scale(required_speed,limit):
    r=np.asarray(required_speed,float); lim=np.asarray(limit,float)
    if np.any(lim<=0) or np.any(r<0): raise ValueError("speeds must be nonnegative and limits positive")
    peak=float(np.max(r/lim))
    return min(1.0,1.0/max(peak,1e-12))

# 28-33: simplified geometry and calibration
def ex28_aabb_overlap(a_min,a_max,b_min,b_max):
    return bool(np.all(np.asarray(a_min)<=np.asarray(b_max)) and np.all(np.asarray(b_min)<=np.asarray(a_max)))
def ex29_segment_aabb(p0,p1,bmin,bmax):
    p0=_v(p0,3); d=_v(p1,3)-p0; lo,hi=0.0,1.0
    for i in range(3):
        if abs(d[i])<_EPS:
            if p0[i]<bmin[i] or p0[i]>bmax[i]: return False
        else:
            t0=(bmin[i]-p0[i])/d[i]; t1=(bmax[i]-p0[i])/d[i]
            lo=max(lo,min(t0,t1)); hi=min(hi,max(t0,t1))
            if lo>hi: return False
    return True
def ex30_sphere_overlap(c1,r1,c2,r2):
    return bool(np.linalg.norm(_v(c1,3)-_v(c2,3))<=r1+r2)
def ex31_point_aabb_clearance(p,bmin,bmax):
    p=_v(p,3); lo=np.asarray(bmin,float); hi=np.asarray(bmax,float)
    outside=np.maximum(np.maximum(lo-p,p-hi),0)
    if np.all((p>=lo)&(p<=hi)): return -float(np.min(np.minimum(p-lo,hi-p)))
    return float(np.linalg.norm(outside))
def ex32_rigid_transform_fit(source,target):
    A=np.asarray(source,float); B=np.asarray(target,float)
    if A.shape!=B.shape or A.ndim!=2 or A.shape[1]!=3 or len(A)<3: raise ValueError("matching Nx3 arrays, N>=3 required")
    ac=A.mean(0); bc=B.mean(0); U,S,Vt=np.linalg.svd((A-ac).T@(B-bc)); D=np.eye(3); D[2,2]=np.linalg.det(U@Vt)
    R=Vt.T@D@U.T; t=bc-R@ac; return ex05_make_transform(R,t)
def ex33_pivot_calibration(tool_positions):
    P=np.asarray(tool_positions,float)
    if P.ndim!=2 or P.shape[1]!=3 or len(P)<4: raise ValueError("at least four 3D TCP positions required")
    # Solve 2*p_i dot c + k_i = ||p_i||^2 + common offset formulation.
    A=np.c_[2*P,np.ones(len(P))]; b=np.sum(P*P,axis=1)
    x,_,rank,_=np.linalg.lstsq(A,b,rcond=None)
    if rank<4: raise ValueError("insufficient orientation diversity")
    return x[:3], float(np.sqrt(max(0,x[3]+x[:3]@x[:3])))

# 34-36: point-cloud fundamentals
def ex34_voxel_centroids(points,voxel):
    P=np.asarray(points,float)
    if P.ndim!=2 or P.shape[1]!=3 or voxel<=0: raise ValueError("Nx3 points and positive voxel required")
    keys=np.floor(P/voxel).astype(int); unique,inv=np.unique(keys,axis=0,return_inverse=True)
    sums=np.zeros((len(unique),3)); counts=np.bincount(inv)
    np.add.at(sums,inv,P); return sums/counts[:,None]
def ex35_plane_residual(points,normal,offset):
    P=np.asarray(points,float); n=_v(normal,3); n=n/np.linalg.norm(n)
    return P@n+float(offset)
def ex36_plane_inlier_mask(points,normal,offset,threshold):
    if threshold<=0: raise ValueError("threshold must be positive")
    return np.abs(ex35_plane_residual(points,normal,offset))<=threshold

# 37-43: dynamics and control (planar 2R educational model)
def ex37_mass_matrix_2r(q,m1=1.0,m2=1.0,l1=1.0,lc1=0.5,lc2=0.5,I1=0.1,I2=0.1):
    q1,q2=_v(q,2); a=I1+I2+m1*lc1**2+m2*(l1**2+lc2**2); b=m2*l1*lc2; d=I2+m2*lc2**2
    return np.array([[a+2*b*np.cos(q2),d+b*np.cos(q2)],[d+b*np.cos(q2),d]])
def ex38_gravity_2r(q,m1=1.0,m2=1.0,l1=1.0,lc1=0.5,lc2=0.5,g=9.81):
    q1,q2=_v(q,2)
    return np.array([(m1*lc1+m2*l1)*g*np.cos(q1)+m2*lc2*g*np.cos(q1+q2),m2*lc2*g*np.cos(q1+q2)])
def ex39_coriolis_2r(q,dq,m2=1.0,l1=1.0,lc2=0.5):
    q1,q2=_v(q,2); d1,d2=_v(dq,2); h=m2*l1*lc2*np.sin(q2)
    return np.array([-h*(2*d1*d2+d2*d2),h*d1*d1])
def ex40_inverse_dynamics_2r(q,dq,ddq):
    return ex37_mass_matrix_2r(q)@_v(ddq,2)+ex39_coriolis_2r(q,dq)+ex38_gravity_2r(q)
def ex41_gravity_compensation(q):
    return ex38_gravity_2r(q)
def ex42_computed_torque(q,dq,q_ref,dq_ref,ddq_ref,kp=30.0,kd=10.0):
    e=_v(q_ref,2)-_v(q,2); de=_v(dq_ref,2)-_v(dq,2)
    desired=_v(ddq_ref,2)+kp*e+kd*de
    return ex37_mass_matrix_2r(q)@desired+ex39_coriolis_2r(q,dq)+ex38_gravity_2r(q)
def ex43_pid_step(error,integral,derivative,kp,ki,kd,dt):
    if dt<=0: raise ValueError("dt must be positive")
    return kp*error+ki*(integral+error*dt)+kd*derivative, integral+error*dt

# 44-50: ATX/AT2/AT4, batching, performance
def ex44_product_pose_in_robot(T_world_robot,T_world_product,T_product_tcp):
    return ex06_inverse_transform(T_world_robot)@T_world_product@T_product_tcp
def ex45_rank_axial_stations(stations,feasible_counts):
    s=np.asarray(stations,float); c=np.asarray(feasible_counts,int)
    if s.shape!=c.shape: raise ValueError("stations and counts must match")
    return sorted(zip(s.tolist(),c.tolist()),key=lambda x:(-x[1],x[0]))
def ex46_at2_joint_limit_check(q,dq,ddq,q_lower,q_upper,v_limit,a_limit):
    q=np.asarray(q,float); dq=np.asarray(dq,float); ddq=np.asarray(ddq,float)
    checks={"position":bool(np.all(q>=q_lower)&np.all(q<=q_upper)),
            "velocity":bool(np.all(np.abs(dq)<=v_limit)),
            "acceleration":bool(np.all(np.abs(ddq)<=a_limit))}
    checks["pass"]=all(checks.values()); return checks
def ex47_cubic_hermite(p0,v0,p1,v1,duration,u):
    if duration<=0 or not 0<=u<=1: raise ValueError("invalid duration or normalized time")
    h00=2*u**3-3*u**2+1; h10=u**3-2*u**2+u; h01=-2*u**3+3*u**2; h11=u**3-u**2
    return h00*np.asarray(p0)+h10*duration*np.asarray(v0)+h01*np.asarray(p1)+h11*duration*np.asarray(v1)
def ex48_phase_boundary_check(times,positions,velocities,position_tol=1e-6,velocity_tol=1e-5):
    t=np.asarray(times,float); p=np.asarray(positions,float); v=np.asarray(velocities,float)
    if len(t)<2 or np.any(~np.isfinite(t)) or np.any(np.diff(t)<=0): raise ValueError("at least two finite, strictly increasing times required")
    return {"time_monotonic":True,"position_continuous":bool(np.linalg.norm(p[1:]-p[:-1],axis=1).max()<=position_tol),
            "velocity_continuous":bool(np.linalg.norm(v[1:]-v[:-1],axis=1).max()<=velocity_tol)}
def ex49_batched_fk_2r(configurations,l1=1.0,l2=1.0):
    Q=np.asarray(configurations,float)
    if Q.ndim!=2 or Q.shape[1]!=2: raise ValueError("expected Nx2 joint configurations")
    if not np.all(np.isfinite(Q)): raise ValueError("joint configurations must be finite")
    q1,q2=Q[:,0],Q[:,1]
    return np.column_stack((l1*np.cos(q1)+l2*np.cos(q1+q2),l1*np.sin(q1)+l2*np.sin(q1+q2)))
def ex50_benchmark_speedup(reference_seconds,candidate_seconds):
    if reference_seconds<=0 or candidate_seconds<=0: raise ValueError("times must be positive")
    return {"speedup":float(reference_seconds/candidate_seconds),
            "time_saved_fraction":float(1-candidate_seconds/reference_seconds)}

def demo():
    print("50 Practical Robotics Exercises — answer-code demonstration")
    print("2R FK:", ex12_fk_2r([np.pi/4,-np.pi/2]))
    print("2R IK:", ex15_ik_2r([1.0,1.0]))
    print("Path length:", ex20_polyline_length(ex19_line_path([0,0,0],[1,1,0],11)))
    print("Quintic midpoint:", ex21_quintic(0.5))
    print("Dynamics torque:", ex40_inverse_dynamics_2r([0.2,0.3],[0,0],[0.1,0.2]))
    print("ATX station ranking:", ex45_rank_axial_stations([0.55,0.56,0.57],[8,10,9]))
    print("All 50 answers are callable as ex01_* through ex50_*")
if __name__ == "__main__":
    demo()
