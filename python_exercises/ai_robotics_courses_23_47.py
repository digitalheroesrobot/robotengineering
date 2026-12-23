"""Offline reference exercises for AI and Robotics Courses 23-47. Requires NumPy only."""
import heapq, json
import numpy as np

def ex23_standardize(train, values):
    a=np.asarray(train,float); b=np.asarray(values,float)
    if a.ndim!=2 or b.ndim!=2 or a.shape[1]!=b.shape[1] or not len(a): raise ValueError("invalid features")
    m=a.mean(0); s=a.std(0); s=np.where(s<1e-12,1,s)
    return (b-m)/s,m,s

def ex24_linear_regression(x,y):
    x=np.asarray(x,float); y=np.asarray(y,float)
    if x.ndim!=2 or y.shape!=(len(x),): raise ValueError("invalid data")
    return np.linalg.lstsq(np.c_[x,np.ones(len(x))],y,rcond=None)[0]

def ex25_softmax(z):
    z=np.asarray(z,float)
    if z.ndim!=2: raise ValueError("expected batch")
    e=np.exp(z-z.max(1,keepdims=True)); return e/e.sum(1,keepdims=True)

def ex26_q_update(q,s,a,r,ns,alpha,gamma):
    q=np.array(q,float,copy=True); q[s,a]+=alpha*(r+gamma*np.max(q[ns])-q[s,a]); return q

def ex27_nearest_demo(states,actions,q):
    s=np.asarray(states,float); a=np.asarray(actions,float); q=np.asarray(q,float)
    if s.ndim!=2 or a.ndim!=2 or len(s)!=len(a) or q.shape!=(s.shape[1],): raise ValueError("invalid demos")
    return a[np.argmin(np.sum((s-q)**2,axis=1))].copy()

def ex28_rgb_to_gray(im):
    a=np.asarray(im,float)
    if a.ndim!=3 or a.shape[2]!=3: raise ValueError("expected RGB")
    return a@np.array([.299,.587,.114])

def ex29_iou(a,b):
    a=np.asarray(a,float); b=np.asarray(b,float)
    if a.shape!=(4,) or b.shape!=(4,): raise ValueError("expected xyxy")
    inter=max(0,min(a[2],b[2])-max(a[0],b[0]))*max(0,min(a[3],b[3])-max(a[1],b[1]))
    area=lambda x:max(0,x[2]-x[0])*max(0,x[3]-x[1])
    u=area(a)+area(b)-inter
    return inter/u if u else 0.

def ex30_depth_to_points(depth,intrinsics):
    d=np.asarray(depth,float); fx,fy,cx,cy=map(float,intrinsics)
    if d.ndim!=2 or fx<=0 or fy<=0: raise ValueError("invalid depth/intrinsics")
    v,u=np.indices(d.shape); m=np.isfinite(d)&(d>0); z=d[m]
    return np.c_[(u[m]-cx)*z/fx,(v[m]-cy)*z/fy,z]

def ex31_rigid_transform(src,dst):
    a=np.asarray(src,float); b=np.asarray(dst,float)
    if a.shape!=b.shape or a.ndim!=2 or a.shape[1]!=3 or len(a)<3: raise ValueError("need matching Nx3")
    ac=a.mean(0); bc=b.mean(0); u,_,vt=np.linalg.svd((a-ac).T@(b-bc)); r=vt.T@u.T
    if np.linalg.det(r)<0: vt[-1]*=-1; r=vt.T@u.T
    return r,bc-r@ac

def ex32_visual_servo_step(error,gain,max_step):
    e=np.asarray(error,float); d=-gain*e; n=np.linalg.norm(d)
    if gain<0 or max_step<=0: raise ValueError("invalid gain/step")
    return d if n<=max_step or n==0 else d*max_step/n

def ex33_validate_task(payload,verbs):
    x=json.loads(payload) if isinstance(payload,str) else dict(payload)
    if x.get("verb") not in set(verbs) or not isinstance(x.get("target"),str) or not x["target"].strip(): raise ValueError("invalid task")
    return x

def ex34_cosine_similarity(q,emb):
    q=np.asarray(q,float); e=np.asarray(emb,float)
    if e.ndim!=2 or q.shape!=(e.shape[1],): raise ValueError("dimension mismatch")
    den=np.linalg.norm(e,axis=1)*np.linalg.norm(q)
    return np.divide(e@q,den,out=np.zeros(len(e)),where=den>0)

def ex35_validate_actions(actions,lo,hi):
    a=np.asarray(actions,float); lo=np.asarray(lo,float); hi=np.asarray(hi,float)
    if a.ndim!=2 or lo.shape!=(a.shape[1],) or hi.shape!=lo.shape or np.any(lo>hi) or not np.all(np.isfinite(a)) or np.any(a<lo) or np.any(a>hi): raise ValueError("action limits violated")
    return a.copy()

def ex36_topological_order(graph):
    nodes=set(graph)
    for v in graph.values(): nodes.update(v)
    deg={n:0 for n in nodes}
    for v in graph.values():
        for n in v: deg[n]+=1
    q=list(n for n,d in deg.items() if d==0); heapq.heapify(q); out=[]
    while q:
        n=heapq.heappop(q); out.append(n)
        for v in graph.get(n,[]):
            deg[v]-=1
            if deg[v]==0: heapq.heappush(q,v)
    if len(out)!=len(nodes): raise ValueError("cycle")
    return out

def ex37_sync_nearest(t,times,max_skew):
    a=np.asarray(times,float)
    if a.ndim!=1 or not len(a): raise ValueError("empty timestamps")
    i=int(np.argmin(abs(a-t))); skew=float(abs(a[i]-t))
    if skew>max_skew: raise ValueError("stale/skewed")
    return i,skew

def ex38_astar(grid,start,goal):
    g=np.asarray(grid,bool); h,w=g.shape
    for p in (start,goal):
        if not(0<=p[0]<h and 0<=p[1]<w) or g[p]: raise ValueError("blocked/outside")
    q=[(0,start)]; prev={start:None}; cost={start:0}
    while q:
        _,p=heapq.heappop(q)
        if p==goal: break
        for dr,dc in ((1,0),(-1,0),(0,1),(0,-1)):
            n=(p[0]+dr,p[1]+dc)
            if 0<=n[0]<h and 0<=n[1]<w and not g[n]:
                c=cost[p]+1
                if n not in cost or c<cost[n]:
                    cost[n]=c; prev[n]=p; heapq.heappush(q,(c+abs(goal[0]-n[0])+abs(goal[1]-n[1]),n))
    if goal not in prev: return []
    path=[]; p=goal
    while p is not None: path.append(p); p=prev[p]
    return path[::-1]

def ex39_kalman_1d(z,q,r,x0=0.,p0=1.):
    if q<0 or r<=0: raise ValueError("invalid variances")
    x=float(x0); p=float(p0); out=[]
    for v in z:
        p+=q; k=p/(p+r); x+=k*(v-x); p*=1-k; out.append((x,p))
    return out

def ex40_potential_step(pos,goal,obstacles,step=.1):
    p=np.asarray(pos,float); g=np.asarray(goal,float); f=g-p
    for o in np.asarray(obstacles,float).reshape(-1,2):
        d=p-o; n=np.linalg.norm(d)
        if 1e-9<n<1: f+=.1*(1/n-1)*d/n**3
    n=np.linalg.norm(f)
    return p.copy() if n<1e-12 else p+step*f/n

def ex41_greedy_assignment(cost):
    c=np.asarray(cost,float)
    if c.ndim!=2 or not np.all(np.isfinite(c)): raise ValueError("invalid cost")
    out=[]; rows=set(); cols=set()
    for k in np.argsort(c,axis=None):
        i,j=np.unravel_index(k,c.shape)
        if i not in rows and j not in cols: out.append((int(i),int(j))); rows.add(i); cols.add(j)
    return out

def ex42_model_residual(pred,meas,threshold):
    a=np.asarray(pred,float); b=np.asarray(meas,float)
    if a.shape!=b.shape: raise ValueError("shape mismatch")
    e=float(np.sqrt(np.mean((a-b)**2))); return e,e>threshold

def ex43_validate_ros_sample(now,stamp,frame,max_age):
    age=float(now)-float(stamp)
    if not frame or age<0 or age>max_age: raise ValueError("invalid frame or stale sample")
    return age

def ex44_batches(items,size):
    if size<1: raise ValueError("size must be positive")
    a=list(items); return [a[i:i+size] for i in range(0,len(a),size)]

def ex45_quantize(x,scale):
    a=np.asarray(x,float)
    if scale<=0 or not np.all(np.isfinite(a)): raise ValueError("invalid quantization")
    return np.clip(np.rint(a/scale),-127,127).astype(np.int8)

def ex46_randomize(rng,low,high,count):
    lo=np.asarray(low,float); hi=np.asarray(high,float)
    if lo.shape!=hi.shape or np.any(lo>hi) or count<1: raise ValueError("invalid ranges")
    return rng.uniform(lo,hi,size=(count,)+lo.shape)

def ex47_safety_gate(action,lo,hi,estop,age,max_age):
    a=np.asarray(action,float); lo=np.asarray(lo,float); hi=np.asarray(hi,float)
    if estop: return False,"emergency_stop"
    if age<0 or age>max_age: return False,"stale_command"
    if a.shape!=lo.shape or a.shape!=hi.shape or not np.all(np.isfinite(a)): return False,"invalid_command"
    if np.any(lo>hi) or np.any(a<lo) or np.any(a>hi): return False,"limit_violation"
    return True,"accepted"

if __name__=="__main__":
    print("AI Robotics Courses 23-47 reference labs. NumPy required; educational only.")
