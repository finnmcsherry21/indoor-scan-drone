"""FEA of P_Frame_Main: free-free modes with real component masses, harmonic response to prop imbalance, manoeuvre / wall-bump / drop stress.
Usage: drone_fea.py frame.step tag mesh_size out.json"""
import sys, json, time, numpy as np
sys.path.insert(0, __import__('os').path.dirname(__import__('os').path.abspath(__file__)))
from fea import *
STEP, TAG, SIZE, OUT = sys.argv[1], sys.argv[2], float(sys.argv[3]), sys.argv[4]
PLA_FRAME, CAD_CM3 = float(sys.argv[5]), float(sys.argv[6]); TRAY = float(sys.argv[7])      # sliced grams, CAD volume, tray grams
G = 9.81
E, NU, SY = 2600., .35, 35.; RHO = PLA_FRAME/CAD_CM3*1e-9      # effective density from the slicer, t/mm3
M = dict(motor=4.64, prop=0.8, fc=13.6, batt=43.0, strap=2.3, mtf=4.5, canopy=10.85, xiao=6.8, ep2=0.9, wiring=6.0, screws=3.5)
AUW = PLA_FRAME+TRAY+4*(M['motor']+M['prop'])+sum(M[k] for k in ('fc','batt','strap','mtf','canopy','xiao','ep2','wiring','screws'))+0.2
X, T, q = mesh_step(STEP, SIZE); m = Model(X, T, E, NU, RHO); x, y, z = X.T
MC = [(45.25,45.25),(-45.25,45.25),(-45.25,-45.25),(45.25,-45.25)]; g2t = 1e-6
def cyl(mm, r, h): mm*=g2t; return (mm*(3*r*r+h*h)/12, mm*(3*r*r+h*h)/12, mm*r*r/2)
mot = []
for (mx,my) in MC:
    n = np.where((abs(z-2.2)<.03)&(np.hypot(x-mx,y-my)<7.25)&(np.hypot(x-mx,y-my)>2.3))[0]
    mm = M['motor']+M['prop']+4*.12; mot.append(m.rigid_mass(n, mm*g2t, (mx,my,2.2+6.5), cyl(mm,6.5,10.5)))
R=18.031; nf = np.where((abs(z-8)<.03)&(np.minimum.reduce([np.hypot(x-a,y-b) for a,b in ((R,0),(-R,0),(0,R),(0,-R))])<3.85))[0]
fc = m.rigid_mass(nf, (M['fc']+1.3+3)*g2t, (0,0,12.5), cyl(16,15,7))
nb = np.where((z<.03)&(np.abs(np.abs(x)-12.4)<2.6)&((np.abs(y-14)<4.5)|(np.abs(y+28)<4.5)))[0]
bt = m.rigid_mass(nb, (M['batt']+M['strap']+TRAY)*g2t, (0,-7,-14), (45*g2t*(67.6**2+21**2)/12,45*g2t*(16**2+21**2)/12,45*g2t*(67.6**2+16**2)/12))
nn = np.where((abs(z-1.8)<.03)&(abs(x)<8.9)&(abs(y-44)<15))[0]; mt = m.rigid_mass(nn, M['mtf']*g2t, (0,44,8), cyl(4.5,10,14))
nc = np.where((z>18.4)&(z<18.7)&(abs(abs(x)-18.8)<2.2)&(abs(abs(y)-12.5)<2.8))[0]; cn = m.rigid_mass(nc, (M['canopy']+M['xiao'])*g2t, (0,2,30), cyl(17,16,18))
assert all(len(a['nodes'])>5 for a in m.masters), [len(a['nodes']) for a in m.masters]
m.build(); tot = m.mass+sum(a['m'] for a in m.masters)
f, V = m.modes(46); el = f[6:]; Phi = V[:,6:]
print(TAG, 'nodes',len(X),'tets',len(T),'AUW g',round(AUW,1),'model g',round(tot*1e6,1),'rigid',f[:6].round(2),'elastic',el[:14].round(1))
dof = lambda k: m.N0+6*k
def shape_name(i):
    v=Phi[:,i]; mz=np.array([v[dof(k)+2] for k in mot]); mxy=np.array([np.hypot(v[dof(k)],v[dof(k)+1]) for k in mot]); th=np.array([np.abs(v[dof(k)+3:dof(k)+5]).max()*8 for k in mot])
    return dict(f=float(el[i]), motor_z=mz.round(1).tolist(), motor_lat=mxy.round(1).tolist(), tilt=th.round(1).tolist(), fc_z=float(v[dof(fc)+2]), fc_rot=float(np.abs(v[dof(fc)+3:dof(fc)+6]).max()))
# harmonic response, 2 % modal damping, G6.3 residual imbalance on motor bell + prop (3.3 g), in-plane rotating force at the prop plane
ZETA=.02; fr=np.arange(40,2001,2.); w=2*np.pi*fr; lam=(2*np.pi*f)**2; mr=3.3e-6; ew=6.3
H=np.zeros((4,len(fr),6),complex); Hx=np.zeros((4,len(fr),3),complex); Hm=np.zeros((4,len(fr)))
for j,k in enumerate(mot):
    d=dof(k); F0=mr*ew*w
    for dirn,ph in ((0,1),(1,-1j)):
        arm=15.5-8.7; gen = V[d+dirn]*1.0 + (V[d+4] if dirn==0 else -V[d+3])*arm      # force at prop plane = force + moment on the motor master
        q_=(gen[None,:]*F0[:,None]*ph)/(lam[None,:]*(1+0j)-w[:,None]**2+2j*ZETA*w[:,None]*np.sqrt(lam)[None,:])
        H[j]+= q_@V[dof(fc):dof(fc)+6].T; Hx[j]+=q_@V[dof(cn):dof(cn)+3].T
acc_fc=np.sqrt((np.abs(H[:,:,:3]*w[None,:,None]**2)**2).sum((0,2)))/9810; gyr=np.sqrt((np.abs(H[:,:,3:]*w[None,:,None])**2).sum((0,2)))*180/np.pi; acc_cam=np.sqrt((np.abs(Hx*w[None,:,None]**2)**2).sum((0,2)))/9810
# broadside: vertical 1 N force on every motor -> static z stiffness of motor mounts
W = AUW/1000*G; res={}
def case(name, F, note):
    u,a,info=m.solve(F, inertia_relief=True); e,vn,s,_=m.stress(u); 
    lim=np.ones(len(X),bool); i=np.argmax(np.where(lim,vn,0)); p99=np.percentile(vn,99.9)
    U=u[:3*m.n].reshape(-1,3); res[name]=dict(vm_max=float(vn[i]),at=X[i].round(1).tolist(),vm_p999=float(p99),sf=float(SY/vn[i]),note=note,residual=info['residual'],reaction_N=info['reaction'],lin_acc_g=(np.array(a[:3])/9810).round(2).tolist()); return U,vn,u
F=np.zeros(m.N); 
for k in mot: F[dof(k)+2]=5*W/4
U5,v5,_=case('manoeuvre_5g',F,'total thrust 5 x weight, balanced by inertia (1 g gravity is inside the 5 g load factor)')
def duct_clear(U,u,k):
    mx,my=MC[k]; r=np.hypot(x-mx,y-my); n=np.where((r<33.95)&(r>33.6)&(z>12)&(z<17.6))[0]; d=dof(k); top=u[d:d+3]+np.cross(u[d+3:d+6],np.array([0,0,15.5-8.7]))
    er=np.c_[(x[n]-mx)/r[n],(y[n]-my)/r[n]]; rel=((U[n,:2]-top[:2])*er).sum(1); return float(-rel.min())
for gg in (15,20):
    mx,my=MC[0]; r=np.hypot(x-mx,y-my); ang=np.degrees(np.arctan2(y-my,x-mx)); n=np.where((r>34.6)&(abs(ang)<9)&(z>1))[0]; F=np.zeros(m.N); F[3*n]=-gg*W/len(n)
    U,vb,u=case('wall_bump_%dg'%gg,F,'%.1f N on the outer face of one duct, pushed in -X'%(gg*W)); res['wall_bump_%dg'%gg]['duct_into_prop_mm']=duct_clear(U,u,0)
    if gg==20: Ub,vb20=U,vb
F=np.zeros(m.N); F[dof(bt)+2]=20*W; U,vd,u=case('belly_drop_20g',F,'%.1f N through the battery tray snaps'%(20*W))
mx,my=MC[0]; n=np.where((z<.03)&(np.hypot(x-mx,y-my)>33.6)&(np.degrees(np.arctan2(y-my,x-mx))%360<65)&(np.degrees(np.arctan2(y-my,x-mx))%360>25))[0]
F=np.zeros(m.N); F[3*n+2]=20*W/len(n); U,vc,u=case('corner_drop_20g',F,'%.1f N up on the bottom of one duct'%(20*W)); res['corner_drop_20g']['duct_into_prop_mm']=duct_clear(U,u,0)
out=dict(tag=TAG,size=SIZE,nodes=len(X),tets=len(T),sicn_min=float(q.min()),sicn_mean=float(q.mean()),sicn_below_0p1_pct=float((q<.1).mean()*100),AUW_g=AUW,model_g=tot*1e6,E=E,rho=RHO*1e9,rigid_hz=f[:6].tolist(),modes=[shape_name(i) for i in range(20)],cases=res,frf=dict(f=fr.tolist(),fc_g=acc_fc.tolist(),gyro_dps=gyr.tolist(),cam_g=acc_cam.tolist()))
json.dump(out,open(OUT,'w'),indent=1)
np.savez_compressed(OUT[:-5]+'.npz',X=X,T=T,v5=v5,vb=vb20,vd=vd,vc=vc,Ub=Ub,Phi=Phi[:3*m.n,:12].astype('f4'),el=el)
for k,v in res.items(): print(' ',k,{a:(round(b,3) if isinstance(b,float) else b) for a,b in v.items() if a!='note'})
