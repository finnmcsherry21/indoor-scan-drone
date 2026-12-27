"""IndoorScan-25 mass, thrust, power, control, blur, crash and thermal numbers. Writes drone_performance.json and the plots.
Every input is tagged: [T] T-Motor M1103 KV8000 bench table, [CAD] CAD or slicer, [DS] vendor data, [A] assumption."""
import json, sys, os, numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt, matplotlib.tri as mtri
H=os.path.dirname(os.path.abspath(__file__)); DOC=sys.argv[1]; g=9.81; rho=1.20
r4,r5=[json.load(open(f'{H}/fea_{t}.json')) for t in ('rev4','rev5')]
W4,W5=r4['AUW_g'],r5['AUW_g']
# [T] https://www.ligpower.com/product/m1103-fpv-motor.html   (current A, thrust g, power W)
T65=np.array([[1.0,28.9,12.2],[2.8,72.7,34.8],[4.3,106.2,53.8],[6.0,138.3,75.5],[9.7,194.6,120.9]])          # GF 65MMS-2 at 12.6 V
T63=np.array([[.6,12.8,4.7],[2.2,35.8,18.7],[6.2,62.8,51.5],[7.9,87.3,65.7],[11.7,109.8,96.3]])               # GF 63MM-3 at 8.4 V, same diameter and blade count as the 2512
T20=np.array([[1.3,19.2,15.8],[3.6,50.6,44.7],[5.5,81.5,68.3],[8.8,114.5,110.1],[15.4,137.3,189.5]])          # GF 2023-3 at 12.6 V
k=lambda t: t[:,1]/t[:,2]**(2/3)      # g per W^(2/3): constant for a fixed figure of merit
k3=k(T63); K3=(np.median(k3),k3.min(),k3.max())
P65=lambda T: np.exp(np.interp(np.log(T),np.log(T65[:,1]),np.log(T65[:,2]))); P3=lambda T,kk: (T/kk)**1.5
BLOCK=1.06                             # [A] 6 % extra thrust for spokes, arms and downwash drag on the frame
E_USE=.550*11.4*.80; P_AV=.75*5/.88    # Wh: 80 % of the Tattu 3S 550 mAh [DS]; avionics 0.75 A at 5 V through an 88 % BEC [A]
def hover(W,prop):
    T=W/4*BLOCK
    if prop=='2512': p=[P3(T,x) for x in (K3[0],K3[2],K3[1])]
    else: p=[P65(T)]*3
    P=[4*x+P_AV for x in p]; return dict(T_g=T,P_W=P,I_A=[x/11.1 for x in P],min=[E_USE/x*60 for x in P])
hv={(t,p):hover(W,p) for t,W in (('rev4',W4),('rev5',W5)) for p in ('2512','65MMS')}
A=np.pi*.03175**2; vi=np.sqrt(W5/1000*g/4/(2*rho*A)); 
# rpm: 65MMS from its own thrust-rpm rows; 2512 from thrust coefficient 0.11-0.16 for a 3 blade, pitch/diameter 0.48 prop [A]
rp=np.array([[26216,28.9],[39422,72.7],[47094,106.2],[50444,138.3]]); c65=np.median(rp[:,1]/rp[:,0]**2)
def rpm65(T): return np.sqrt(T/c65)
def rpm25(T,ct): return 60*np.sqrt(T/1000*g/(ct*rho*.0635**4))
T5=W5/4*BLOCK; T4=W4/4*BLOCK; f65=rpm65(T5)/60; f25=(rpm25(T5,.16)/60,rpm25(T5,.11)/60); f25_4=(rpm25(T4,.16)/60,rpm25(T4,.11)/60)
TWR=dict(p2512=[137.3*4/W5,194.6*4/W5],p65=194.6*4/W5,rev4_2512=[137.3*4/W4,194.6*4/W4])
# roll inertia from the parts (kg m2) and rate-loop crossover
m=dict(mot=(5.92e-3,.04525,.0),); Ix=4*5.92e-3*.04525**2+70.9e-3*(.047**2)+65.2e-3*(.026**2+.02**2/6)+17.65e-3*(.018**2+.012**2)+18e-3*(.01**2)+4.5e-3*.005**2
tq=.5*(194.6*4/1000*g)*.04525*2/2       # N m per unit roll output, X frame, thrust-linear
wc=lambda P: P*tq/Ix
def loop(P,I,D,fd=40.,fg=80.,tau=.020,dl=.004):
    """Rate loop: PID with D filter, 2nd-order gyro low-pass, 20 ms motor lag [A], 4 ms delay [A], airframe torque/(I s). Returns crossover (rad/s), phase margin, gain margin (dB)."""
    w=np.geomspace(3,2000,20000); s=1j*w; wg=2*np.pi*fg
    L=(P+I/s+D*s/(1+s/(2*np.pi*fd)))*tq/(Ix*s)/(1+tau*s)*np.exp(-dl*s)*wg**2/(s**2+1.414*wg*s+wg**2)
    ph=np.degrees(np.unwrap(np.angle(L))); ph-=360*round((ph[0]+140)/360); m=np.abs(L); c=np.where((m[:-1]>1)&(m[1:]<=1))[0]; x=np.where((ph[:-1]>-180)&(ph[1:]<=-180))[0]
    return dict(wc=w[c[-1]],pm=180+min(ph[c]),gm_dB=-20*np.log10(m[x[0]]) if len(x) else np.inf)
# blur
W_PX=1600; HFOV=60.; fx=W_PX/2/np.tan(np.radians(HFOV/2)); LINE=1/15.    # [A] 60 deg horizontal field of view; UXGA frame read out over 1/15 s
blur=lambda v,te,Z: v*te*fx/Z; skew=lambda v,Z: v*LINE*fx/Z; rblur=lambda d,te: np.radians(d)*te*fx
# crash
def crash(res,W,t):
    F20=20*W/1000*g; d=res['cases']['wall_bump_20g']; z=np.load(f'{H}/fea_{t}.npz'); X,U=z['X'],z['Ub'].reshape(-1,3)
    face=(X[:,0]>X[:,0].max()-.6)&(abs(X[:,1]-45.25)<6); hub=np.hypot(X[:,0],X[:,1])<20
    kst=F20/abs(U[face,0].mean()-U[hub,0].mean())*1000   # N/m between the struck face and the hub, rigid wall SF=d['sf']; Fb=F20*SF; Fp=F20*2.0/d['duct_into_prop_mm']
    SF=d['sf']; Fb=F20*SF; Fp=F20*2.0/d['duct_into_prop_mm']
    return dict(k_Npmm=kst/1000,v_break=Fb/np.sqrt(kst*W/1000),v_prop=Fp/np.sqrt(kst*W/1000),g_break=20*SF,g_at_0p5=.5*np.sqrt(kst*W/1000)/(W/1000*g),g_at_1p5=1.5*np.sqrt(kst*W/1000)/(W/1000*g))
cr={'rev4':crash(r4,W4,'rev4'),'rev5':crash(r5,W5,'rev5')}
# electrical
R_pack=.030; sag=lambda I: I*R_pack     # [A] 3 cells x 8 mOhm + XT30 and 16 AWG lead 6 mOhm
I_full={'65MMS':4*9.7,'tri':4*15.4}; lead=.075*2*.0842*1.0   # 24 AWG 84.2 mOhm/m, two phases of 75 mm
# thermal [A]: natural convection + radiation 10-20 W/m2K on the bare XIAO stack, 1.1e-3 m2 wet area
xi=lambda P,h: 25+P/(h*1.1e-3+.003)
th=dict(xiao_wifi_cam_C=[xi(1.4,20),xi(1.4,10)],xiao_wifi_off_C=[xi(.7,20),xi(.7,10)],xiao_idle_C=[xi(.19,20),xi(.19,10)])
mot_loss=.27*(hv[('rev5','65MMS')]['P_W'][0]-P_AV)/4; mot_loss3=.27*(hv[('rev5','2512')]['P_W'][0]-P_AV)/4; hA=[80*7.5e-4+.02,200*7.5e-4+.02]   # [A] 27 % of input lost as heat, h 80-200 W/m2K on a bell spinning in the wash
th['motor_loss_W']=[mot_loss,mot_loss3]; th['motor_case_C']=dict(p65=[25+mot_loss/hA[1],25+mot_loss/hA[0]],p2512=[25+mot_loss3/hA[1],25+mot_loss3/hA[0]])
out=dict(AUW=dict(rev4=W4,rev5=W5),k3=K3,hover={f'{a}_{b}':v for (a,b),v in hv.items()},TWR=TWR,disk_loading_N_m2=W5/1000*g/4/A,induced_m_s=vi,tip_clearance_pct=dict(p2512=2/31.75*100,p65=1.25/32.5*100),
 hover_1P_hz=dict(p65=f65,p2512=f25,p2512_rev4=f25_4),BPF_hz=dict(p65=2*f65,p2512=[3*x for x in f25]),max_1P_hz=dict(p65=50444/60),inertia_kgm2=Ix,torque_per_unit=tq,
 rate_loop=dict(ardupilot_default=loop(.135,.135,.0036,20.,20.),new=loop(.055,.055,.0012),default_gains_80Hz=loop(.135,.135,.0036,40.,80.)),fx_px=fx,
 blur=dict(v150_30ms_1p5m=blur(1.5,.030,1.5),v30_30ms_1p5m=blur(.3,.030,1.5),skew_v150=skew(1.5,1.5),skew_v30=skew(.3,1.5),rot12dps_30ms=rblur(12,.030),rot90dps_30ms=rblur(90,.030)),
 crash=cr,elec=dict(I_full=I_full,batt_limit_A=.55*95,sag_hover_V=sag(hv[('rev5','65MMS')]['I_A'][0]),sag_35A_V=sag(35),C_hover={p:hv[('rev5',p)]['I_A'][0]/.55 for p in('2512','65MMS')},bec_load_A=.75,bec_A=2.0,phase_lead_mOhm=lead*1000,uart_lead_drop_mV=.35*2*.06*.213*1000),thermal=th)
json.dump(out,open(H+'/drone_performance.json','w'),indent=1,default=float)
fr=lambda r,a,b,k:float(np.max(np.array(r['frf'][k])[(np.array(r['frf']['f'])>=a)&(np.array(r['frf']['f'])<=b)]))
out['vib']={t:{n:[fr(r,a,b,k) for k in('gyro_dps','fc_g','cam_g')] for n,a,b in(('p2512',*(f25_4 if t=='rev4' else f25)),('p65',f65*.94,f65*1.06),('spool',60,400))} for t,r in(('rev4',r4),('rev5',r5))}
json.dump(out,open(H+'/drone_performance.json','w'),indent=1,default=float)
def show(o,p=''):
    for a,b in o.items():
        if isinstance(b,dict): show(b,p+a+'.')
        else: print(p+a, np.round(np.array(b,float),4).tolist())
show(out)
# ---- plots ----
C=dict(a='#8c99a8',b='#0b7fab',r='#d1495b',o='#edae49',g='#3a8a5f'); plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,'figure.dpi':110})
fig,ax=plt.subplots(1,3,figsize=(15,4.6))
parts=[('Printed PLA',r4['AUW_g']-W4+118.51,70.88+10.85+19.90+.21),('Battery',43,43),('Motors, props',4*5.44,4*5.44),('Flight controller',13.6,13.6),('Camera, sensors, wiring',0,0)]
rest=W5-sum(p[2] for p in parts); parts[-1]=(parts[-1][0],rest,rest); b=[0,0]; cols=['#0b7fab','#edae49','#8c99a8','#3a8a5f','#c9ced6']
for (n,x,y),c in zip(parts,cols):
    ax[0].bar(['Rev 4','Rev 5'],[x,y],bottom=b,color=c,label=n,width=.55); [ax[0].text(i,b[i]+v/2,f'{v:.0f}',ha='center',va='center',color='white' if c!='#c9ced6' else 'black') for i,v in enumerate((x,y))]; b=[b[0]+x,b[1]+y]
[ax[0].text(i,b[i]+3,f'{b[i]:.0f} g',ha='center',weight='bold') for i in(0,1)]; ax[0].set_ylabel('take-off mass (g)'); ax[0].set_ylim(0,300); ax[0].legend(fontsize=8,ncol=2,loc='upper center'); ax[0].set_title('Mass (sliced PLA)')
lab=['Rev 4\n2512-3','Rev 5\n2512-3','Rev 4\n65MMS-2','Rev 5\n65MMS-2']; ks=[('rev4','2512'),('rev5','2512'),('rev4','65MMS'),('rev5','65MMS')]
v=[hv[x]['min'][0] for x in ks]; lo=[hv[x]['min'][0]-min(hv[x]['min']) for x in ks]; hi=[max(hv[x]['min'])-hv[x]['min'][0] for x in ks]
ax[1].bar(lab,v,color=[C['a'],C['b'],C['a'],C['b']],width=.6,yerr=[lo,hi],capsize=4); [ax[1].text(i+.12,x+.06,f'{x:.1f}',weight='bold') for i,x in enumerate(v)]; ax[1].set_ylabel('hover time, 80 % of 550 mAh (min)'); ax[1].set_title('Hover time by frame and prop'); ax[1].set_ylim(0,4.5)
T=np.linspace(20,130,60); ax[2].plot(T,P65(T),color=C['b'],label='65MMS 2-blade at 12.6 V (measured)'); ax[2].plot(T65[:4,1],T65[:4,2],'o',color=C['b']); ax[2].plot(T,P3(T,K3[0]),color=C['r'],label='2.5 in 3-blade, scaled'); ax[2].fill_between(T,P3(T,K3[2]),P3(T,K3[1]),color=C['r'],alpha=.15); ax[2].plot(T63[:,1],T63[:,2],'s',color=C['r'],label='63MM-3 at 8.4 V (measured)'); ax[2].axvline(T5,color='k',ls=':'); ax[2].text(T5+1,120,'hover, Rev 5'); ax[2].set(xlabel='thrust per motor (g)',ylabel='electrical power per motor (W)',title='T-Motor M1103 KV8000 bench data',ylim=(0,140)); ax[2].legend(fontsize=8,loc='lower right')
fig.tight_layout(); fig.savefig(DOC+'/analysis_mass_power.png',dpi=170); plt.close(fig)
fig,ax=plt.subplots(2,1,figsize=(12,7.4),sharex=True)
for r,c,n in ((r4,C['a'],'Rev 4'),(r5,C['b'],'Rev 5')):
    f=np.array(r['frf']['f']); ax[0].semilogy(f,r['frf']['gyro_dps'],color=c,lw=1.8,label=n); ax[1].semilogy(f,r['frf']['cam_g'],color=c,lw=1.8,label=n)
for a in ax:
    a.axvspan(*f25,color=C['r'],alpha=.13); a.axvspan(f65*.94,f65*1.06,color=C['g'],alpha=.18); a.axvspan(3*f25[0],3*f25[1],color=C['r'],alpha=.06); a.axvspan(2*f65*.94,2*f65*1.06,color=C['g'],alpha=.10); a.grid(alpha=.25,which='both')
y=ax[0].get_ylim()[1]
for xx,t,c in ((np.mean(f25),'2512 hover\n1/rev',C['r']),(f65,'65MMS\n1/rev',C['g']),(3*np.mean(f25),'2512 blade pass',C['r']),(2*f65,'65MMS\nblade pass',C['g'])): ax[0].text(xx,y*1.1,t,ha='center',va='bottom',color=c,fontsize=9)
ax[0].axvline(80,color='k',ls='--',lw=1); ax[0].text(84,ax[0].get_ylim()[0]*1.15,'gyro low-pass 80 Hz',fontsize=9)
ax[0].set_ylabel('gyro rate at the FC (deg/s, RSS)'); ax[1].set_ylabel('acceleration at the camera (g, RSS)'); ax[1].set_xlabel('imbalance frequency = motor rev/s (Hz)'); ax[0].legend(loc='lower right'); ax[1].set_xlim(40,1600)
fig.suptitle('Response to G6.3 prop imbalance on all four motors, 2 % damping',y=.99); fig.tight_layout(); fig.savefig(DOC+'/analysis_vibration.png',dpi=170); plt.close(fig)
fig,ax=plt.subplots(2,2,figsize=(12,11.2))
for i,t in enumerate(('rev4','rev5')):
    z=np.load(f'{H}/fea_{t}.npz'); X,Tt=z['X'],z['T'][:,:4]
    F=np.concatenate([Tt[:,[0,1,2]],Tt[:,[0,1,3]],Tt[:,[0,2,3]],Tt[:,[1,2,3]]]); s=np.sort(F,1); _,ix,cn=np.unique(s,axis=0,return_index=True,return_counts=True); B=F[ix[cn==1]]
    for j,(q,ti) in enumerate((('vb','Wall bump, 20 g'),('vc','Corner drop, 20 g'))):
        vm=z[q]; a=ax[j,i]; zc=X[B][:,:,2].mean(1); o=np.argsort(zc); BB=B[o]; val=vm[BB].max(1)
        from matplotlib.collections import PolyCollection
        pc=PolyCollection(X[BB][:,:,:2],array=np.clip(val,0,35),cmap='turbo',edgecolors='none',antialiaseds=False); pc.set_clim(0,35); a.add_collection(pc); a.set_xlim(-88,88); a.set_ylim(-88,88); a.set_aspect('equal')
        rr=(r4 if i==0 else r5)['cases']['wall_bump_20g' if j==0 else 'corner_drop_20g']; a.plot(*rr['at'][:2],'o',mfc='none',mec='k',ms=12,mew=2)
        a.set_title(f"{'Rev 4' if i==0 else 'Rev 5'}: {ti}, peak {rr['vm_max']:.1f} MPa, SF {rr['sf']:.2f}"); a.set_xlabel('x (mm)'); a.set_ylabel('y (mm)')
        if j==0: a.annotate('',xy=(66 if i==0 else 66,45.25),xytext=(88,45.25),arrowprops=dict(arrowstyle='-|>',color='k',lw=2.5))
fig.subplots_adjust(right=.9,hspace=.22); cb=fig.colorbar(pc,cax=fig.add_axes([.925,.2,.018,.6])); cb.set_label('von Mises (MPa), 35 MPa = PLA tensile strength along layers')
fig.savefig(DOC+'/analysis_stress.png',dpi=150,bbox_inches='tight'); plt.close(fig)
