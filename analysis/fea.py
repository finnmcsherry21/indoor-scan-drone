"""Small tet10 linear FEA toolkit: gmsh mesh -> vectorised assembly -> Pardiso. Units: N, mm, tonne, s (MPa)."""
import numpy as np, scipy.sparse as sp, scipy.sparse.linalg as sla, gmsh, time
import pypardiso

def mesh_step(path, size, minsize=None, order=2):
    gmsh.initialize(); gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.occ.importShapes(path); gmsh.model.occ.synchronize()
    for k, v in {"Mesh.MeshSizeMax": size, "Mesh.MeshSizeMin": minsize or size*0.35, "Mesh.MeshSizeFromCurvature": 10,
                 "Mesh.Algorithm3D": 10, "Mesh.ElementOrder": 1, "Mesh.Optimize": 1, "General.NumThreads": 8}.items():
        gmsh.option.setNumber(k, v)
    gmsh.model.mesh.generate(3)
    if order == 2:
        gmsh.option.setNumber("Mesh.SecondOrderLinear", 1); gmsh.model.mesh.setOrder(2)
    tags, xyz, _ = gmsh.model.mesh.getNodes()
    idx = np.zeros(int(tags.max())+1, int); idx[tags.astype(int)] = np.arange(len(tags))
    et = 11 if order == 2 else 4
    el, en = gmsh.model.mesh.getElementsByType(et)
    q = np.array(gmsh.model.mesh.getElementQualities(el, "minSICN"))
    T = idx[en.astype(int)].reshape(-1, 10 if order == 2 else 4)
    X = xyz.reshape(-1, 3); gmsh.finalize()
    used = np.unique(T); m = -np.ones(len(X), int); m[used] = np.arange(len(used))
    return X[used], m[T], q

_a, _b = 0.5854101966249685, 0.1381966011250105
GP4 = np.array([[_a,_b,_b,_b],[_b,_a,_b,_b],[_b,_b,_a,_b],[_b,_b,_b,_a]]); W4 = np.full(4, .25)
# degree-5 style rule for the mass matrix (Keast 11 has a negative weight; use 5th order 15-pt would be overkill) -> 4-pt row-sum HRZ lumping
def shape(L):
    l1,l2,l3,l4 = L
    N = np.array([l1*(2*l1-1),l2*(2*l2-1),l3*(2*l3-1),l4*(2*l4-1),4*l1*l2,4*l2*l3,4*l1*l3,4*l1*l4,4*l3*l4,4*l2*l4])   # gmsh tet10 ordering
    d = np.zeros((10,4))
    for i,l in enumerate(L): d[i,i] = 4*l-1
    for k,(i,j) in enumerate([(0,1),(1,2),(0,2),(0,3),(2,3),(1,3)]): d[4+k,i] = 4*L[j]; d[4+k,j] = 4*L[i]
    return N, d

class Model:
    def __init__(s, X, T, E, nu, rho):
        s.X, s.T = X, T; n = len(X); s.n = n
        s.E, s.nu, s.rho = E, nu, rho
        c = E/((1+nu)*(1-2*nu)); D = np.zeros((6,6)); D[:3,:3] = c*nu; D[[0,1,2],[0,1,2]] = c*(1-nu); D[[3,4,5],[3,4,5]] = E/(2*(1+nu)); s.D = D
        P = X[T[:,:4]]; J = np.concatenate([np.ones((len(T),1,4)), P.transpose(0,2,1)], 1); iJ = np.linalg.inv(J)   # dL/dx
        s.dL = iJ[:,:,1:]; s.V = np.abs(np.linalg.det(J))/6
        Ke = np.zeros((len(T),30,30)); s.Bs = []
        for L,w in zip(GP4,W4):
            N,d = shape(L); B = s.Bmat(d); s.Bs.append(None)
            Ke += np.einsum('eki,kl,elj,e->eij', B, D, B, s.V*w, optimize=True)
        dof = (T[:,:,None]*3+np.arange(3)).reshape(len(T),30)
        s.K = sp.coo_matrix((Ke.ravel(), (np.repeat(dof,30,1).ravel(), np.tile(dof,(1,30)).ravel())), shape=(3*n,3*n)).tocsr(); del Ke
        # consistent tet10 mass (closed form via 4-pt is inexact; use exact integration table)
        import itertools, math
        Me = np.zeros((10,10))
        # exact monomial integration on barycentric coords: int L^a = 6V * prod(a!)/(sum+3)!
        def polys():
            out=[]
            for i in range(4): e=[0]*4; e[i]=2; f=[0]*4; f[i]=1; out.append([(2,tuple(e)),(-1,tuple(f))])
            for i,j in [(0,1),(1,2),(0,2),(0,3),(2,3),(1,3)]: e=[0]*4; e[i]=e[j]=1; out.append([(4,tuple(e))])
            return out
        PL = polys()
        for i in range(10):
            for j in range(10):
                t=0
                for ca,ea in PL[i]:
                    for cb,eb in PL[j]:
                        e=[p+q for p,q in zip(ea,eb)]; t+=ca*cb*6*np.prod([math.factorial(k) for k in e])/math.factorial(sum(e)+3)
                Me[i,j]=t
        r = np.repeat(T,10,1).ravel(); cidx = np.tile(T,(1,10)).ravel(); mv = (s.V[:,None,None]*Me*rho).ravel()
        m1 = sp.coo_matrix((mv,(r,cidx)),shape=(n,n)).tocsr(); s.M = sp.kron(m1, sp.eye(3), format='csr')
        s.mass = s.V.sum()*rho
    def Bmat(s, d):
        g = np.einsum('na,eac->enc', d, s.dL); ne = len(s.T); B = np.zeros((ne,6,30))
        for k in range(10):
            x,y,z = g[:,k,0],g[:,k,1],g[:,k,2]; c = 3*k
            B[:,0,c]=x; B[:,1,c+1]=y; B[:,2,c+2]=z; B[:,3,c]=y; B[:,3,c+1]=x; B[:,4,c+1]=z; B[:,4,c+2]=y; B[:,5,c]=z; B[:,5,c+2]=x
        return B
    def rigid_mass(s, nodes, m, cg, I=(0,0,0), k=None):
        """Point mass on a rigid patch: penalty tie of a 6-dof master (RBE2-like, penalty). Returns master index."""
        if not hasattr(s,'masters'): s.masters=[]
        s.masters.append(dict(nodes=np.asarray(nodes), m=m, cg=np.asarray(cg,float), I=np.asarray(I,float), k=k)); return len(s.masters)-1
    def build(s):
        N0 = 3*s.n; ms = getattr(s,'masters',[]); N = N0+6*len(ms)
        K = sp.block_diag([s.K, sp.csr_matrix((6*len(ms),)*2)], format='csr') if ms else s.K
        M = sp.block_diag([s.M, sp.csr_matrix((6*len(ms),)*2)], format='csr') if ms else s.M
        R,C,VV,mr,mv=[],[],[],[],[]
        for i,a in enumerate(ms):
            pen = a['k'] or 1e6; b = N0+6*i
            for nd in a['nodes']:
                r = s.X[nd]-a['cg']; S = np.array([[0,r[2],-r[1]],[-r[2],0,r[0]],[r[1],-r[0],0]])   # u = U + theta x r
                A = np.hstack([-np.eye(3), np.eye(3), S]); k = pen*A.T@A
                d = np.r_[3*nd:3*nd+3, b:b+6]; R+=list(np.repeat(d,9)); C+=list(np.tile(d,9)); VV+=list(k.ravel())
            mr+=list(range(b,b+6)); mv+=[a['m']]*3+list(np.maximum(a['I'],1e-12))
        if ms:
            K = K+sp.coo_matrix((VV,(R,C)),shape=(N,N)).tocsr(); M = M+sp.coo_matrix((mv,(mr,mr)),shape=(N,N)).tocsr()
        s.KK, s.MM, s.N, s.N0 = K.tocsr(), M.tocsr(), N, N0
    def modes(s, nev=20, shift=-1e5, fixed=None):
        K,M = s.KK, s.MM; free=np.ones(s.N,bool)
        if fixed is not None: free[fixed]=False
        f=np.where(free)[0]; K=K[f][:,f]; M=M[f][:,f]
        A=(K-shift*M).tocsr(); ps=pypardiso.PyPardisoSolver(); ps.factorize(A)
        op=sla.LinearOperator(A.shape, matvec=lambda b: ps.solve(A,b))
        w,v=sla.eigsh(K,nev,M,sigma=shift,OPinv=op,which='LM'); o=np.argsort(w); V=np.zeros((s.N,nev)); V[f]=v[:,o]
        ps.free_memory(everything=True); return np.sqrt(np.maximum(w[o],0))/2/np.pi, V
    def solve(s, F, fixed=None, inertia_relief=False):
        """Static solve. With inertia_relief the unbalanced load is equilibrated by rigid-body acceleration, 6 dof pinned by a weak shift."""
        K,M=s.KK,s.MM; F=F.copy(); acc=None
        if inertia_relief:
            R=np.zeros((s.N,6)); Xa=np.vstack([s.X]+[np.zeros((0,3))]); 
            for k in range(3): R[k:s.N0:3,k]=1
            x,y,z=s.X.T; R[1:s.N0:3,3]=-z; R[2:s.N0:3,3]=y; R[0:s.N0:3,4]=z; R[2:s.N0:3,4]=-x; R[0:s.N0:3,5]=-y; R[1:s.N0:3,5]=x
            for i,a in enumerate(getattr(s,'masters',[])):
                b=s.N0+6*i; c=a['cg']; R[b:b+3,:3]=np.eye(3); R[b:b+3,3:]=np.array([[0,c[2],-c[1]],[-c[2],0,c[0]],[c[1],-c[0],0]]); R[b+3:b+6,3:]=np.eye(3)
            MR=M@R; acc=np.linalg.solve(R.T@MR, R.T@F); F=F-MR@acc
            # pin three nodes statically determinately; reactions are ~0 because the load is self balanced
            i0=0; i1=np.argmax(np.linalg.norm(s.X-s.X[0],axis=1)); d=s.X[i1]-s.X[i0]; i2=np.argmax(np.linalg.norm(np.cross(s.X-s.X[i0],d),axis=1))
            ax=np.argmin(np.abs(d)); fix=[3*i0,3*i0+1,3*i0+2]; o=[a for a in range(3) if a!=np.argmax(np.abs(d))]; fix+=[3*i1+o[0],3*i1+o[1]]
            nrm=np.cross(s.X[i2]-s.X[i0],d); fix+=[3*i2+int(np.argmax(np.abs(nrm)))]; fixed=np.array(fix)
        free=np.ones(s.N,bool); free[fixed]=False; f=np.where(free)[0]; A=K[f][:,f].tocsr()
        ps=pypardiso.PyPardisoSolver(); u=np.zeros(s.N); u[f]=ps.solve(A,F[f]); ps.free_memory(everything=True)
        r=K@u-F; return u, acc, dict(residual=float(np.linalg.norm(r[f])/np.linalg.norm(F)), reaction=float(np.abs(r[fixed]).max()))
    def stress(s, u):
        """Element-centroid and averaged nodal von Mises (extrapolation-free: 4 Gauss points averaged per element, volume-weighted at nodes)."""
        U=u[:3*s.n].reshape(-1,3)[s.T].reshape(len(s.T),30); S=np.zeros((len(s.T),4,6))
        for g,L in enumerate(GP4): S[:,g]=np.einsum('kl,eli,ei->ek', s.D, s.Bmat(shape(L)[1]), U, optimize=True)
        vm=lambda S: np.sqrt(.5*((S[...,0]-S[...,1])**2+(S[...,1]-S[...,2])**2+(S[...,2]-S[...,0])**2)+3*(S[...,3]**2+S[...,4]**2+S[...,5]**2))
        e=vm(S); nd=np.zeros((s.n,6)); w=np.zeros(s.n); 
        C=np.einsum('vg,egk->evk',np.linalg.inv(GP4),S)      # Gauss -> corner extrapolation (exact for a linear stress field)
        CN=np.concatenate([C]+[(C[:,i]+C[:,j])[:,None]/2 for i,j in [(0,1),(1,2),(0,2),(0,3),(2,3),(1,3)]],1)
        for k in range(10): np.add.at(nd,s.T[:,k],CN[:,k]*s.V[:,None]); np.add.at(w,s.T[:,k],s.V)
        return e.max(1), vm(nd/w[:,None]), nd/w[:,None], S
