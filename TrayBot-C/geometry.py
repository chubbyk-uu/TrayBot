"""TB01-B shared geometry. All box coordinates in mm relative to O. No MuJoCo required."""
from pathlib import Path
import json, math
import numpy as np
HOME=Path(__file__).resolve().parent
def read(name):
    return json.loads((HOME/name).read_text(encoding='utf-8'))
def need(ok,text):
    if not ok: raise ValueError(text)

def hardware(c,name,wheel_nm=None):
    if name=='base':
        need(wheel_nm is None,'--wheel-nm requires D250')
        return c
    spec=read('hardware.json')[name]
    allowed={'drive_pack','axle_case','wheel_radius','wheel_mass','track',
             'reflected_inertia_per_wheel','wheel_motor'}
    need(bool(spec) and set(spec)<=allowed and 'hardware' not in c,'invalid hardware profile')
    if wheel_nm is not None:
        need(name=='d250' and wheel_nm in (6,7,8),'use 6, 7 or 8 Nm for D250')
        spec['wheel_motor'].update(continuous=wheel_nm,peak=wheel_nm)
    return {**c,**spec,'hardware':name}

def assemble(c,h,mode):
    need(c['range_mm'][0]<=h<=c['range_mm'][1] and 630<=h<=1030,'H must be 630..1030 mm')
    need(mode in ['fixed_mass','linear_density'],'Unknown mass mode')
    data=read('boxes_mm.json')
    B={n:(group,m,np.array(x,float),np.array(size,float)) for n,group,m,x,size in data['boxes']}
    need(len(B)==len(data['boxes']) and all(x.shape==size.shape==(3,) for _,_,x,size in B.values()),
         'expected unique boxes and three coordinates per vector')
    t=c['tray']; d=t['pitch_to_surface_mm']; o=h-d
    near=lambda x,y:abs(x-y)<1e-7
    deck=B['deck']; bridge=B['bridge']
    outer,clear,height=(1000*t[k] for k in ('outer','clear','rim_height'))
    thickness=(outer-clear)/2
    need(deck[0]=='T' and near(deck[2][2]+deck[3][2]/2,d)
         and all(near(v,outer) for v in deck[3][:2])
         and near(deck[3][2],1000*t['deck_thickness']),'tray.json and boxes disagree')
    for name,axis,sign in [('left',1,1),('right',1,-1),('fore',0,1),('aft',0,-1)]:
        group,_,pos,size=B['edge_'+name]
        need(group=='T' and near(size[2],height) and near(pos[2],d+height/2)
             and near(pos[1-axis],0) and near(size[axis],thickness)
             and near(size[1-axis],clear if axis else outer)
             and near(2*sign*pos[axis]-thickness,clear),'rim dimensions mismatch')
    pack=c['drive_pack']; ds=np.array(pack['size_mm'],float)
    bottom=pack['bottom_mm']; top=bottom+ds[2]
    mast_top=o+bridge[2][2]-bridge[3][2]/2
    L=mast_top-top
    need(L>0 and 0<t['soft_deg']<t['hard_deg']<45,'invalid mast or limits')
    for axis in ('pitch', 'roll'):
        limit = t.get(axis + '_target_deg', t['soft_deg'])
        need(t['soft_deg'] <= limit < t['hard_deg'], 'invalid joint target limit')
    mast=c['column_reference']; m=mast['kg']*(1 if mode=='fixed_mass' else L/mast['length_mm'])
    B['mast']=('F',m,np.array([0.,0.,top+L*.5-o]),np.array([*mast['section_mm'],L]))
    B['drive_pack']=('F',pack['mass'],np.array([0.,0.,bottom+ds[2]*.5-o]),ds)
    r=c['wheel_radius']*1000;w=1000*c['wheel_width'];track=1000*c['track']
    need((track-w-ds[1])/2>=3 and bottom>=30,'wheel-to-drive gap or ground clearance')
    if 'axle_case' in c:
        axle=c['axle_case']; dims=np.array(axle['size_mm'],float)
        need(np.all(dims>0) and dims[0]<=ds[0] and (track-w-dims[1])/2>=3 and
             bottom-dims[2]>=30 and axle['mass']>0,'axle case clearance')
        B['axle_case']=('F',axle['mass'],np.array([0.,0.,bottom-dims[2]*.5-o]),dims)
    seat=B.get('axle_case',B['drive_pack'])
    need(seat[3][2]/2-abs(r-o-seat[2][2])>=18-1e-6 and seat[3][0]>=36,
         'axle outside bearing housing')
    wheel_ceiling=8 if c.get('hardware')=='d250' else 6 if c.get('hardware','base')!='base' else 4
    for part,ceiling in [('wheel_motor',wheel_ceiling),('tray_motor_each',4)]:
        a=c[part]
        need(0<a['continuous']<=min(ceiling,a['peak']) and 0<a['knee_rpm']<a['no_load_rpm'],
             'invalid continuous motor curve')
    for k,sign in [('wheel_L',1),('wheel_R',-1)]:
        B[k]=('W',c['wheel_mass'],np.array([0.,sign*track/2,r-o]),np.array([2*r,w,2*r]))
    return B,o,L,data['mating_faces_only']

def rotate(axis,theta):
    cc=np.cos(theta);ss=np.sin(theta)
    A=np.zeros((len(theta),3,3)); i,j=(axis+1)%3,(axis+2)%3
    A[:,axis,axis]=1; A[:,i,i]=A[:,j,j]=cc
    A[:,i,j]=-ss; A[:,j,i]=ss
    return A

def arrays(c):
    a=c['tray']['hard_deg'];step=c['sweep']['step_deg']
    need(step>=0.25 and step<=2,'use a 0.25..2 degree increment')
    n=math.ceil(a/step); v=np.linspace(-a,a,2*n+1)
    z=np.zeros_like(v)
    p,r=[x.flatten() for x in np.meshgrid(v,v,indexing='ij')]
    ry=lambda t:rotate(1,np.deg2rad(t))
    rx=lambda t:rotate(0,np.deg2rad(t))
    return {('F','P'):(ry(v),v,z),('P','T'):(rx(v),z,v),
            ('F','T'):(ry(p)@rx(r),p,r)},np.deg2rad(a/n)

def gap(A,B,rotations):
    """Largest separating interval on the 3+3+9 unit SAT axes, one per pose.
    A fixed and axis-aligned in relative space. Positive is a clearance lower bound.
    """
    _,_,ca,da=A; _,_,cb,db=B
    ha,hb=da*.5,db*.5
    T=(rotations@cb)-ca
    C=np.abs(rotations)
    axes=np.abs(T)-ha-C@hb
    other=np.abs(np.einsum('nij,ni->nj',rotations,T))-hb-np.einsum('nij,i->nj',C,ha)
    best=np.maximum(axes.max(1),other.max(1))
    for i in range(3):
        u,v=(i+1)%3,(i+2)%3
        for j in range(3):
            k,l=(j+1)%3,(j+2)%3
            mag=np.hypot(rotations[:,u,j],rotations[:,v,j])
            raw=(np.abs(T[:,v]*rotations[:,u,j]-T[:,u]*rotations[:,v,j])
                 -ha[u]*C[:,v,j]-ha[v]*C[:,u,j]-hb[k]*C[:,i,l]-hb[l]*C[:,i,k])
            best=np.maximum(best,np.divide(raw,mag,out=np.full_like(mag,-np.inf),where=mag>1e-8))
    return best

def sweep(c,B,faces,cache=None):
    poses,step=arrays(c)
    rows=[]
    for pair,(R,pa,ra) in poses.items():
        def items(g):
            return [(n,b) for n,b in B.items() if ('F' if b[0]=='W' else b[0])==g]
        for n,a in items(pair[0]):
            for m,b in items(pair[1]):
                if [n,m] in faces:
                    # Each coaxial stub meets the bearing support on its outer end face.
                    k=1 if pair==('F','P') else 0
                    need(abs(abs(a[2][k]-b[2][k])-(a[3][k]+b[3][k])/2)<1e-8
                         and np.linalg.norm(np.delete(b[2],k))<1e-9, 'bad joint seat')
                    continue
                key=(n,m,tuple(a[2]),tuple(a[3]),tuple(b[2]),tuple(b[3]),len(pa),max(pa),max(ra))
                if cache is not None and key in cache:
                    rows.append(cache[key]);continue
                distances=gap(a,b,R)
                i=distances.argmin()
                # Nearest grid angle differs by <= step/2 for each active joint.
                # Rotating either body relative to the other bounds the loss by rho * total angle.
                def radius(v): return np.linalg.norm(abs(v[2])+v[3]*.5)
                bound=step*(1 if pair==('F','T') else .5)*min(radius(a),radius(b))
                row=dict(a=n,b=m,p_deg=float(pa[i]),r_deg=float(ra[i]),grid_mm=float(distances[i]),
                         between_grid_bound_mm=float(distances[i]-bound))
                rows.append(row)
                if cache is not None:cache[key]=row
    return rows
