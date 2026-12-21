"""TrayBot B | Rebuild a dated engineering baseline, not a MuJoCo run.
Usage: python check_design.py [--height-mm 780] [--mode fixed_mass|linear_density]
       python check_design.py --all --out run/review
"""
import argparse,csv,json,math,tempfile
from pathlib import Path
import numpy as np
from scipy.linalg import solve_discrete_are
from scipy.signal import cont2discrete
from geometry import HOME,read,need,assemble,sweep,hardware

def composite(B,group):
    bodies=[b for b in B.values() if b[0]==group]
    mass=sum(b[1] for b in bodies)
    first=sum(m*x for _,m,x,_ in bodies)/mass
    diag=np.zeros(3);products=np.zeros((3,3))
    for _,m,x,d in bodies:
        q=(x-first)*.001
        diag+=m*((d@d-d*d)/12e6+q@q-q*q)
        products+=m*np.outer(q,q)
    need(np.max(abs(first[:2]))<1e-6 and np.max(abs(np.triu(products,1)))<1e-8,'unsymmetric BOM: use full inertia')
    return dict(kg=mass,z_O_m=first[2]*.001,I_C_kgm2=diag.tolist())

def lqr(c,M,ml,J,wi):
    r=c['wheel_radius']; jr=c['reflected_inertia_per_wheel']
    D=np.array([[M+2*(wi+jr)/r**2,ml-2*jr/r],[ml-2*jr/r,J+2*jr]])
    A=np.zeros((4,4)); A[0,2]=A[1,3]=1
    A[2:,1]=np.linalg.solve(D,[0,ml*c['g']]); U=np.zeros((4,1))
    U[2:,0]=np.linalg.solve(D,[1/r,-1])
    dt=1/c['rates_hz']['balance']
    A1,B1,_,_,_=cont2discrete((A,U,np.eye(4),np.zeros((4,1))),dt)
    Q=np.diag([10.,300.,8.,8.]); R=np.array([[.25]])
    P=solve_discrete_are(A1,B1,Q,R)
    K=np.linalg.solve(R+B1.T@P@B1,B1.T@P@A1)
    radius=max(abs(np.linalg.eigvals(A1-B1@K)))
    need(radius<1,'LQR closed loop unstable')
    samples=[]
    limit=2*c['wheel_motor']['continuous']
    for deg in [-5,-3,3,5]:
        x=np.array([0.,math.radians(deg),0.,0.])
        peak=raw=travel=seconds=last_theta=last_speed=max_rpm=0
        for j in range(round(10/dt)):
            rpm=abs(x[2]/r-x[3])*30/math.pi
            max_rpm=max(max_rpm,rpm)
            need(rpm<=c['wheel_motor']['knee_rpm'],'recovery outside constant torque range')
            req=-(K@x).item();u=min(limit,max(-limit,req))
            raw=max(raw,abs(req)/2); peak=max(peak,abs(u)/2)
            travel=max(travel,abs(x[0]));seconds+=dt*(abs(req)>limit)
            if j*dt>=8:
                last_theta=max(last_theta,abs(math.degrees(x[1])))
                last_speed=max(last_speed,abs(x[2]))
            x=A1@x+B1[:,0]*u
        need(last_theta<.5 and last_speed<.05,'planar test failed')
        samples.append(dict(initial_deg=deg,raw_Nm=raw,peak_Nm=peak,travel_m=travel,
            max_rpm=max_rpm,clipped_s=seconds,last2_max_deg=last_theta,last2_max_speed=last_speed))
    return dict(K=K[0].tolist(),spectral_radius=radius,unstable_pole_s=max(np.linalg.eigvals(A).real),runs=samples)

def motors(c,groups,M,o,wi):
    g=c['g']; r=c['wheel_radius'];t=c['tray']; s=c['sizing_only'];m=c['motion']
    wheel=c['wheel_motor']; axis=c['tray_motor_each']
    def avail(motor,rpm):
        frac=(motor['no_load_rpm']-rpm)/(motor['no_load_rpm']-motor['knee_rpm'])
        return motor['continuous']*max(0,min(1,frac))
    wheels={}
    for case in ('nominal','stress'):
        v=m['v_'+case]; a=m['a_'+case]
        rpm=v/r*30/math.pi
        torque=.5*M*(a+s['rolling_coefficient']*g)*r+(wi+c['reflected_inertia_per_wheel'])*a/r
        wheels[case]=dict(rpm=rpm,torque_Nm=torque,W=torque*v/r,
                          capacity_Nm=avail(wheel,rpm),factor=avail(wheel,rpm)/torque)
    wheels['traction_Nm']=.5*M*g*r*c['sliding_mu']['wheel_floor']
    # Bound gravity, translation, Euler and gyroscopic moments at O for the two moving groups.
    wb,ab,w,alpha=[s[k] for k in ('body_speed_norm','body_alpha_norm','axis_speed','axis_acceleration')]
    aO=s['axle_accel_norm']+(o/1000-r)*(ab+wb**2)
    q=math.radians(t['soft_deg']); lean=math.radians(s['body_tilt_deg'])
    def block(key,rate,acc,tilt):
        b=groups[key]; z=b['z_O_m']; mass=b['kg']
        io=np.array(b['I_C_kgm2'])+mass*z*z*np.array([1.,1.,0.])
        t1=mass*abs(z)*(g*math.sin(min(tilt,math.pi/2))+aO)
        t2=max(io)*acc
        t3=.5*(max(io)-min(io))*rate**2
        return dict(I_O=io.tolist(),incl_and_trans=t1,euler=t2,gyro=t3,total=t1+t2+t3)
    p=block('P',wb+w,ab+alpha+wb*w,lean+q)
    tr=block('T',wb+math.sqrt(2)*w,ab+math.sqrt(2)*(alpha+wb*w)+w*w,
             lean+math.acos(math.cos(q)**2))
    ball=s['ball_force_cap']*math.hypot(math.sqrt(2)*(t['clear']/2-c['ball_radius']),t['pitch_to_surface_mm']*.001)
    extra=s['joint_drag_allowance']+axis['armature']*alpha
    pitch=tr['total']+p['total']+ball+extra; roll=tr['total']+ball+extra
    rpm=w*30/math.pi; cap=avail(axis,rpm)
    return dict(wheel=wheels,gimbal=dict(aO=aO,P=p,T=tr,ball=ball,extra=extra,
        M1_Nm=pitch,M2_Nm=roll,M1_factor=cap/pitch,M2_factor=cap/roll,
        capacity_Nm=cap,rpm=rpm,M1_W=w*pitch,M2_W=w*roll))

def ir_test(c):
    x=c['ir'];d=x['pitch'];r=c['ball_radius'];h=x['beam_z_above_deck']
    need(0<h<2*r and abs(x['count_per_axis']*d-c['tray']['clear'])<1.e-8,'IR grid')
    a=x['first']+d*np.arange(x['count_per_axis'])
    radius=math.sqrt(r*r-(r-h)**2)
    xx=np.linspace(-.15,.15,30001)
    mask=np.abs(xx[:,None]-a)<=radius+1e-12
    need(mask.any(1).all(),'missing beam')
    est=(a[mask.argmax(1)]+a[-1-mask[:,::-1].argmax(1)])*.5
    need(abs(est-xx).max()<=d/2+1e-10,'IR error')
    return dict(shadow_mm=2000*radius,sampled_max_mm=float(abs(est-xx).max()*1000),bound_mm=500*d)

def evaluate(c,h,mode,cache=None):
    B,o,L,faces=assemble(c,h,mode)
    groups={k:composite(B,k) for k in 'FPT'}
    r=c['wheel_radius']; wi=.5*c['wheel_mass']*r**2; mball=c['ball_mass']; rb=c['ball_radius']
    M=mball+2*c['wheel_mass']; ml=mball*(h/1000+rb-r); J=.4*mball*rb*rb+ml*ml/mball
    for part in groups.values():
        rel=o*.001+part['z_O_m']-r
        M+=part['kg'];ml+=part['kg']*rel;J+=part['I_C_kgm2'][1]+part['kg']*rel**2
    rows=sweep(c,B,faces,cache)
    grid=min(rows,key=lambda x:x['grid_mm']);bound=min(rows,key=lambda x:x['between_grid_bound_mm'])
    need(bound['between_grid_bound_mm']>=c['sweep']['min_clearance_mm'],f'gap below minimum: {bound}')
    l=lqr(c,M,ml,J,wi)
    motor=motors(c,groups,M,o,wi)
    a=motor['gimbal']; w=motor['wheel']
    factor=min(a['M1_factor'],a['M2_factor'],w['nominal']['factor'],w['stress']['factor'])
    w['recovery_factor']=c['wheel_motor']['continuous']/max(z['raw_Nm'] for z in l['runs'])
    factor=min(factor,w['recovery_factor'])
    need(factor>=c['sizing_only']['reserve'],'insufficient continuous torque reserve')
    params=dict(mode=mode,H_mm=h,O_z_mm=o,mast_mm=L,mast_kg=B['mast'][1],
        loaded_kg=M,cg_z_mm=1000*(r+ml/M),ml=ml,J=J,groups=groups,
        cylinder_y_I=wi,sphere_I=.4*mball*rb**2,
        clearance=dict(pairs=len(rows),grid_worst=grid,continuous_bound=bound),
        motor=motor,lqr=l,ir=ir_test(c))
    params['assembly_zero']={
        'frame':'[X,Y,Z] in m relative to O, at neutral. All box sizes are full extents. W is a cylinder, box for clearance only.',
        'O_world_m':[0,0,o/1000],
        'ball_center_world_m':[0,0,h/1000+rb],
        'geometry':{n:dict(group=b[0],kg=b[1],center_O_m=(b[2]/1000).tolist(),
                          size_xyz_m=(b[3]/1000).tolist()) for n,b in B.items()}}
    return params,rows

def flat(x):
    w=x['motor']['wheel'];g=x['motor']['gimbal'];l=x['lqr'];s=l['runs'][-1]
    row={k:x[k] for k in ['H_mm','mode','O_z_mm','mast_mm','mast_kg','loaded_kg','cg_z_mm','ml','J']}
    return dict(row,pole=l['unstable_pole_s'],wheel_nom=w['nominal']['torque_Nm'],
        wheel_stress=w['stress']['torque_Nm'],traction=w['traction_Nm'],aO=g['aO'],
        M1=g['M1_Nm'],M2=g['M2_Nm'],M1_factor=g['M1_factor'],M2_factor=g['M2_factor'],
        grid_mm=x['clearance']['grid_worst']['grid_mm'],bound_mm=x['clearance']['continuous_bound']['between_grid_bound_mm'],
        raw5=s['raw_Nm'],peak5=s['peak_Nm'],travel5=s['travel_m'],sat5=s['clipped_s'],
        **{f'K{i}':k for i,k in enumerate(l['K'])})

def csvfile(path,rows):
    with path.open('w',newline='',encoding='utf-8') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)

def main():
    par=argparse.ArgumentParser(description=__doc__)
    par.add_argument('--config',type=Path,help='use an explicit input configuration')
    par.add_argument('--hardware',help='mechanical variant from hardware.json')
    par.add_argument('--wheel-nm',type=int,choices=[6,7,8],help='continuous rating per D250 wheel')
    par.add_argument('--height-mm',type=float)
    par.add_argument('--mode',choices=['fixed_mass','linear_density'])
    par.add_argument('--all',action='store_true')
    par.add_argument('--out',type=Path)
    args=par.parse_args(); c=json.loads((args.config or HOME/'traybot.json').read_text(encoding='utf-8'))
    name=args.hardware or ('base' if args.config else 'd250')
    c=hardware(c,name,args.wheel_nm)
    if args.all and (args.height_mm is not None or args.mode):par.error('--all conflicts with single run')
    cases=([(h,m) for m in ('fixed_mass','linear_density') for h in c['compare_mm']] if args.all else
        [(args.height_mm if args.height_mm is not None else c['tray_height_mm'],args.mode or c['mast_mass_mode'])])
    if args.out is None:
        (HOME/'run').mkdir(exist_ok=True)
        out=Path(tempfile.mkdtemp(prefix='design-',dir=HOME/'run'))
    else:
        out=args.out.resolve()
        if out.is_relative_to((HOME/'results').resolve()) or out.exists():
            par.error("输出目录必须是新目录，不能写入 results/")
        out.mkdir(parents=True)
    print(f"output={out}")
    cache={};table=[];all_results=[]
    for h,mode in cases:
        x,rows=evaluate(c,h,mode,cache); one=flat(x);table.append(one);all_results.append(x)
        csvfile(out/f'pairs_{h:g}_{mode}.csv',rows)
        print(f"{mode:14s} H={h:g} O={x['O_z_mm']:g} mast={x['mast_mm']:g} CG={x['cg_z_mm']:.1f} mm  M={x['loaded_kg']:.3f} kg  Nm: wheel {one['wheel_stress']:.3f}, P {one['M1']:.3f}, R {one['M2']:.3f}  gap>={one['bound_mm']:.3f} mm")
    csvfile(out/'summary.csv',table)
    (out/'detail.json').write_text(json.dumps(all_results,indent=2,ensure_ascii=False,allow_nan=False)+'\n',encoding='utf-8')
    print('PASS: box envelopes, specified torque budgets, ideal IR grid and planar checks only.')
if __name__=='__main__': main()
