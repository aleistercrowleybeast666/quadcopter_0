"""Two airframes for the Nano V1 R1 flight-test board. Run via Build.ps1."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path.cwd()))
import board as b
from board import App, Part, Mesh, MeshPart, Z, V, EPS, BUILD, ROOT, BOTTOM, TOP
from board import box, roundbox, capsule, ring, fuse, subtract, drill, check, size
import math
import json
import os

# X diagonal, propeller diameter, pitch directions of the four display props.
PROFILES = {'X82': (82.,45.), 'X72': (72.,31.)}
ANGLE = (135,45,-45,-135)  # M1 front left to M4 back left
MOTOR = 7.0
BORE = 7.12               # trial fit with a thin liner. Verify with coupon.
SHELL = 9.4
SLEEVE_TOP = 10.2
PROP_BASE = 16.8
PROP_HEIGHT = 4.0
RIM_BASE = 16.5
RIM_WALL = .85
RIM_HEIGHT = 4.4
RADIAL_GAP = 2.0
LAND_Z = -23.
SKID_TOP = BOTTOM
TAB = 1.5
SLED_Z = SKID_TOP - TAB
BAT_SIZE = (20.,33.,8.)
BAT_Z = -17.6
FLOW_SIZE = (25.,10.,4.5)
FLOW_Y = 28.
FLOW_Z = SLED_Z - .6 - FLOW_SIZE[2]
CAM_W, CAM_H = 14., 13.8
CAM_Y = 5.25
CAM_Z = 7.3
STOCK = 1.24
HUB = 3.2

def rotated(shape, angle):
    r=shape.copy()
    r.rotate(V(),Z,angle)
    return r

def mount(shape, radius, angle):
    moved=shape.copy()
    moved.translate(V(radius,0,0))
    return rotated(moved,angle)

def section(points, direction):
    path=[V(*p) for p in points]
    return Part.Face(Part.makePolygon(path+[path[0]])).extrude(V(*direction))

def side(points,x,width):
    return section([(x,y,z) for y,z in points],(width,0,0))

def sleeve():
    # The step at Z=0 supports the motor can. Two opposite windows let wires exit.
    s=ring(0,0,BOTTOM,SHELL,SLEEVE_TOP-BOTTOM)
    s=s.cut(ring(0,0,0,BORE,SLEEVE_TOP+.2)).cut(ring(0,0,BOTTOM-.1,4.9,-BOTTOM+.2))
    s=s.cut(box(0,0,-6.,3.9,12,4.6))
    s=s.cut(box(4.35,0,.8,2.8,1.15,SLEEVE_TOP))
    return s.removeSplitter()

def chassis(rad):
    body=b.base()
    motor=sleeve()
    for a in ANGLE:
        reach=rad-3.7
        ribs=[]
        for sign in (1,-1):
            ribs.append(capsule(22.8,sign*3.5,reach,sign*1.23,2.05,BOTTOM,2.05))
            # narrow gussets underneath the propeller, sloping up towards the motor
            ribs.append(section([(26.7,sign*1.65-.72,BOTTOM),
                                 (reach,sign*1.65-.72,BOTTOM),
                                 (reach,sign*1.65-.72,2.6),
                                 (26.7,sign*1.65-.72,-4.9)],(0,1.44,0)))
        arm=fuse([mount(motor,rad,0)]+ribs)
        body=body.fuse(rotated(arm,a)).removeSplitter()
    return body

def guard(r):
    # Removable sleeve above the lower motor socket, three offset radial ribs.
    outer=r+RADIAL_GAP+RIM_WALL
    middle=outer-RIM_WALL/2
    h=RIM_HEIGHT if r>16 else 7.8
    rim=ring(0,0,RIM_BASE,2*outer,h).cut(
        ring(0,0,RIM_BASE-.1,2*(outer-RIM_WALL),h+.2))
    z=SLEEVE_TOP+.35
    collar=ring(0,0,z,SHELL,15.45-z).cut(ring(0,0,z-.1,BORE,6))
    collar=collar.cut(box(0,4.3,z-.1,1.05,3.,6))
    ribs=[collar,rim]
    for a in (0,120,240):
        radial=section([(4.25,-.73,z),(middle+.4,-.73,z),(middle+.4,-.73,RIM_BASE+.45),
                        (middle-1.0,-.73,RIM_BASE+.45),(middle-1.0,-.73,z+3.3),
                        (middle-3.2,-.73,z+1.65),(6.2,-.73,z+1.65),
                        (4.25,-.73,z+3.45)],(0,1.46,0))
        ribs.append(rotated(radial,a))
    return fuse(ribs)

def gear():
    # One detachable lower part includes runners, a pack slide and a downward deck.
    pieces=[]
    for s in (-1,1):
        x=s*b.A
        foot=s*20.
        pieces.append(capsule(foot,-19.,foot,19.,2.55,LAND_Z,1.6))
        pieces.append(capsule(x,-b.A,x,b.A,2.35,SLED_Z,TAB))
        for t in (-1,1):
            y=t*b.A
            pieces.append(ring(x,y,SLED_Z,6,TAB))
            # The strut runs outside of the mounting nut footprint.
            pieces.append(capsule(x,y,s*19.65,y,2.8,SLED_Z,TAB))
            pieces.append(section([(s*18.3,y-1.2,SLED_Z+.45),(s*20.85,y-1.2,SLED_Z+.45),
                         (s*21.2,y-1.2,LAND_Z+.4),(s*18.9,y-1.2,LAND_Z+.4)],(0,2.4,0)))
            pieces.append(side([(y-1.,SLED_Z+.3),(y+1.,SLED_Z+.3),(t*6.+1.,LAND_Z+.6),
                                (t*6.-1.,LAND_Z+.6)],s*19.75-.75,1.5))
        # Continuous rounded ledges and retaining uprights. Tape goes around the slide.
        pieces.append(capsule(s*10.95,-15.,s*10.95,17.8,2.0,-19.45,1.45))
        pieces.append(capsule(s*9.,-15.,s*9.,15.,2.75,-19.45,1.45))
        for k in (-12.,12.):
            pieces.append(box(s*11.3,k,-19.1,1.4,4.6,11.15))
            pieces.append(capsule(x,k,s*10.85,k,2.75,SLED_Z,TAB))
        pieces.append(box(s*9.9,17.85,-19.4,3.45,1.35,11.5))
        pieces.append(capsule(x,b.A,s*10.,18.55,2.45,SLED_Z,TAB))
    for y in (-12.,12.,18.55):
        pieces.append(capsule(-11.35,y,11.35,y,2.35,SLED_Z,TAB))
    # Adhesive pads sit under the two transverse bars, no overhang over either optic.
    for y in (FLOW_Y-3.4,FLOW_Y+3.4):
        pieces.append(capsule(-12.55,y,12.55,y,3.0,SLED_Z,TAB))
    for x in (-11.,0.,11.):
        pieces.append(capsule(x,18.5,x,FLOW_Y+3.5,1.9,SLED_Z,TAB))
    return drill(fuse(pieces),SLED_Z,TAB,b.PASSAGE)

def canopy():
    cap=b.cap()
    # The vented service cover can be substituted to omit the FPV payload.
    members=[cap,roundbox(0,4.45,TOP-.15,17.4,7.4,1.35,.85)]
    for s in (-1,1):
        outer=side([(-9.,TOP-.3),(9.5,TOP-.3),(8.2,20.2),(6.35,22.25),
                    (1.,22.25),(-2.1,18.),(-5.,11.)],s*8.15-.68,1.36)
        vent=side([(-5.8,7.4),(.85,7.4),(.85,17.4),(-.15,17.4)],s*8.15-1.,2.)
        strap=side([(2.0,10.),(3.6,10.),(3.6,17.8),(2.0,17.8)],s*8.15-1.,2.)
        members.append(outer.cut(vent).cut(strap))
    seat=roundbox(0,4.4,6.65,16.15,1.25,14.55,.38)
    seat=seat.cut(box(0,4.4,9.,9.5,3.,9.8))
    members.append(seat)
    return fuse(members)

def coupon():
    # A small separate fit gauge avoids having to print a chassis to check the bore.
    gauges=[]
    for i,diam in enumerate([7.00,7.12,7.24]):
        gauges.append(ring(10*i,0,0,10.6,4.).cut(ring(10*i,0,-.1,diam,4.2)))
    return fuse(gauges).cut(box(-5.3,0,-.05,1.4,1.8,4.1))


def rotor(radius,clockwise):
    # Illustrative twisted blade envelope, never a printable propeller.
    wing=[]
    for span,width,lead,tilt in ((1.1,1.65,0.,.6),(.22*radius,2.18,.13,.87),
                                  (.52*radius,2.35,.47,.7),(.83*radius,1.91,.82,.5),
                                  (.98*radius,.93,1.06,.26),(.99*radius,.42,1.08,.20)):
        pts=[]
        for i in range(16):
            t=math.tau*i/16
            dy=math.cos(t)
            pts.append(V(span,clockwise*(lead+width*dy),18.45+tilt*dy+
                         .19*math.sin(t)+.17*(1.-dy*dy)))
        wing.append(Part.makePolygon(pts+[pts[0]]))
    leaf=Part.makeLoft(wing,True,False)
    hub=ring(0,0,17.,HUB,3.1 if radius>16 else 6.95)
    angles=(0,180) if radius>16 else (0,120,240)
    return fuse([hub]+[rotated(leaf,a) for a in angles]).cut(ring(0,0,16.9,.8,2.65))

def barrel(y,z,d,length):
    return Part.makeCylinder(d/2,length,V(0,y,z),V(0,1,0))

def references(rad,r):
    # Individual shapes shared between interference tests and the display model.
    pcb,zones=b.reference()
    refs={}
    def add(key,color,shape):
        refs[key]=(color,shape)
    add('PCB','156964',pcb)
    components={}
    for ref in b.layout:
        shade='203345' if ref.startswith('U') else '9f9280'
        if ref.startswith('C'): shade='b69b7e'
        if ref.startswith('R'): shade='4b5967'
        if ref in ('J1','J2'): shade='223140'
        if ref in ('J3','J4','J100'): shade='e8b55e'
        if ref in ('J10','J11','J12','J13','J14'): shade='fff4dc'
        components.setdefault(shade,[]).append(b.component(ref,True))
    for i,(shade,items) in enumerate(components.items()):
        add('Parts'+str(i),shade,Part.makeCompound(items))
    pins=[box(x+(i-(n-1)/2)*2.54,b.DEBUG_Y,b.PCB+2.54,.64,.64,5.6)
          for x,n in ((b.SWD_X,5),(b.UART_X,3)) for i in range(n)]
    add('Pins','e6ab45',Part.makeCompound(pins))
    add('Cell','384454',roundbox(0,0,BAT_Z,*BAT_SIZE,1.45))
    add('Flow','11424e',roundbox(0,FLOW_Y,FLOW_Z+3.5,25,10,1,.6))
    add('FlowOptics','1b242a',Part.makeCompound([box(-6,FLOW_Y,FLOW_Z,7.,7.,3.5),
                                               box(6,FLOW_Y,FLOW_Z+1.55,5.,3.,1.95)]))
    add('Video','253844',roundbox(0,CAM_Y+.65,CAM_Z,CAM_W,1.30,CAM_H,.22))
    mid=CAM_Z+CAM_H/2
    add('Imager','22303d',box(0,8.20,mid-5.8,11.6,3.30,11.6))
    add('Barrel','36445a',barrel(9.85,mid,10.2,3.35))
    add('Lens','101f2b',barrel(13.2,mid,8.7,1.6))
    add('Glass','2b6478',barrel(14.8,mid,6.7,.3))
    add('AerialFeed','424c58',ring(0,5.85,21.1,1.25,20.))
    add('Aerial','2d3840',ring(0,5.85,41.1,4.2,15.))
    add('AerialBand','f79740',ring(0,5.85,55.,4.33,1.12))
    props={k:rotor(r,k) for k in (1,-1)}
    for i,a in enumerate(ANGLE):
        label=str(i+1)
        m=lambda s:mount(s,rad,a)
        add('Motor'+label,'adb8c2',m(ring(0,0,0,MOTOR,16)))
        add('MotorBell'+label,'818e96',m(ring(0,0,16.,4.6,.38)))
        add('Shaft'+label,'f4c572',m(ring(0,0,16.38,.8,3.12)))
        add('Prop'+label,'18b9b9' if i<2 else '405877',
            m(rotated(props[(-1)**i],(24,58,24,58)[i])))
    rods=[]; nuts=[]; heads=[]
    for x,y in b.POLES:
        rods.append(ring(x,y,TOP-18,2.,18))
        pts=[V(x+2.31*math.cos(i*math.pi/3),y+2.31*math.sin(i*math.pi/3),SLED_Z-1.6)
             for i in range(6)]
        nuts.append(Part.Face(Part.makePolygon(pts+[pts[0]])).extrude(V(0,0,1.6)).cut(
            ring(x,y,SLED_Z-1.7,2.,2.)))
        heads.append(ring(x,y,TOP,3.8,1.5).cut(box(x,y,TOP+.8,.62,3.1,1.)))
    add('Rods','abb4bc',Part.makeCompound(rods))
    add('Locknuts','8a969e',Part.makeCompound(nuts))
    add('Heads','b6bec3',Part.makeCompound(heads))
    return refs,zones

def collision(a,b_,label):
    if a.BoundBox.intersect(b_.BoundBox):
        volume=a.common(b_).Volume
        if volume>1.e-5:
            raise ValueError('Overlap '+label+' '+str(volume))

def test(parts,refs,zones,rad,r):
    report={}
    bodies=[s for _,s in parts.values()]
    combined=Part.makeCompound(bodies)
    for i,(name,(_,shape)) in enumerate(parts.items()):
        report[name]=check(shape,name)
        for label,(_,other) in list(parts.items())[:i]:
            collision(shape,other,name+' / '+label)
    for name,(_,s) in refs.items():
        for part,(_,p) in parts.items():
            collision(p,s,part+' / '+name)
    for name in b.layout:
        for part,(_,p) in parts.items():
            collision(p,b.component(name),part+' / '+name)
    # J3 and the 2.54 mm programming plugs are accessed with the service cover.
    # Use actual unconnected header volumes in the propeller test.
    for name,target in zones.items():
        for part,(_,p) in parts.items():
            if name in ('SWD_Plug','UART_Plug','J3_USB_Leads') and part.startswith('Guard'):
                continue
            if name=='J3_USB_Leads' and part=='Canopy': continue
            collision(p,target,part+' / '+name)
    pack=box(0,0,BAT_Z,*BAT_SIZE)
    flow=box(0,FLOW_Y,FLOW_Z,*FLOW_SIZE)
    sensor_beam=box(0,FLOW_Y,LAND_Z,25,10,FLOW_Z-LAND_Z)
    # Enlarge downward aperture at the ground plane for the 42-degree flow field.
    expand=(FLOW_Z-LAND_Z)*math.tan(math.radians(21.))
    bounds=[box(0,FLOW_Y,LAND_Z,25+2*expand,10+2*expand,FLOW_Z-LAND_Z),sensor_beam,flow]
    for tag,target in [('battery rail',box(0,-18.,BAT_Z,20.,69.,8.)),
                       ('cell',pack),('MTF',flow),('view',bounds[0])]:
        for name,(_,s) in parts.items():
            collision(s,target,name+' / '+tag)
        for comp in ('Rods','Locknuts','PCB'):
            collision(refs[comp][1],target,comp+' / '+tag)
    # With the cell centred a cone may touch the Y=16.5 face: use actual cone
    # to test obstruction near that face, not the expanded ground footprint.
    for sy in (-1,1):
        for sx in (-1,1):
            beam=Part.makeCone(.001,expand,FLOW_Z-LAND_Z,V(sx*12.5,FLOW_Y+sy*5,FLOW_Z),V(0,0,-1))
            collision(beam,pack,'cell / optical view')
    sweep_h=PROP_HEIGHT if r>16 else 7.2
    for i,a in enumerate(ANGLE):
        swept=mount(ring(0,0,PROP_BASE,2*r,sweep_h),rad,a)
        name=str(i+1)
        p=refs['Prop'+name][1]
        check(p,'prop'+name)
        if p.cut(swept).Volume>1.e-5: raise ValueError('prop outside swept volume '+name)
        for key,(_,s) in list(parts.items())+list(refs.items()):
            if key in ('Shaft'+name,'Prop'+name):continue
            collision(swept,s,'disk '+name+' / '+key)
        for key,s in zones.items():
            if key not in ('SWD_Plug','UART_Plug','J3_USB_Leads'):
                collision(swept,s,'disk '+name+' / '+key)
    return dict(parts=report,structure_mm=size(combined),display_mm=size(Part.makeCompound(
            bodies+[s for _,s in refs.values()])),reference_density_g_cm3=STOCK,
            mass_g=round(combined.Volume*STOCK/1000,3),
            no_guards_g=round(sum(s.Volume for k,(_,s) in parts.items() if not k.startswith('Guard'))*STOCK/1000,3),
            prop_spacing_mm=round(math.sqrt(2)*rad-r*2,3),radial_gap_mm=RADIAL_GAP,
            plug_vertical_margin_mm=round(PROP_BASE-zones['Motor_Plug_1'].BoundBox.ZMax,3),
            cell_clearance_mm=round(BAT_Z-LAND_Z,3),sensor_clearance_mm=round(FLOW_Z-LAND_Z,3),
            wheelbase_mm=rad*2,prop_diameter_mm=r*2,component_count=len(b.layout),
            static_intersections=0,bore_mm=BORE,diameter_mm=MOTOR,
            swept_mm=[PROP_BASE,PROP_BASE+sweep_h],freecad='.'.join(App.Version()[:3]))


def mesh_export(s,path):
    oriented=s.copy()
    oriented.translate(V(0,0,-s.BoundBox.ZMin))
    mesh=MeshPart.meshFromShape(Shape=oriented,LinearDeflection=.018,
                                AngularDeflection=.12,Relative=False)
    mesh.write(str(path))
    loaded=Mesh.Mesh(str(path))
    assert loaded.isSolid() and loaded.countComponents()==1,path
    assert not loaded.hasSelfIntersections(),path
    assert abs(loaded.BoundBox.ZMin)<1e-4,path
    assert abs(loaded.Volume/s.Volume-1)<0.005,path
    return {'triangles':loaded.CountFacets,'watertight':True,'connected':True,
            'self_intersections':False,'volume_mm3':round(loaded.Volume,3)}

def write_model(name,parts,refs,report,folder):
    doc=App.newDocument(name)
    assembly=doc.addObject('App::DocumentObjectGroup','Airframe')
    equipment=doc.addObject('App::DocumentObjectGroup','Equipment')
    assembly.Label='01 | Frame and guards'
    equipment.Label='02 | Reference equipment (no fabrication)'
    model=folder/(name+'.FCStd')
    export=folder/(name+'_Frame.step')
    complete=folder/(name+'_Assembly.step')
    objs=[]; frame=[]; meshes=[]
    for key,(color,shape) in list(parts.items())+list(refs.items()):
        part=doc.addObject('Part::Feature',key)
        part.Shape=shape
        part.Label=key if key in parts else 'REF | '+key
        (assembly if key in parts else equipment).addObject(part)
        part.addProperty('App::PropertyString','SurfaceRGB','Appearance')
        part.SurfaceRGB=color
        if key in parts:
            frame.append(part)
            for tag,val in [('Wheelbase',report['wheelbase_mm']),('RotorOD',report['prop_diameter_mm']),
                            ('MotorBore',BORE),('R1Pitch',b.PITCH)]:
                part.addProperty('App::PropertyLength',tag,'Dimensions')
                setattr(part,tag,val)
                part.setEditorMode(tag,1)
        objs.append(part)
        v,f=shape.tessellate(.030)
        meshes.append((key,color,[[round(a,5) for a in pt] for pt in v],f))
    doc.recompute()
    doc.saveAs(str(model))
    Part.export(frame,str(export))
    Part.export(objs,str(complete))
    App.closeDocument(doc.Name)
    readback=App.openDocument(str(model))
    for k in parts:check(readback.getObject(k).Shape,k)
    report['FCStd_readback']=True
    App.closeDocument(readback.Name)
    for path,group in ((export,parts),(complete,{**parts,**refs})):
        step=Part.read(str(path))
        solids=sum(len(s.Solids) for _,s in group.values())
        assert step.isValid() and len(step.Solids)==solids,(path,solids,len(step.Solids))
        assert abs(step.Volume-sum(s.Volume for _,s in group.values()))<.1,path
        report[path.name]=solids
    (BUILD/(name+'.json')).write_text(json.dumps(meshes,separators=(',',':')),encoding='utf-8')

def generate(profile):
    rad,r=[v/2 for v in PROFILES[profile]]
    name='NanoV1_'+profile
    folder=BUILD/profile
    folder.mkdir(exist_ok=True)
    g=guard(r)
    parts={'Chassis':('1c394c',chassis(rad)), 'Canopy':('f4963d',canopy()),
           'Skid':('365e73',gear())}
    for i,a in enumerate(ANGLE):
        parts['Guard'+str(i+1)]=('098589' if i<2 else '273f57',mount(g,rad,a))
    refs,zones=references(rad,r)
    report=test(parts,refs,zones,rad,r)
    print('FIT_OK',profile,report['structure_mm'],report['mass_g'],flush=True)
    report['stl']={}
    for tag,shape in [('Chassis',parts['Chassis'][1]),('Skid',parts['Skid'][1]),
                      ('Canopy',parts['Canopy'][1]),('Guard_x4',g),('BoreCoupon',coupon()),
                      ('ServiceCap',b.cap())]:
        report['stl'][tag]=mesh_export(shape,folder/(tag+'.stl'))
    print('MESH_OK',profile,flush=True)
    write_model(name,parts,refs,report,folder)
    (folder/'checks.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
    out=ROOT/profile
    out.mkdir(exist_ok=True)
    for item in folder.iterdir():
        if item.suffix in ('.FCStd','.stl','.step','.json'):
            item.replace(out/item.name)
    print('EXPORTED',name,flush=True)

def run(which):
    for profile in PROFILES if which=='both' else [which]:
        generate(profile)
    print('FRAME_VERIFIED',which,flush=True)
