"""R1 PCB snapshot, body primitives and removable service cover. Execute with FreeCADCmd using Build.ps1.
Change the dimensions here and rerun. Units are millimetres.
Coordinates are from the PCB top view, +Y forward, Z=0 on PCB bottom.
"""
import json
import math
from pathlib import Path

import FreeCAD as App
import Part
import Mesh
import MeshPart

ROOT = Path.cwd()
if not (ROOT / "frame.py").is_file() or not (ROOT / "board.json").is_file():
    raise RuntimeError("Run Build.ps1 in the airframe directory")
BUILD = ROOT / "build"
BUILD.mkdir(exist_ok=True)
V = App.Vector
Z = V(0, 0, 1)

# Primary dimensions. Connector positions are independent of PCB size.
BOARD = 38.0
PCB = 0.80
RADIUS = 2.0
PITCH = 30.50
PCB_HOLE = 2.2
PASSAGE = 2.35
PILLAR = 4.6
PAD = 5.2
UNDER = 6.4                # free space under PCB before the base ring
ABOVE = 3.8                # free space over PCB before the cap
BASE_T = 1.2
CAP_T = 1.2
GUARD_GAP = 0.50
GUARD_WALL = 1.25
GUARD_INSET = 13.15        # stop short of motor plugs
GUARD_OVER = 1.1
RAIL = 2.6
RIB = 2.40
CAP_SIDE = 23.0
VENT_WIDTH = 1.70
VENT_PITCH = 2.80
VENT_COUNT = 5
DENSITY = 1.24             # g/cm3, example for solid material
MOTOR_X, MOTOR_Y = 16.0, 10.0
MOTOR_WIDTH, MOTOR_DEPTH, MOTOR_HEIGHT = 4.25, 3.2, 5.2
RADIO_HEIGHT = 4.0
SWD_X, UART_X, DEBUG_Y = -4.5, 6.8, 16.8
BAT_X, BAT_Y = 0.0, -15.1
BAT_WIDTH, BAT_DEPTH = 6.0, 7.6

A = PITCH / 2
POLES = [(sx*A, sy*A) for sx in (-1,1) for sy in (-1,1)]
S = BOARD/2
BOTTOM = -UNDER-BASE_T
ROOF = PCB+ABOVE
TOP = ROOF+CAP_T
GUARD_TOP = PCB+GUARD_OVER
MAX_X = S + GUARD_GAP + GUARD_WALL
EPS = 0.05
assert PCB_HOLE <= PASSAGE < PILLAR < PAD
assert (PILLAR-PASSAGE)/2 >= 0.95
assert min(UNDER, ABOVE) > 0

def box(x, y, z, w, d, h):
    """Plan dimensions centered in x,y. Height measured up from z."""
    return Part.makeBox(w, d, h, V(x-w/2, y-d/2, z))

def roundbox(x, y, z, w, d, h, radius):
    block = box(x,y,z,w,d,h)
    verticals = [e for e in block.Edges if e.BoundBox.ZLength > 0.99*h]
    return block.makeFillet(radius, verticals)

def ring(x,y,z,diameter,h):
    return Part.makeCylinder(diameter/2, h, V(x,y,z))

def fuse(shapes):
    return shapes[0].multiFuse(shapes[1:]).removeSplitter()

def subtract(solid, tools):
    return solid.cut(Part.makeCompound(tools)).removeSplitter()

def capsule(x1,y1,x2,y2,width,z,h):
    angle=math.atan2(y2-y1,x2-x1)
    length=math.hypot(x2-x1,y2-y1)
    r=width/2
    p=[V(0,-r,z),V(length,-r,z),V(length,r,z),V(0,r,z)]
    outline=Part.Wire([Part.makeLine(p[0],p[1]),
        Part.Arc(p[1],V(length+r,0,z),p[2]).toShape(),
        Part.makeLine(p[2],p[3]),
        Part.Arc(p[3],V(-r,0,z),p[0]).toShape()])
    body=Part.Face(outline).extrude(V(0,0,h))
    body.rotate(V(),Z,math.degrees(angle))
    body.translate(V(x1,y1,0))
    return body

def drill(body, z, height, d):
    return subtract(body, [ring(x,y,z-EPS,d,height+2*EPS) for x,y in POLES])

def cap():
    deck=roundbox(0,0,ROOF,CAP_SIDE,CAP_SIDE,CAP_T,3.2)
    deck=deck.cut(roundbox(0,-13.0,ROOF-EPS,11.6,6.0,CAP_T+2*EPS,1.5))
    elements=[deck]
    for x,y in POLES:
        sx,sy=x/A,y/A
        elements.extend([capsule(8.4*sx,10.80*sy,x,y,RIB,ROOF,CAP_T),
                         ring(x,y,ROOF,PAD,CAP_T),
                         ring(x,y,PCB,PILLAR,ABOVE+0.2)])
    slots=[roundbox(sx*6.20,8.0,ROOF-EPS,8.40,3.60,CAP_T+2*EPS,0.75) for sx in (-1,1)]
    for k in range(VENT_COUNT):
        y=4.30-k*VENT_PITCH
        for sx in (-1,1):
            slots.append(capsule(sx*2.35,y,sx*9.0,y-2.15,VENT_WIDTH,ROOF-EPS,CAP_T+2*EPS))
    return drill(subtract(fuse(elements),slots),PCB,TOP-PCB,PASSAGE)

def base():
    # Corner guards follow the actual radius of the PCB with an offset.
    outer=roundbox(0,0,BOTTOM,2*MAX_X,2*MAX_X,GUARD_TOP-BOTTOM,
                   RADIUS+GUARD_GAP+GUARD_WALL)
    inside=roundbox(0,0,BOTTOM-EPS,BOARD+2*GUARD_GAP,BOARD+2*GUARD_GAP,
                    GUARD_TOP-BOTTOM+2*EPS,RADIUS+GUARD_GAP)
    shell=outer.cut(inside)
    ground=outer.common(box(0,0,BOTTOM,2*MAX_X+2,2*MAX_X+2,BASE_T))
    outside=roundbox(0,0,BOTTOM,PITCH+RAIL,PITCH+RAIL,BASE_T,3.5)
    bore=roundbox(0,0,BOTTOM-EPS,PITCH-RAIL,PITCH-RAIL,BASE_T+2*EPS,2.6)
    elements=[outside.cut(bore)]
    length=MAX_X-GUARD_INSET+EPS
    for x,y in POLES:
        sx,sy=x/A,y/A
        center=GUARD_INSET+length/2
        limiter=box(center*sx,center*sy,BOTTOM-EPS,length,length,GUARD_TOP-BOTTOM+2*EPS)
        elements.extend([shell.common(limiter),ground.common(limiter),
                         ring(x,y,BOTTOM,PAD,BASE_T),
                         ring(x,y,BOTTOM+0.2,PILLAR,-BOTTOM-0.2),
                         capsule(x,sy*6.8,sx*6.8,y,2.05,BOTTOM,BASE_T)])
    return drill(fuse(elements),BOTTOM,-BOTTOM,PASSAGE)

def reference():
    pcb=drill(roundbox(0,0,0,BOARD,BOARD,PCB,RADIUS),0,PCB,PCB_HOLE)
    # Tall columns are plug and harness KEEP-OUTs. They are not housings.
    zones={
        'SWD_Plug': box(SWD_X,DEBUG_Y,PCB,5*2.54+1.0,3.9,19),
        'UART_Plug': box(UART_X,DEBUG_Y,PCB,3*2.54+1.0,3.9,19),
        'Battery': box(BAT_X,BAT_Y,PCB,BAT_WIDTH,BAT_DEPTH,5.2),
        'Battery_Exit': box(BAT_X,-21.0,PCB,7.5,8,6.5),
        'FPV_Leads': box(19,0,PCB,8,8,6),
        'J3_USB_Leads': box(7.1,7.9,PCB,5.40,2.60,10),
        'J4_AUX_Leads': box(7.7,-20,PCB,7.60,8.4,6),
        'Electronics':box(0,0,PCB,24,22,2.5),
        'E28':box(0,0,-RADIO_HEIGHT,16.4,17.8,RADIO_HEIGHT),
        'IPEX_Exit':box(-13,-6.2,-6.0,21,4,2.0),
    }
    for i,(x,y) in enumerate(POLES):
        zones['Motor_Plug_%d'%(i+1)] = box(MOTOR_X*x/A,MOTOR_Y*y/A,PCB,
            MOTOR_WIDTH+0.8,MOTOR_DEPTH+0.8,15)
    return pcb,zones

# board.json is the placement snapshot exported by the R1 PCB generator.
# Heights here are conservative test envelopes independent of display heights.
layout=json.loads((ROOT / "board.json").read_text(encoding="utf-8-sig"))

def component(ref, visual=False):
    p=layout[ref]
    x1,y1,x2,y2=p["box"]
    below=p["pose"][3]==2
    height=2.50
    if visual:
        height=0.55 if ref.startswith(("R","C")) else 1.10
        if ref=="U1": height=0.60
        if ref=="U102": height=1.75
        if ref=="L10": height=1.25
    if ref in ("J3","J4","J100"): height=0.04
    if ref in ("J1","J2"): height=2.54 if visual else 9.0
    if ref in ("J11","J12","J13","J14"): height=MOTOR_HEIGHT
    if ref=="J10": height=5.2
    if ref=="U103": height=RADIO_HEIGHT
    shape=box((x1+x2)/2,(y1+y2)/2,-height if below else PCB,x2-x1,y2-y1,height)
    if visual and ref in ("J11","J12","J13","J14"):
        shape=shape.cut(box((x1+x2)/2,(y1+y2)/2,PCB+1.2,x2-x1-0.65,y2-y1-0.65,height))
    if visual and ref=="J10":
        shape=shape.cut(box(BAT_X,BAT_Y-0.7,PCB+0.6,BAT_WIDTH-1,BAT_DEPTH,4))
    return shape

def size(s):
    bb=s.BoundBox
    return [round(k,4) for k in (bb.XLength,bb.YLength,bb.ZLength)]

def check(s, name):
    if not s.isValid() or len(s.Solids)!=1 or s.Volume <= 0:
        raise RuntimeError("Invalid solid "+name)
    return {"size_mm":size(s),"single_solid":True,"volume_mm3":round(s.Volume,3)}
