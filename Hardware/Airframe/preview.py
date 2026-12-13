"""Measured drawings and renders, generated from the exported FreeCAD solids."""
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont,ImageFilter
import json
import math
import raster

ROOT=Path(__file__).resolve().parent
def load(which):
    raster.data=json.loads((ROOT/'build'/('NanoV1_'+which+'.json')).read_text())
    return json.loads((ROOT/which/'checks.json').read_text())

def view(w,h,direction,parts=None,gaps=None,aa=2):
    return raster.view(w,h,direction,gaps or {},parts,aa)

def sheet(w,h,base):
    global img,draw
    img=Image.new('RGB',(w,h),base)
    draw=ImageDraw.Draw(img)

def font(size,bold,latin):
    f=('segoeuib.ttf' if bold else 'segoeui.ttf') if latin else ('msyhbd.ttc' if bold else 'msyh.ttc')
    return ImageFont.truetype(str(Path('C:/Windows/Fonts')/f),size)
ink='#142e42'
dim='#4f6776'
teal='#007c80'
light='#cbdada'
orange='#bb5d1e'
paper='#f5f7f6'
def label(x,y,s,pt,c=ink,b=False,latin=False,anchor='lt'):
    draw.text((x,y),s,font=font(pt,b,latin),fill=c,anchor=anchor)

def place(x,y,obj,shadow=False):
    if shadow:
        a=Image.new('L',(obj.width+140,obj.height+140))
        a.paste(obj.getchannel('A'),(70,70))
        a=a.filter(ImageFilter.GaussianBlur(24)).point(lambda v: int(v*.20))
        img.paste('#1e3d51',(x-70,y-38,x-70+a.width,y-38+a.height),a)
    img.paste(obj,(x,y),obj.getchannel('A'))

def save(name):
    img.save(ROOT/(name+'.png'),optimize=True)
    img.resize((img.width//2,img.height//2),Image.Resampling.LANCZOS).save(ROOT/'build'/(name+'_proof.png'))

def overview():
    sheet(2400,1536,paper)
    draw.rectangle((1550,0,2400,1536),fill='#e5edef')
    main=load('X82')
    place(50,182,view(1430,1060,[.18,1.,.74]),True)
    label(78,55,'NANO V1',79,ink,True,True)
    label(470,83,'X82   /   室内四轴测试平台',43,ink,True)
    label(81,165,'R1    ·    0716 空心杯    /    45 mm 双叶桨    /    可拆护桨圈',27,dim)
    draw.line((80,1288,1466,1288),fill=light,width=3)
    for x,desc,val in [(80,'轴距  /  mm','82'),(355,'含护圈外宽  /  mm','108.7'),
                       (763,'桨尖径向间隙  /  mm','2.0'),(1182,'结构估重  /  g',f"{main['mass_g']:.1f}")]:
        label(x,1324,desc,24,dim)
        label(x,1371,val,49,ink,True,True)
    label(81,1473,'结构按实心 1.24 g/cm³ 估算，未计设备、线束与紧固件。图中电机、桨及传感器为装配参考。',22,dim)
    label(1615,70,'01   /   X72 紧凑版',38,teal,True)
    label(1616,132,'31 mm 三叶桨    ·    含护圈外宽 87.6 mm',25,dim)
    load('X72')
    place(1634,202,view(675,527,[-.24,.92,.88]),True)
    draw.line((1615,788,2334,788),fill='#bdcccf',width=2)
    label(1615,839,'02   /   X82 底部结构',38,teal,True)
    label(1616,903,'双滑橇    ·    后插电池托    ·    下视光流座',25,dim)
    load('X82')
    place(1622,985,view(703,482,[-.75,.84,-.67],
                        [key for key,*_ in raster.data if key in ('Chassis','Skid','FlowOptics','Flow','Cell','Locknuts','Rods','PCB') or key.startswith('Motor')]))
    save('NanoV1_X')

def dims():
    sheet(2400,1580,'white')
    label(70,50,'Nano V1    /    X82 与 X72 装配尺寸',46,ink,True)
    label(2325,71,'单位 mm     ·     俯视同一比例     ·     机头朝上',25,dim,False,False,'rt')
    draw.line((70,128,2330,128),fill=light,width=2)
    draw.line((1200,177,1200,1236),fill=light,width=2)
    for n,cx,tag in [(1,604,'X82'),(2,1796,'X72')]:
        stat=load(tag)
        width=stat['structure_mm'][0]
        wheel=stat['wheelbase_mm']
        c=8.28
        l=round(width*c)
        cy=714
        place(round(cx-(l+3)/2),round(cy-(l+3)/2),view(l+3,l+3,[0.,-.000001,1.]))
        left,right=cx-l/2,cx+l/2
        for x,s in ((left,1),(right,-1)):
            draw.line((x,202,x,cy-l/2+185),fill=dim,width=2)
            draw.polygon([(x,217),(x+17*s,211),(x+17*s,223)],fill=ink)
        draw.line((left,217,right,217),fill=ink,width=2)
        label(cx,205,f'{width:.2f}',30,ink,True,True,'mb')
        d=wheel*c/math.sqrt(8)
        for sx in (1,-1):
            for sy in (1,-1):
                x,y=cx+sx*d,cy+sy*d
                draw.ellipse((x-6,y-6,x+6,y+6),fill='white',outline=ink,width=2)
        for i in range(1,49,2):
            f=2*d/49
            draw.line((cx-d+i*f,cy+d-i*f,cx-d+(i+1)*f,cy+d-(i+1)*f),fill='#e47722',width=4)
        draw.rounded_rectangle((cx-58,cy-26,cx+58,cy+26),radius=9,fill=ink)
        label(cx,cy-2,f'{wheel:g}',31,'white',True,True,'mm')
        label(cx,1213,f"{tag}     /     Ø{stat['prop_diameter_mm']:g} 桨     /     桨尖间距 {stat['prop_spacing_mm']:.2f}",30,ink,True,False,'mm')
    draw.line((70,1270,2330,1270),fill=light,width=2)
    for x,title,note,sub in [(74,'01   电机座','Ø7.12 分体套筒','先打印孔径试片，另加防滑衬层'),
                (642,'02   飞控固定','30.5 × 30.5 孔距','4 × Ø2.35 通孔，搭配 M2'),
                (1216,'03   电池托','20 × 33 × 8 电池','后方插入，底面距地 5.4'),
                (1785,'04   下视传感器','25 × 10 × 4.5 包络','离地 8.8，静置时低于测距下限')]:
        label(x,1325,title,25,teal,True)
        label(x,1382,note,34,ink,True)
        label(x,1451,sub,24,dim)
    save('Dimensions')

def exploded():
    load('X82')
    sheet(2180,1900,paper)
    draw.rectangle((1320,0,2180,1900),fill='#e5edef')
    label(70,50,'NANO V1     /     X82 拆装顺序',48,ink,True)
    label(75,135,'从下向上装配     ·     X72 同样适用     ·     断电拆桨操作',25,dim)
    shifts={}
    for part,*_ in raster.data:
        if part.startswith('Guard'): shifts[part]=66
        elif part.startswith('Prop'): shifts[part]=98
        elif part.startswith(('Motor','Shaft')): shifts[part]=32
        elif part in ('Skid','Flow','FlowOptics','Locknuts'): shifts[part]=-66
        elif part=='Cell': shifts[part]=-96
        elif part in ('Chassis',): shifts[part]=-28
        elif part.startswith(('PCB','Parts','Pins')): shifts[part]=0
        elif part in ('Aerial','AerialBand','AerialFeed'): continue
        else: shifts[part]=32
    place(40,204,view(1230,1600,[.48,1.,.44],list(shifts),shifts))
    label(72,1822,'分解视图省略天线，装配时电池从后侧插入。',24,dim)
    label(1386,75,'打印件与装配要点',37,ink,True)
    for i,(title,code,items) in enumerate([
        ('电池托与滑橇','Skid.stl    ×1',['双滑橇向下，前部横梁安装下视模块。','电池后插，另加固定带与绝缘软垫。']),
        ('底框与电机座','Chassis.stl    ×1',['前方对准光流座，四角对齐 M2 孔。','先用 BoreCoupon.stl 试装电机外径。']),
        ('飞控与上盖','Canopy.stl    ×1',['排针朝前，PH2.0 朝后。先接背面天线。','无图传时可换装 ServiceCap.stl。']),
        ('电机与护圈','Guard_x4.stl    ×4',['先穿线，确认电机坐实并防止滑移。','护圈单根支臂沿对角线朝机外。']),
        ('桨与线束','仅作装配参考',['检查绕线、轴向保持、间隙和变形。','台架调试保持拆桨，禁用电机输出。'])]):
        y=200+310*i
        draw.line((1386,y-32,2100,y-32),fill='#bfced3',width=2)
        label(1388,y+4,'0'+str(i+1),32,teal,True,True)
        label(1475,y,title,35,ink,True)
        label(1477,y+66,code,25,orange,True)
        for j,item in enumerate(items):
            label(1477,y+128+50*j,item,25,dim)
    label(1386,1764,'孔径、衬层、紧固件和适配器件均待实装。',23,dim)
    save('Assembly')

if __name__=='__main__':
    overview()
    dims()
    exploded()
