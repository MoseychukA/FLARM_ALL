from pathlib import Path
import json, math
from collections import defaultdict
from reportlab.pdfgen import canvas
from reportlab.lib.pagesizes import A2, landscape
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib.colors import HexColor, white
from reportlab.platypus import Paragraph
from reportlab.lib.styles import ParagraphStyle

ROOT=Path(__file__).resolve().parent
SOURCE=json.loads((ROOT/'ADSB_R820T2_ModuleBase_revC_connections.json').read_text(encoding='utf-8'))
OUT=ROOT/'ADSB_R820T2_ModuleBase_revC_connected.pdf'
W,H=landscape(A2)
pdfmetrics.registerFont(TTFont('Arial','C:/Windows/Fonts/arial.ttf'))
pdfmetrics.registerFont(TTFont('ArialB','C:/Windows/Fonts/arialbd.ttf'))
c=canvas.Canvas(str(OUT),pagesize=(W,H))
c.setTitle('ADS-B R820T2 ModuleBase / Rev C / Connected schematic')
INK=HexColor('#15252F');WIRE=HexColor('#165951');BLUE=HexColor('#155A7D');GREY=HexColor('#67747E')
page=0;segments=[];terminals=[];ports=[];parts={};devices={};joints=[];bridges=[]

def text(x,y,s,size=11,bold=False,align='left',color=INK):
 c.setFillColor(color);c.setFont('ArialB' if bold else 'Arial',size)
 {'left':c.drawString,'center':c.drawCentredString,'right':c.drawRightString}[align](x,H-y,s)
def line(a,b,width=1,color=INK):
 c.setStrokeColor(color);c.setLineWidth(width);c.line(a[0],H-a[1],b[0],H-b[1])
def poly(points,width=1,color=INK):
 for a,b in zip(points,points[1:]):line(a,b,width,color)
def rect(x,y,w,h):
 c.setStrokeColor(INK);c.setLineWidth(1);c.rect(x,H-y-h,w,h,fill=0,stroke=1)
def dot(x,y):
 c.setFillColor(WIRE);c.circle(x,H-y,2.8,fill=1,stroke=0);joints.append((page,x,y))
def wire(*pts):
 for a,b in zip(pts,pts[1:]):
  assert a[0]==b[0] or a[1]==b[1],(a,b)
  line(a,b,1.15,WIRE);segments.append((page,a,b))
def ground(x,y):
 wire((x,y),(x,y+10));line((x-10,y+10),(x+10,y+10));line((x-7,y+15),(x+7,y+15));line((x-3,y+20),(x+3,y+20));ports.append((page,x,y,'GND'))
def port(x,y,name,sheet,align='left'):
 # The small open arrow is a cross-sheet terminal, not an isolated net label.
 poly([(x-7,y-5),(x,y),(x-7,y+5)],1.1,WIRE)
 text(x,y-13,name,11,True,align,BLUE);text(x,y+18,f'лист {sheet}',9,False,align,GREY)
 ports.append((page,x,y,name))
def nc(x,y):
 line((x-4,y-4),(x+4,y+4));line((x-4,y+4),(x+4,y-4))
def para(x,y,w,s,size=11):
 p=Paragraph(s,ParagraphStyle('p',fontName='Arial',fontSize=size,leading=size*1.4,textColor=INK))
 _,h=p.wrap(w,1000);p.drawOn(c,x,H-y-h)
def note(x,y,w,title,s):text(x,y,title,13,True,color=BLUE);para(x,y+12,w,s)
def start(title,subtitle):
 global page
 page+=1
 text(45,42,'ADS-B 1090 МГц / ModuleBase',14,True,color=BLUE)
 text(W-45,42,'Электрическая схема Rev C • связное представление',12,True,'right')
 text(45,74,title,23,True);text(45,97,subtitle,11,color=GREY)
 line((40,110),(W-40,110),1)
 rect(40,H-63,W-80,35)
 text(52,H-41,'01.10.2026 | Номиналы и соединения Rev C сохранены. Это перерисовка PDF; аппаратные испытания не выполнены.',10)
 text(W-55,H-41,f'A2  |  Лист {page} / 3',11,True,'right')
def end():c.showPage()
def term(ref,pin,pt,net):terminals.append((page,*pt,ref,str(pin),net))
def component(ref,p1,p2,labelside=1,value=None,nodes=None):
 src=SOURCE['parts'].get(ref)
 if src:
  assert ref not in parts,ref
  val=src['value'];nets=src['nodes'];kind=src['kind']
  # These resistors are drawn from the opposite endpoint compared with Rev C.
  if ref in {'R10','R16','R17'}:nets=nets[::-1]
 else:val=value;nets=nodes;kind='R'
 parts[ref]={'value':val,'nodes':nets,'sheet':page}
 term(ref,1,p1,nets[0]);term(ref,2,p2,nets[1])
 x1,y1=p1;x2,y2=p2;vertical=x1==x2;assert vertical or y1==y2
 mx=(x1+x2)/2;my=(y1+y2)/2
 if vertical:
  line(p1,(mx,my-17));line((mx,my+17),p2)
  if kind=='C':
   line((mx,my-17),(mx,my-4));line((mx,my+4),(mx,my+17));line((mx-12,my-4),(mx+12,my-4));line((mx-12,my+4),(mx+12,my+4))
  elif kind=='L':
   for i in range(4):
    yy=my-16+i*8;p=c.beginPath();p.moveTo(mx,H-yy);p.curveTo(mx+10,H-yy,mx+10,H-(yy+8),mx,H-(yy+8));c.drawPath(p)
  elif kind=='Y':
   rect(mx-11,my-8,22,16);line((mx-15,my-14),(mx+15,my-14));line((mx-15,my+14),(mx+15,my+14));line((mx,my-17),(mx,my-14));line((mx,my+14),(mx,my+17))
  else:rect(mx-6,my-17,12,34)
  tx=mx+18 if labelside==1 else mx-18;al='left' if labelside==1 else 'right'
  text(tx,my-5,ref,11,True,al);text(tx,my+12,val,10,False,al)
 else:
  line(p1,(mx-20,my));line((mx+20,my),p2)
  if kind=='C':
   line((mx-20,my),(mx-4,my));line((mx+4,my),(mx+20,my));line((mx-4,my-12),(mx-4,my+12));line((mx+4,my-12),(mx+4,my+12))
  elif kind=='L':
   for i in range(4):
    xx=mx-16+i*8;p=c.beginPath();p.moveTo(xx,H-my);p.curveTo(xx,H-(my-10),xx+8,H-(my-10),xx+8,H-my);c.drawPath(p)
  else:rect(mx-20,my-6,40,12)
  text(mx,my-18,ref,11,True,'center');text(mx,my+(24 if kind=='C' else 19),val,10,False,'center')
def shunt(ref,x,y1,y2,labelside=1):
 component(ref,(x,y1),(x,y2),labelside);ground(x,y2)
def pin(ref,num,name,x,y,side,net,length=20):
 # x,y is the body edge, external endpoint returned.
 dx,dy={'L':(-length,0),'R':(length,0),'T':(0,-length),'B':(0,length)}[side]
 e=(x+dx,y+dy);line((x,y),e)
 if side=='L':text(x+9,y+4,name,11);text(x-10,y-7,str(num),9,align='center')
 elif side=='R':text(x-9,y+4,name,11,align='right');text(x+10,y-7,str(num),9,align='center')
 elif side=='T':text(x,y+18,name,10,align='center');text(x+5,y-7,str(num),9)
 else:text(x,y-9,name,9,align='center');text(x+5,y+17,str(num),9)
 term(ref,num,e,net);devices.setdefault(ref,{})[str(num)]={'name':name,'net':net}
 if net=='NC':nc(*e)
 return e

def probe(x,y,name):
 wire((x,y),(x,y-13));c.setStrokeColor(INK);c.circle(x,H-(y-16),3,fill=0);text(x-6,y-27,name,10,True,'right');dot(x,y)

# SHEET 1: continuous RF path and all tuner support wiring.
start('1. Вход 1090 МГц и тюнер R820T2','IF_P / IF_N переходят на лист 2; питание и I²C приходят с листа 3. Точка на пересечении означает соединение.')
rect(730,260,300,560);text(880,310,'U1  R820T2',16,True,'center');text(880,328,'QFN-24 + EP',10,False,'center')
p={}
for num,name,yy,net in [('24','RFIN',340,'RF_IN'),('6','SCL',405,'TUN_SCL'),('7','SDA',445,'TUN_SDA'),('8','XTAL_I',540,'XTAL_I'),('9','XTAL_O',630,'XTAL_O'),('14','IF_AGC',720,'IF_AGC'),('1','NC',765,'NC'),('3','LT',795,'NC')]:p[num]=pin('U1',num,name,730,yy,'L',net)
for num,name,yy,net in [('13','IF_P',340,'IF_P'),('12','IF_N',385,'IF_N'),('22','TF1P',480,'TF1P'),('21','TF1N',530,'TF1N'),('20','TF2P',620,'TF2P'),('19','TF2N',670,'TF2N'),('16,EP','GND',740,'GND'),('10','CLK_OUT',790,'NC')]:p[num]=pin('U1',num,name,1030,yy,'R',net)
for num,x,name,net in [('2',775,'VCC','+3V3_RF'),('11',845,'VCC','+3V3_RF'),('18',915,'VCC','+3V3_RF'),('23',985,'VCC','VCC23')]:p[num]=pin('U1',num,name,x,260,'T',net)
for num,x,name,net in [('15',770,'CP','CP'),('4',850,'DET1','DET1'),('5',930,'DET2','DET2'),('17',1010,'VDD_PLL','VDD_PLL')]:p[num]=pin('U1',num,name,x,820,'B',net)
# RF input and SAW in a single horizontal chain.
c.setStrokeColor(INK);c.circle(65,H-340,12,fill=0);c.circle(65,H-340,3,fill=0);text(65,294,'J1',12,True,'center');text(65,311,'SMA 50 Ω',10,align='center')
term('J1','1',(77,340),'RF_J1');term('J1','2',(65,352),'GND');ground(65,368);wire((65,352),(65,368))
rect(145,285,165,120);text(227,306,'U7 TA1090EC',12,True,'center')
a=pin('U7','2','IN (B)',145,340,'L','RF_J1');b=pin('U7','5','OUT (E)',310,340,'R','RF_SAW');g=pin('U7','1,3,4,6','GND A,C,D,F',227,405,'B','GND')
wire((77,340),a);ground(*g)
component('C1',(345,340),(430,340));wire(b,(345,340))
component('C2',(465,340),(550,340));wire((430,340),(465,340))
component('L1',(590,340),(675,340));wire((550,340),(590,340));wire((675,340),p['24'])
# Shared I2C lines.
port(555,405,'TUN_SCL',3);wire((555,405),p['6'])
port(555,445,'TUN_SDA',3);wire((555,445),p['7'])
# Crystal loop, with both load capacitors directly connected.
wire(p['8'],(550,540),(410,540));wire(p['9'],(550,630),(410,630))
component('Y1',(550,540),(550,630),labelside=-1);dot(550,540);dot(550,630)
shunt('C9',410,540,588,-1);shunt('C10',410,630,678,-1)
wire((561,585),(620,585));ground(620,590);wire((620,585),(620,590));text(603,578,'2,4',8,align='center');text(555,552,'1',8);text(555,625,'3',8)
# AGC, IF, tracking loops.
wire(p['14'],(560,720));shunt('C8',560,720,790)
wire(p['13'],(1480,340));port(1480,340,'IF_P',2,'right')
wire(p['12'],(1480,385));port(1480,385,'IF_N',2,'right')
wire(p['22'],(1225,480));component('L2',(1225,480),(1225,530));wire((1225,530),p['21'])
wire(p['20'],(1225,620));component('L3',(1225,620),(1225,670));wire((1225,670),p['19'])
wire(p['16,EP'],(1150,740));ground(1150,760);wire((1150,740),(1150,760))
# Top power bus with individual pin stubs and local capacitors.
port(490,165,'+3V3_RF',3);wire((490,165),(1040,165))
for x,num in [(775,'2'),(845,'11'),(915,'18')]:wire((x,165),p[num]);dot(x,165)
for ref,x in [('C28',535),('C29',605),('C30',675)]:shunt(ref,x,165,216);dot(x,165)
component('R15',(1040,165),(1040,225));wire((1040,225),(985,225),p['23']);wire((1040,225),(1160,225));dot(1040,225);shunt('C31',1160,225,277)
# PLL and detector support capacitors, directly wired from bottom pins.
wire(p['15'],(770,880),(610,880));dot(720,880)
shunt('C6',610,880,952,-1);component('R1',(720,880),(720,952));shunt('C7',720,952,1030)
for num,ref,x in [('4','C3',850),('5','C4',930),('17','C5',1010)]:wire(p[num],(x,880));shunt(ref,x,880,970)
note(1110,845,490,'Обвязка U1','VDD_PLL (вывод 17) - внутреннее питание: подключён только C5. Внешние 3.3 В сюда не подавать. EP и вывод 16 соединены с землёй. Кварц: выводы 1/3 - сигнал, 2/4 - корпус; проверить выбранный корпус.')
note(60,875,445,'Параметры прототипа','Кварц 28.8 МГц; приём 1090 МГц; ПЧ 5 МГц. C9/C10 по 27 пФ - стартовые значения. L1/L2/L3 выбирать как RF-компоненты с проверкой модели и собственного резонанса.')
text(60,1075,'Обозначения: зелёная линия - проводник; точка - общий узел; крестик - вывод не подключён.',11)
text(60,1097,'Земля на всех листах общая. Ссылки «лист 1/2/3» применяются только для переходов между листами.',11)
end()

# SHEET 2: detector, filter and comparator on one connected signal drawing.
start('2. Детектор, фильтр, порог и выход на GPIO2','Верхняя цепь: ПЧ -> AD8310 -> ФНЧ -> компаратор. Нижняя цепь: GPIO48 -> фильтр PWM -> порог компаратора.')
rect(450,235,220,235);text(560,283,'U2 AD8310ARMZ',14,True,'center');text(560,301,'MSOP-8',10,align='center')
p={}
for num,name,x,y,side,net in [('8','INHI',450,320,'L','INHI'),('1','INLO',450,390,'L','INLO'),('2','COMM',450,435,'L','GND'),('4','VOUT',670,320,'R','DET_OUT'),('3','OFLT',500,470,'B','OFLT'),('6','BFIN',600,470,'B','BFIN'),('5','VPOS',515,235,'T','+3V3_DET'),('7','ENBL',610,235,'T','+3V3_DET')]:p[num]=pin('U2',num,name,x,y,side,net)
for yy,rr,cc,net,num in [(320,'R2','C11','IF_P','8'),(390,'R3','C12','IF_N','1')]:
 port(70,yy,net,1);wire((70,yy),(140,yy));component(rr,(140,yy),(245,yy));wire((245,yy),(285,yy));component(cc,(285,yy),(385,yy));wire((385,yy),p[num])
wire(p['2'],(400,435));ground(400,452);wire((400,435),(400,452))
wire(p['3'],(500,510));shunt('C34',500,510,580)
wire(p['6'],(600,510));shunt('C13',600,510,580)
port(90,170,'+3V3_A',3);wire((90,170),(325,170));component('R7',(325,170),(425,170));wire((425,170),(820,170))
for num,x in [('5',515),('7',610)]:wire((x,170),p[num]);dot(x,170)
for ref,x in [('C15',710),('C16',820)]:shunt(ref,x,170,222);dot(x,170)
# Output filter. The divider, both capacitors and series resistor are continuous.
wire(p['4'],(735,320));probe(705,320,'TP1')
component('R4',(735,320),(835,320));wire((835,320),(1030,320));dot(880,320);dot(960,320)
shunt('R5',880,320,402);shunt('C32',960,320,470)
component('R18',(1030,320),(1140,320));wire((1140,320),(1360,320));dot(1190,320);shunt('C33',1190,320,470);probe(1280,320,'TP2')
text(910,299,'ENV_DIV',9,color=BLUE)
# Comparator triangle, with numbered power pins and explicit wiring.
poly([(1360,280),(1360,420),(1470,350),(1360,280)])
text(1330,258,'U4 LMV7219M5',12,True,'right');text(1370,324,'+',16);text(1370,384,'−',16)
term('U4','3',(1360,320),'CMP_SIG');text(1348,310,'3',9)
wire((1340,380),(1360,380));term('U4','4',(1340,380),'CMP_THR');text(1348,374,'4',9)
wire((1470,350),(1485,350));term('U4','1',(1485,350),'CMP_OUT');text(1477,339,'1',9)
wire((1395,302),(1395,205),(1510,205));term('U4','5',(1395,302),'+3V3_A');text(1400,292,'5',9);port(1320,205,'+3V3_A',3);wire((1320,205),(1395,205));dot(1395,205);shunt('C17',1510,205,257)
wire((1395,398),(1395,435));term('U4','2',(1395,398),'GND');text(1400,420,'2',9);ground(1395,435)
component('R6',(1485,350),(1570,350));wire((1570,350),(1620,350));port(1620,350,'PULSE_OUT',3,'right');dot(1585,350);shunt('C14',1585,350,440)
text(1510,492,'C14 не устанавливать',10,align='center')
# RSSI branches from the detector output, before the external RC ladder.
wire((705,320),(705,660),(795,660));component('R14',(795,660),(905,660));wire((905,660),(1160,660));dot(980,660);shunt('C21',980,660,730);port(1160,660,'RSSI_HOST',3,'right')
text(795,611,'Медленный RSSI -> GPIO3',13,True,color=BLUE)
# PWM and buffer/amplifier. Explicit negative feedback and divided threshold.
port(70,850,'PWM_HOST',3);wire((70,850),(135,850));component('R8',(135,850),(225,850));wire((225,850),(330,850));dot(270,850);shunt('C18',270,850,925)
component('R9',(330,850),(425,850));wire((425,850),(620,850));dot(480,850);shunt('C19',480,850,925)
poly([(620,810),(620,950),(730,880),(620,810)]);text(605,795,'U3 OPA320AIDBVR',12,True,'right');text(630,854,'+',16);text(630,914,'−',16)
term('U3','3',(620,850),'PWM_F2');text(608,842,'3',9)
wire((600,910),(620,910));term('U3','4',(600,910),'THR_FB');text(608,904,'4',9)
wire((730,880),(820,880));term('U3','1',(750,880),'THR_RAW');text(738,869,'1',9);dot(775,880)
wire((655,832),(655,745));term('U3','5',(655,832),'+3V3_A');text(660,824,'5',9)
port(560,745,'+3V3_A',3);wire((560,745),(750,745));dot(655,745);shunt('C20',750,745,783)
wire((655,928),(655,960));term('U3','2',(655,928),'GND');text(660,950,'2',9);ground(655,960)
wire((600,910),(600,1020),(620,1020));component('R10',(620,1020),(750,1020));wire((750,1020),(775,1020),(775,880));dot(600,1020);shunt('R11',600,1020,1085)
component('R12',(820,880),(920,880));wire((920,880),(1030,880));dot(950,880);shunt('R13',950,880,970)
component('R19',(1030,880),(1135,880));wire((1135,880),(1300,880),(1300,380),(1340,380));dot(1180,880);shunt('C35',1180,880,970)
text(1250,855,'CMP_THR',10,True,'center',BLUE)
note(60,1005,445,'Настройка порога','PWM 20 кГц. THR_RAW ≈ 4.983 × duty; порог на входе U4 вдвое меньше. После изменения PWM ждать 20 мс. GPIO3 используется для оценки фона, а GPIO2 - для импульсов.')
note(1070,1018,530,'Фильтр Rev C','C13 = 10 пФ; C32 = 120 пФ; C33 = 39 пФ. Расчётная полоса около 1.89 МГц. Все номиналы сохранены. На TP2 использовать малоёмкостный щуп; влияние порога на длительность проверять на макете.')
end()

# SHEET 3: power distribution and a physical connector-to-host wiring diagram.
start('3. Питание и подключение к установленной ESP32-S3','Слева - новый приёмник; справа - существующая ModuleBase. R8_MB/R9_MB обозначают уже установленные подтяжки платы.')
text(230,275,'НОВЫЙ ПРИЁМНИК',17,True,color=BLUE)
text(1380,158,'СУЩЕСТВУЮЩАЯ MODULEBASE',15,True,'center',BLUE)
# Connector J2 with visible continuity through contacts.
rect(1050,295,130,460);text(1115,320,'J2  1×7',14,True,'center')
jn=['+5V_IN','GND','SDA_HOST','SCL_HOST','PULSE_OUT','RSSI_HOST','PWM_HOST']
for i,n in enumerate(jn,1):
 yy=350+(i-1)*60
 wire((1030,yy),(1200,yy));term('J2',i,(1030,yy),n)
 c.setStrokeColor(INK);c.circle(1058,H-yy,3,fill=0);c.circle(1172,H-yy,3,fill=0)
 text(1060,yy-13,str(i),10,True);text(1080,yy-13,n,9,True)
wire((1030,350),(150,350),(150,815))
wire((1030,410),(990,410));ground(990,430);wire((990,410),(990,430))
# Both regulators: all inputs, EN, grounds and decoupling wired.
for ref,y,cin,cout,cdec,outnet in [('U5',445,'C22','C23','C24','+3V3_RF'),('U6',760,'C25','C26','C27','+3V3_A')]:
 rect(260,y,190,165);text(355,y+23,ref,14,True,'center');text(355,y+43,'TLV75533PDBVR',11,True,'center')
 ip=pin(ref,'1','IN',260,y+70,'L','+5V_IN');en=pin(ref,'3','EN',260,y+115,'L','+5V_IN')
 op=pin(ref,'5','OUT',450,y+70,'R',outnet);pin(ref,'4','NC',450,y+125,'R','NC');gp=pin(ref,'2','GND',355,y+165,'B','GND');ground(*gp)
 yy=y+70
 wire((150,yy),ip);dot(150,yy);wire((200,yy),(200,y+115),en);dot(200,yy)
 wire((150,yy),(120,yy));shunt(cin,120,yy,yy+75,-1)
 wire(op,(760,yy));port(760,yy,outnet,1 if ref=='U5' else 2,'right')
 for cr,x in [(cout,540),(cdec,680)]:dot(x,yy);shunt(cr,x,yy,yy+80)
# Lower regulator input at y830 needs the main 5 V rail extended.
wire((150,815),(150,830))
# Interface series resistors and cross-sheet signal transitions.
for yy,ref,name in [(470,'R16','TUN_SDA'),(530,'R17','TUN_SCL')]:
 port(845,yy,name,1,'right');wire((845,yy),(900,yy));component(ref,(900,yy),(990,yy));wire((990,yy),(1030,yy))
for yy,n in [(590,'PULSE_OUT'),(650,'RSSI_HOST'),(710,'PWM_HOST')]:port(845,yy,n,2,'right');wire((845,yy),(1030,yy))
# Host power is supplied from the existing 5 V rail; grounds remain common.
port(1610,210,'VCC = 5 V','ModuleBase','right');ports[-1]=(page,1610,210,'+5V_IN')
wire((1610,210),(1220,210),(1220,350),(1200,350))
wire((1200,410),(1230,410));ground(1230,432);wire((1230,410),(1230,432))
rect(1410,415,220,390);text(1520,441,'ESP32-S3',16,True,'center');text(1520,457,'установленная плата',10,align='center')
for yy,name,net in [(470,'GPIO8 / SDA','SDA_HOST'),(530,'GPIO9 / SCL','SCL_HOST'),(590,'GPIO2 / RX','PULSE_OUT'),(650,'GPIO3 / RSSI','RSSI_HOST'),(710,'GPIO48 / PWM','PWM_HOST')]:
 wire((1200,yy),(1410,yy));text(1420,yy+4,name,12);term('HOST',name,(1410,yy),net)
# Existing 3.3 V rail and pull-ups. SCL crosses SDA with a bridge, no joint.
text(1300,252,'3V3_ESP',11,True,color=BLUE);wire((1270,267),(1515,267),(1515,415));term('HOST','3V3',(1515,415),'3V3_ESP')
wire((1270,267),(1270,310));component('R9_MB',(1270,310),(1270,390),value='3.3 kΩ',nodes=['3V3_ESP','SDA_HOST']);wire((1270,390),(1270,470));dot(1270,470)
wire((1340,267),(1340,310));dot(1340,267);component('R8_MB',(1340,310),(1340,390),value='3.3 kΩ',nodes=['3V3_ESP','SCL_HOST'])
wire((1340,390),(1340,462));wire((1340,478),(1340,530));dot(1340,530)
c.setStrokeColor(WIRE);c.setLineWidth(1.15);p=c.beginPath();p.moveTo(1340,H-462);p.curveTo(1352,H-462,1352,H-478,1340,H-478);c.drawPath(p);bridges.append((page,(1340,462),(1340,478)))
text(1530,790,'GPIO уже заняты этими функциями',9,align='center')
note(1070,857,550,'Точки подключения на исходной плате','J7.1 = VCC (5 В); J7.2 = GND; J7.3 = GPIO9; J7.4 = GPIO8. J2 нового модуля имеет собственную нумерацию. Дополнительные подтяжки SDA/SCL на новом модуле не устанавливаются.')
note(1070,973,550,'Отключение прежнего приёмника','Снять старые R37, C50, R42, R28 и C47. PULSE_OUT подключить к GPIO2 после старого R37. Обесточить прежний RF-тракт, сохранив питание остальных узлов. Не соединять выходы двух компараторов.')
text(65,1084,'Выходы LDO: 3.3 В. GND общий. Крестик у вывода 4 LDO означает «не подключать».',11)
end()

# Geometry-based connectivity audit. Collinear wire segments and T endpoints connect;
# simple crossings do not unless there is an explicit endpoint/junction at that location.
def validate():
 refs=set(SOURCE['parts']);assert refs==set(parts)-{'R8_MB','R9_MB'},(refs-set(parts),set(parts)-refs)
 for ref in refs:
  assert parts[ref]['value']==SOURCE['parts'][ref]['value']
  assert sorted(parts[ref]['nodes'])==sorted(SOURCE['parts'][ref]['nodes'])
 points=set()
 for pg,a,b in segments:points.update([(pg,*a),(pg,*b)])
 for t in terminals:points.add(t[:3])
 for p in ports:points.add(p[:3])
 for p in joints:points.add(p)
 for pg,a,b in bridges:points.update([(pg,*a),(pg,*b)])
 parent={p:p for p in points}
 def find(p):
  while parent[p]!=p:parent[p]=parent[parent[p]];p=parent[p]
  return p
 def union(a,b):parent[find(a)]=find(b)
 for pg,a,b in segments:
  contained=[p for p in points if p[0]==pg and ((a[0]==b[0]==p[1] and min(a[1],b[1])<=p[2]<=max(a[1],b[1])) or (a[1]==b[1]==p[2] and min(a[0],b[0])<=p[1]<=max(a[0],b[0])))]
  for pt in contained:union((pg,*a),pt)
 for pg,a,b in bridges:union((pg,*a),(pg,*b))
 named={}
 for pg,x,y,n in ports:
  if n in named:union((pg,x,y),named[n])
  else:named[n]=(pg,x,y)
 groups=defaultdict(list)
 for t in terminals:
  if t[-1]!='NC':groups[find(t[:3])].append(t)
 errors=[]
 expected=defaultdict(set)
 for root,ts in groups.items():
  names={t[-1] for t in ts}
  if len(names)>1:errors.append(('SHORT',[(t[3],t[4],t[-1]) for t in ts]))
  for n in names:expected[n].add(root)
  if len(ts)<2 and next(iter(names)) not in named:errors.append(('OPEN',ts))
 for n,roots in expected.items():
  if len(roots)>1:errors.append(('SPLIT_NET',n,len(roots)))
 # Chip pins must match the original grouped-pin descriptions after expansion.
 def expand(num):return [p.strip() for p in num.split(',')]
 old={}
 for ref,pd in SOURCE['pins'].items():
  for n,info in pd.items():
   for sub in expand(n):old[(ref,sub)]=info['net']
 actual={}
 for pg,x,y,ref,num,n in terminals:
  if ref in SOURCE['pins']:
   for sub in expand(num):actual[(ref,sub)]=n
 assert old==actual,{'missing':list(old.keys()-actual.keys()),'different':[(k,old[k],actual.get(k)) for k in old if old[k]!=actual.get(k)]}
 (ROOT/'tmp/pdfs/connected_connectivity_check.json').write_text(json.dumps({'errors':errors,'source_passives':len(refs),'drawn_terminals':len(terminals),'wire_segments':len(segments),'sheets':page},ensure_ascii=False,indent=2),encoding='utf-8')
 if errors:raise ValueError(json.dumps(errors,ensure_ascii=True,indent=2))
 print(f'Connectivity verified: {len(refs)} passives, {len(terminals)} terminals, {len(segments)} wire segments.')
validate();assert page==3;c.save();print(OUT)
