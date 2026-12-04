from pathlib import Path
import json, csv
from collections import defaultdict
from reportlab.pdfgen import canvas
from reportlab.lib.pagesizes import A2, landscape
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import Paragraph
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.colors import HexColor, white

ROOT=Path(__file__).resolve().parent
OUT=ROOT/'ModuleBase_ESP32P4_RTL2832U_revA.pdf'
W,H=landscape(A2)
for name,file in [('A','arial.ttf'),('AB','arialbd.ttf')]:
    pdfmetrics.registerFont(TTFont(name,'C:/Windows/Fonts/'+file))
c=canvas.Canvas(str(OUT),pagesize=(W,H))
c.setTitle('ModuleBase ESP32-P4-Module 16MB + R820T2 + RTL2832U / Rev A prototype')
page=0; pins=[]; wires=[]; parts={}; p4={}; p4_reserved={}; ports=[]
INK=HexColor('#142936'); GREEN=HexColor('#166353'); GREY=HexColor('#536877'); BLUE=HexColor('#126b92')

def txt(x,y,s,size=11,bold=False,align='left',color=INK):
    c.setFillColor(color);c.setFont('AB' if bold else 'A',size)
    {'left':c.drawString,'center':c.drawCentredString,'right':c.drawRightString}[align](x,H-y,str(s))
def line(a,b,width=1,color=INK):
    c.setStrokeColor(color);c.setLineWidth(width);c.line(a[0],H-a[1],b[0],H-b[1])
def box(x,y,w,h):
    c.setStrokeColor(INK);c.setLineWidth(1);c.rect(x,H-y-h,w,h,fill=0)
def wire(net,*points):
    for a,b in zip(points,points[1:]):
        assert a[0]==b[0] or a[1]==b[1],(net,a,b)
        line(a,b,1.15,GREEN);wires.append((page,net,a,b))
def dot(x,y):
    c.setFillColor(GREEN);c.circle(x,H-y,2.7,fill=1,stroke=0)
def ground(x,y):
    wire('GND',(x,y),(x,y+10))
    for dy,ww in [(10,10),(15,7),(20,3)]:line((x-ww,y+dy),(x+ww,y+dy))
    ports.append((page,'GND',(x,y)))
def port(net,x,y,desc='',align='left'):
    line((x-7,y-5),(x,y),1,GREEN);line((x,y),(x-7,y+5),1,GREEN)
    txt(x,y-11,net,11,True,align,BLUE)
    if desc:txt(x,y+19,desc,9,False,align,GREY)
    ports.append((page,net,(x,y)))
def para(x,y,w,s,size=12):
    p=Paragraph(s,ParagraphStyle('p',fontName='A',fontSize=size,leading=size*1.4,textColor=INK))
    _,hh=p.wrap(w,1000);p.drawOn(c,x,H-y-hh);return hh
def note(x,y,w,title,s):
    txt(x,y,title,14,True,color=BLUE);return para(x,y+14,w,s)
def start(title,sub):
    global page
    page+=1;txt(40,35,'ModuleBase / ADS-B 1090 MHz',13,True,color=BLUE)
    txt(W-40,35,'ESP32-P4-Module 16 MB / Rev A',13,True,'right')
    txt(40,70,title,22,True);txt(40,94,sub,11,color=GREY)
    line((35,108),(W-35,108));box(35,H-61,W-70,34)
    txt(48,H-40,'01.10.2026 | Проект для макета. Не проверен аппаратно; не является разрешением на выпуск PCB.',10)
    txt(W-50,H-40,f'A2 | {page} / 7',11,True,'right')
def end():c.showPage()
def register(ref,num,name,pt,net):
    for pn in str(num).split(','):
        pins.append(dict(ref=ref,pin=pn,name=name,net=net,page=page,x=pt[0],y=pt[1]))
        if ref=='U1':
            assert pn not in p4,('duplicate P4 contact',pn)
            p4[pn]=dict(name=name,net=net,page=page)
def pin(ref,num,name,x,y,side,net):
    dx,dy={'L':(-24,0),'R':(24,0),'T':(0,-24),'B':(0,24)}[side]
    pt=(x+dx,y+dy);line((x,y),pt)
    if side=='L':txt(x+8,y+4,name);txt(x-12,y-6,num,8,align='center')
    elif side=='R':txt(x-8,y+4,name,align='right');txt(x+12,y-6,num,8,align='center')
    elif side=='T':txt(x,y+17,name,9,align='center');txt(x+4,y-9,num,8)
    else:txt(x,y-9,name,9,align='center');txt(x+4,y+17,num,8)
    register(ref,num,name,pt,net)
    if net=='NC':
        line((pt[0]-4,pt[1]-4),(pt[0]+4,pt[1]+4));line((pt[0]-4,pt[1]+4),(pt[0]+4,pt[1]-4))
    return pt
def part(ref,value,a,b,na,nb,kind=None,label=1):
    assert ref not in parts,ref
    parts[ref]=dict(value=value,nets=[na,nb],page=page)
    register(ref,1,'1',a,na);register(ref,2,'2',b,nb)
    kind=kind or ('SW' if ref.startswith('SW') else ref[0]);x=(a[0]+b[0])/2;y=(a[1]+b[1])/2;v=a[0]==b[0]
    assert v or a[1]==b[1]
    if v:
        line(a,(x,y-16));line((x,y+16),b)
        if kind=='C':
            line((x,y-16),(x,y-4));line((x,y+4),(x,y+16));line((x-10,y-4),(x+10,y-4));line((x-10,y+4),(x+10,y+4))
        elif kind=='Y':
            box(x-9,y-9,18,18);line((x-13,y-14),(x+13,y-14));line((x-13,y+14),(x+13,y+14));line((x,y-16),(x,y-14));line((x,y+14),(x,y+16))
        elif kind=='SW':line((x,y-16),(x+12,y+12))
        elif kind=='L':
            path=c.beginPath();path.moveTo(x,H-(y-16))
            for i in range(4):
                yy=y-16+i*8;path.curveTo(x+10,H-yy,x+10,H-(yy+8),x,H-(yy+8))
            c.drawPath(path)
        else:box(x-6,y-16,12,32)
        txt(x+17*label,y-4,ref,10,True,'left' if label==1 else 'right')
        txt(x+17*label,y+13,value,9,align='left' if label==1 else 'right')
    else:
        line(a,(x-19,y));line((x+19,y),b)
        if kind=='C':
            line((x-19,y),(x-4,y));line((x+4,y),(x+19,y));line((x-4,y-10),(x-4,y+10));line((x+4,y-10),(x+4,y+10))
        elif kind=='Y':
            box(x-10,y-9,20,18);line((x-15,y-13),(x-15,y+13));line((x+15,y-13),(x+15,y+13))
            line((x-19,y),(x-15,y));line((x+15,y),(x+19,y))
        elif kind=='L':
            line((x-19,y),(x-16,y));line((x+16,y),(x+19,y));path=c.beginPath();path.moveTo(x-16,H-y)
            for i in range(4):
                xx=x-16+i*8;path.curveTo(xx,H-(y-10),xx+8,H-(y-10),xx+8,H-y)
            c.drawPath(path)
        else:box(x-19,y-6,38,12)
        txt(x,y-17,ref,10,True,'center');txt(x,y+22,value,9,align='center')
def shunt(ref,value,x,y,net,length=70,label=1):
    part(ref,value,(x,y),(x,y+length),net,'GND',label=label);ground(x,y+length);dot(x,y)
def chip(ref,name,x,y,w,h):
    box(x,y,w,h);txt(x+w/2,y+34,ref,14,True,'center');txt(x+w/2,y+52,name,12,True,'center')
def link(ref,num,name,x,y,side,net,ex,ey,desc=''):
    p=pin(ref,num,name,x,y,side,net);wire(net,p,(ex,p[1]),(ex,ey));port(net,ex,ey,desc);return p

# 1. Actual module power, boot, internal radio reservation, direct USB link.
start('1. Модуль P4, запуск, программирование и USB','U1 - один модуль, разделённый на функциональные секции на листах 1, 2, 6 и 7. Числа у выводов - контакты модуля.')
chip('U1','Waveshare ESP32-P4-Module / 16 MB',540,200,510,530)
txt(795,265,'P4 + C6 + PSRAM 32 MB',12,align='center')
p=pin('U1','85,86','ESP_3V3',640,200,'T','+3V3_MAIN');wire('+3V3_MAIN',p,(640,145),(150,145));port('+3V3_MAIN',150,145,'лист 5')
for ref,val,x in [('C101','22u / 6.3V',280),('C102','100n',420)]:shunt(ref,val,x,145,'+3V3_MAIN')
p=pin('U1',84,'VBAT',800,200,'T','+3V3_MAIN');wire('+3V3_MAIN',p,(800,145),(640,145));dot(640,145)
p=pin('U1','1,3,15,33,40,47,52,83','GND',800,730,'B','GND');ground(*p)
p=pin('U1',87,'ESP_EN',540,350,'L','P4_EN');wire('P4_EN',p,(290,350),(190,350));port('+3V3_MAIN',190,270)
part('R101','10k',(190,270),(190,350),'+3V3_MAIN','P4_EN');shunt('C103','1u',290,350,'P4_EN')
part('SW101','RESET / NO',(390,350),(390,440),'P4_EN','GND');wire('P4_EN',(390,350),(290,350));ground(390,440)
p=pin('U1',62,'GPIO35 / BOOT',540,510,'L','P4_BOOT');wire('P4_BOOT',p,(280,510),(190,510))
part('R102','10k',(190,460),(190,510),'+3V3_MAIN','P4_BOOT');port('+3V3_MAIN',190,460)
part('SW102','BOOT / NO',(280,510),(280,580),'P4_BOOT','GND');ground(280,580)
p=pin('U1',63,'GPIO36 / strap',540,590,'L','P4_STRAP');wire('P4_STRAP',p,(410,590));part('R103','10k',(410,650),(410,590),'+3V3_MAIN','P4_STRAP');wire('+3V3_MAIN',(410,650),(410,675),(250,675));port('+3V3_MAIN',250,675)
p=pin('U1',66,'ESP_LDO_VO4',540,680,'L','NC')
txt(65,710,'VO4: не соединять с +3V3_MAIN.',11,True)
txt(65,735,'GPIO39-48 в Rev A не используются.',11)
# USB straight pair to cross-sheet receiver interface, no stubs.
for pn,nam,yy,net,r in [(48,'USB_DM / HS',330,'USB_DM','R104'),(49,'USB_DP / HS',400,'USB_DP','R105')]:
    p=pin('U1',pn,nam,1050,yy,'R',net+'_P4');wire(net+'_P4',p,(1190,yy));part(r,'0R / 0402',(1190,yy),(1280,yy),net+'_P4',net)
    wire(net,(1280,yy),(1530,yy));port(net,1530,yy,'RTL2832U, лист 3','right')
note(1130,490,455,'USB 480 Мбит/с','Внутреннее соединение на PCB: дифференциальная пара 90 Ω, сплошная земля под трассой. Не подключать к контактам USB FS 50/51. R104/R105 - места для отладки; штатно 0 Ω.')
link('U1',80,'GPIO52 / RX_PWR_EN',1050,650,'R','RX_PWR_EN',1510,650,'лист 5')
chip('J101','P4 UART, логика 3.3V',1100,820,460,170)
for pn,nam,yy,net in [(64,'GPIO37 / U0TXD',850,'P4_TX'),(65,'GPIO38 / U0RXD',920,'P4_RX')]:
    box(540,yy-18,340,36);txt(555,yy+4,'U1 '+nam,11)
    p=pin('U1',pn,'',880,yy,'R',net);q=pin('J101',2 if pn==64 else 3,'TX -> адаптер RX' if pn==64 else 'RX <- адаптер TX',1100,yy,'L',net);wire(net,p,q)
q=pin('J101',1,'GND',1480,990,'B','GND');ground(*q)
note(60,850,420,'Обслуживание P4','J101 не подаёт питание от USB-UART адаптера. Для прошивки: удержать BOOT, нажать RESET. Передавать уровни 3,3 В. Flash 16 MB соответствует фотографии пользователя.')
note(60,1040,1460,'Внутренние подключения C6','На схеме модуля V1.1: P4 GPIO14-19 заняты SDIO; GPIO6 связан с C6 GPIO2; GPIO54 управляет C6 CHIP_PU. Эти линии не назначены периферии. GPIO0/1 зарезервированы под установленный кварц 32,768 кГц. Ревизию кристалла P4 по фотографии определить нельзя.')
end()

# 2. Port-to-port wiring; preserve external connector pin numbers where known.
start('2. Существующая периферия и новое назначение GPIO','Все сигналы этого листа - 3,3 В. Питание 5 В на разъёмах не означает допустимость 5 В на входах P4.')
def conn_group(title,x,y,rows,ref):
    # Parallel wires visually join a module section to an actual connector.
    hh=65+len(rows)*33;chip('U1',title,x,y,300,hh);chip(ref,'Разъём',x+600,y,230,hh)
    for i,(pn,gpio,jp,net) in enumerate(rows):
        yy=y+66+i*33
        if pn is None:
            p=(x+445,yy);port(net,*p)
        else:p=pin('U1',pn,gpio,x+300,yy,'R',net)
        q=pin(ref,jp,net,x+600,yy,'L',net);wire(net,p,q)
    return y+hh
conn_group('TFT + touch + microSD',45,150,[(25,'GPIO10',12,'LCD_CS'),(22,'GPIO7',11,'LCD_RST'),(20,'GPIO5',10,'LCD_DC'),(26,'GPIO11',9,'SPI_MOSI'),(27,'GPIO12',8,'SPI_SCK'),(None,'',7,'LCD_LED_3V3'),(28,'GPIO13',6,'SPI_MISO'),(24,'GPIO9',5,'I2C_SCL'),(53,'GPIO26',4,'TOUCH_RST'),(23,'GPIO8',3,'I2C_SDA'),(54,'GPIO27',2,'TOUCH_INT'),(55,'GPIO28',1,'SD_CS'),(None,'',14,'+5V_IN'),(None,'',13,'GND'),(None,'','15,16','GND')],'J11')
# Other signals receive their own direct wire; reused SPI/I2C pins represented by cross-sheet nets.
def ext_group(ref,title,x,y,rows):
    chip(ref,title,x+360,y,390,70+len(rows)*34)
    for i,(jp,net,src) in enumerate(rows):
        yy=y+70+i*34;q=pin(ref,jp,net,x+360,yy,'L',net)
        if isinstance(src,tuple):
            pn,gn=src;box(x,y+52+i*34,170,34);txt(x+6,yy+4,'U1 '+gn,10)
            p=pin('U1',pn,'',x+170,yy,'R',net)
        else:
            p=(x+225,yy)
            if net!='NC':port(net,*p)
        if net=='NC':continue
        if ref=='J12' and jp==3:
            part('R109','22R',p,q,net,net+'_J12');pins[-4]['net']=net+'_J12'
        else:wire(net,p,q)
ext_group('J10','Ethernet SPI / прежний разъём',880,150,[(10,'+5V_IN','лист 5'),(2,'SPI_MISO','слева'),(4,'SPI_MOSI','слева'),(5,'SPI_SCK','слева'),(6,'GND',''),(3,'ETH_CS',(56,'GPIO29')),(8,'ETH_RST',(57,'GPIO30')),(7,'ETH_INT',(58,'GPIO31')),(1,'NC',''),(9,'GND','')])
ext_group('J6','GPS 1',880,595,[(1,'+5V_IN','лист 5'),(2,'GPS1_RX',(29,'GPIO20')),(3,'GPS1_TX',(30,'GPIO21')),(4,'GND','')])
ext_group('J12','GPS 2',880,845,[(1,'+5V_IN','лист 5'),(2,'GND',''),(3,'GPS2_RX',(31,'GPIO22')),(4,'GPS2_TX',(32,'GPIO23')),(5,'GND','')])
# I2C pull-ups and original J7 positioned below TFT.
chip('J7','I²C / барометр',490,815,380,205)
for num,net,yy in [(1,'+5V_IN',870),(2,'GND',910),(3,'I2C_SCL',950),(4,'I2C_SDA',990)]:
    q=pin('J7',num,net,490,yy,'L',net);wire(net,q,(420,yy));port(net,420,yy)
for ref,x,net in [('R106',100,'I2C_SCL'),('R107',280,'I2C_SDA')]:
    part(ref,'3.3k',(x,880),(x,960),'+3V3_MAIN',net);port('+3V3_MAIN',x,880);wire(net,(x,960),(x,1000));port(net,x,1000)
note(45,760,800,'Разъём J11','Нумерация сохранена по ModuleBase. LED (J11.7): питание через R108 на листе 5, как в исходном интерфейсе. Проверить фактическую схему подсветки дисплея; силовую нагрузку от GPIO не питать.')
txt(45,1060,'GPS: RX означает вход P4 от TX приёмника. J12.3: RX подключён через R109=22 Ω.',10)
end()

# 3. RTL2832U, all supply groups and actual low-IF input pins.
start('3. RTL2832U: ПЧ, USB, кварц и питание ядра','U2 - QFN-48 + тепловая площадка 49. I²C тюнера управляется RTL2832U и не соединяется с I²C барометра.')
chip('U2','RTL2832U',610,230,400,580)
for pn,nam,yy,net,ref in [(1,'VIP / I+',330,'IF_P','C301'),(2,'VIN / I-',405,'IF_N','C302')]:
    p=pin('U2',pn,nam,610,yy,'L',net+'_ADC');wire(net+'_ADC',p,(500,yy));part(ref,'100n',(400,yy),(500,yy),net,net+'_ADC');wire(net,(400,yy),(120,yy));port(net,120,yy,'R820T2, лист 4')
# Input Q is unused in low-IF mode: AC grounding, preserving internal bias.
for pn,yy,ref in [(4,480,'C303'),(5,540,'C304')]:
    p=pin('U2',pn,'VQP' if pn==4 else 'VQN',610,yy,'L',f'Q{pn}');wire(f'Q{pn}',p,(450,yy));part(ref,'1n',(350,yy),(450,yy),'GND',f'Q{pn}');ground(350,yy)
p=pin('U2',11,'XI',610,640,'L','RTL_XI');wire('RTL_XI',p,(360,640),(160,640))
p=pin('U2',10,'XO',610,730,'L','RTL_XO');wire('RTL_XO',p,(360,730),(160,730))
part('Y301','28.8 MHz / CL20p',(360,640),(360,730),'RTL_XI','RTL_XO','Y')
part('R301','1M',(480,640),(480,730),'RTL_XI','RTL_XO');dot(480,640);dot(480,730)
part('C305','33p C0G *',(160,640),(70,640),'RTL_XI','GND');ground(70,640)
part('C306','33p C0G *',(160,730),(70,730),'RTL_XO','GND');ground(70,730)
for pn,nam,yy,net in [(41,'HSDM',330,'USB_DM'),(40,'HSDP',405,'USB_DP')]:
    p=pin('U2',pn,nam,1010,yy,'R',net);wire(net,p,(1550,yy));port(net,1550,yy,'P4, лист 1','right')
for pn,yy,net,r,pu in [(16,500,'TUN_SCL','R302','R304'),(17,580,'TUN_SDA','R303','R305')]:
    p=pin('U2',pn,'SCLT' if pn==16 else 'SDAT',1010,yy,'R',net+'_RTL');wire(net+'_RTL',p,(1200,yy))
    part(r,'33R',(1200,yy),(1290,yy),net+'_RTL',net);wire(net,(1290,yy),(1550,yy));port(net,1550,yy,'R820T2, лист 4','right')
    part(pu,'4.7k',(1390,yy-50),(1390,yy),'+3V3_RTL',net);port('+3V3_RTL',1390,yy-50);dot(1390,yy)
p=pin('U2',48,'R12K',1010,670,'R','ADC_RREF');wire('ADC_RREF',p,(1150,670));part('R306','10k / 1%',(1150,670),(1240,670),'ADC_RREF','GND');ground(1240,670)
p=pin('U2',46,'VCMI',1010,750,'R','VCMI');wire('VCMI',p,(1390,750));shunt('C307','100n',1390,750,'VCMI')
# Grouped grounds, core supply, analog supply routing to explicit sheet-5 ports.
p=pin('U2','3,8,39,45,49','GND / EP',805,810,'B','GND');ground(*p)
for pn,name,x,net in [('12,20,28,34','VDD1',680,'+1V2_RTL'),('14,33','VDD3',795,'+3V3_RTL'),('43','VDDA33',915,'+3V3_RTL_A')]:
    p=pin('U2',pn,name,x,230,'T',net);wire(net,p,(x,155));port(net,x,155,'лист 5')
note(60,830,625,'Кварц RTL2832U','* C305/C306 - начальные 33 пФ при CL=20 пФ; учесть паразитную ёмкость и измерить запуск/частоту. R820T2 имеет свой кварц 28,8 МГц на листе 4. Частоты обеих опор задаются драйверу отдельно; единую поправку ppm без проверки не применять.')
# Additional U2 sections carry every remaining physical pin, without implying another IC.
chip('U2','Служебные выводы',60,970,650,105)
for pn,name,x in [(13,'AGC_IF',100),(15,'AGC_RF',185),(9,'TP_CKO',275),('21,22,29,30,31,32,36,37','GPIO',470),(35,'M_ERR',640)]:pin('U2',pn,name,x,1075,'B','NC')
chip('U2','Неиспользуемые входы',840,970,730,105)
for pn,name,x in [(6,'VINR',895),(38,'IRRC',1030)]:
    p=pin('U2',pn,name,x,1075,'B','GND');ground(*p)
for pn,name,x,net,r in [(18,'SCL',1250,'EEP_SCL','R307'),(19,'SDA',1470,'EEP_SDA','R308')]:
    p=pin('U2',pn,name,x,970,'T',net);wire(net,p,(x,905));part(r,'4.7k',(x,850),(x,905),'+3V3_RTL',net);port('+3V3_RTL',x,850)
txt(870,939,'EEPROM не установлена: USB VID/PID по умолчанию; драйвер должен поддерживать плату.',10)
end()

# 4. RF and R820T2: connected normal schematic, revised coupling capacitor.
start('4. Вход 1090 МГц и R820T2','Один разделительный RF-конденсатор C401. Номиналы входного согласования предварительные, для настройки по S11.')
chip('U3','R820T2 / QFN-24 + EP',700,260,350,560)
p=pin('U3',24,'RFIN',700,350,'L','RF_TUN')
chip('U8','TA1090EC',150,285,185,100)
a=pin('U8',2,'IN',150,350,'L','RF_ANT');b=pin('U8',5,'OUT',335,350,'R','RF_SAW');g=pin('U8','1,3,4,6','GND',240,385,'B','GND');ground(*g)
c.setStrokeColor(INK);c.circle(65,H-350,12,fill=0);c.circle(65,H-350,3,fill=0);txt(65,300,'J401',11,True,'center');txt(65,320,'SMA 50R',10,align='center')
register('J401',1,'RF',(77,350),'RF_ANT');wire('RF_ANT',(77,350),a);register('J401',2,'GND',(65,362),'GND');ground(65,362)
wire('RF_SAW',b,(390,350));part('C401','100p C0G 0402 *',(390,350),(480,350),'RF_SAW','RF_MATCH')
wire('RF_MATCH',(480,350),(510,350));part('L401','8.2nH *',(510,350),(600,350),'RF_MATCH','RF_TUN','L');wire('RF_TUN',(600,350),p)
for pn,nam,yy,net in [(6,'SCL',450,'TUN_SCL'),(7,'SDA',505,'TUN_SDA')]:
    p=pin('U3',pn,nam,700,yy,'L',net);wire(net,p,(120,yy));port(net,120,yy,'RTL2832U, лист 3')
for pn,nam,yy,net,ref in [(13,'IF_P',350,'IF_P','R401'),(12,'IF_N',425,'IF_N','R402')]:
    p=pin('U3',pn,nam,1050,yy,'R',net+'_U3');wire(net+'_U3',p,(1140,yy));part(ref,'220R',(1140,yy),(1240,yy),net+'_U3',net);wire(net,(1240,yy),(1560,yy));port(net,1560,yy,'C301/C302, лист 3','right')
for n1,n2,yy,ref,net in [(22,21,530,'L402','TF1'),(20,19,690,'L403','TF2')]:
    a=pin('U3',n1,net+'P',1050,yy,'R',net+'P');b=pin('U3',n2,net+'N',1050,yy+65,'R',net+'N')
    wire(net+'P',a,(1240,yy));wire(net+'N',b,(1240,yy+65));part(ref,'150nH',(1240,yy),(1240,yy+65),net+'P',net+'N','L')
p=pin('U3',8,'XTAL_I',700,615,'L','TUN_XI');wire('TUN_XI',p,(410,615),(210,615))
p=pin('U3',9,'XTAL_O',700,700,'L','TUN_XO');wire('TUN_XO',p,(410,700),(210,700))
part('Y401','28.8 MHz / CL16p',(410,615),(410,700),'TUN_XI','TUN_XO','Y')
part('C402','27p C0G *',(210,615),(120,615),'TUN_XI','GND');ground(120,615)
part('C403','27p C0G *',(210,700),(120,700),'TUN_XO','GND');ground(120,700)
p=pin('U3',14,'IF_AGC',700,775,'L','IF_AGC');wire('IF_AGC',p,(480,775));shunt('C404','100n',480,775,'IF_AGC')
box(1350,825,230,110)
for pn,nam,yy in [(1,'U3 NC',850),(3,'U3 LT',880),(10,'U3 CLK_OUT',910)]:pin('U3',pn,nam,1580,yy,'R','NC')
for pn,nam,x,net in [('2,11,18','VCC',800,'+3V3_RF'),('23','VCC_RF',970,'VCC23')]:
    p=pin('U3',pn,nam,x,260,'T',net);wire(net,p,(x,175))
port('+3V3_RF',800,175,'лист 5');part('R403','10R',(860,175),(930,175),'+3V3_RF','VCC23');wire('+3V3_RF',(800,175),(860,175));wire('VCC23',(930,175),(970,175),(1470,175))
for r,v,x in [('C405','100n',1130),('C406','1u',1320)]:shunt(r,v,x,175,'VCC23')
wire('+3V3_RF',(800,175),(500,175),(80,175))
for r,v,x in [('C407','100n / pin 2',140),('C408','100n / pin 11',300),('C409','100n / pin 18',470)]:shunt(r,v,x,175,'+3V3_RF')
p=pin('U3','16,25','GND / EP',785,820,'B','GND');ground(*p)
for pn,nam,x,net in [(15,'CP',860,'TUN_CP'),(4,'DET1',930,'DET1'),(5,'DET2',995,'DET2')]:
    p=pin('U3',pn,nam,x,820,'B',net);wire(net,p,(x,910))
shunt('C410','330p',860,910,'TUN_CP');wire('TUN_CP',(860,910),(760,910));part('R404','1.8k',(760,910),(670,910),'TUN_CP','CP_RC');shunt('C411','6.8n',670,910,'CP_RC')
shunt('C412','1u',930,910,'DET1');shunt('C413','100n',995,910,'DET2')
# Pin17 is an output, never feed from a supply rail.
box(1240,990,340,60);p=pin('U3',17,'VDD_PLL / internal output',1240,1025,'L','TUN_PLL');wire('TUN_PLL',p,(1150,1025));shunt('C414','100n',1150,1025,'TUN_PLL',40)
note(60,940,540,'Настройка до выпуска PCB','* C401 и L401 проверять совместно с SAW и входом тюнера. C401=100 пФ - стартовый номинал, не доказанное улучшение чувствительности. Ёмкости кварца уточнить по выбранной детали. Входной ESD-узел требует RF-проверки и в Rev A не установлен.')
note(1370,510,240,'Режим SDR','Усиление тюнера задаёт драйвер через RTL2832U. Аналоговая AGC от U2.13 не подключена; использовать режим управления усилением, совместимый с R82xx. ПЧ назначается драйвером (например, 3,57 МГц), а не фиксируется схемой в 5 МГц.')
end()

# 5. All regulator wiring including the RTL integrated buck.
start('5. Питание P4 и отключаемое питание приёмника','Вход: стабилизированные 5 В. Проектный источник 5 В / 3 А; фактический бюджет нагрузки и нагрев уточнить на макете.')
chip('U4','AP63203WU-7 / 3.3V, 2A',260,190,340,205)
p=pin('U4',3,'VIN',260,270,'L','+5V_IN');wire('+5V_IN',p,(100,270),(100,155));port('+5V_IN',100,155,'J501.1')
register('J501',1,'+5V',(100,155),'+5V_IN');register('J501',2,'GND',(100,430),'GND');ground(100,430);txt(100,418,'J501.2',10)
shunt('C501','10u / 10V',160,270,'+5V_IN',40)
p=pin('U4',2,'EN',260,350,'L','+5V_IN');wire('+5V_IN',p,(100,350),(100,270));dot(100,270)
p=pin('U4',4,'GND',430,395,'B','GND');ground(*p)
p=pin('U4',5,'SW',600,280,'R','SW_MAIN');wire('SW_MAIN',p,(705,280));part('L501','3.3uH / Isat >=3A',(705,280),(790,280),'SW_MAIN','+3V3_MAIN','L');wire('+3V3_MAIN',(790,280),(910,280));port('+3V3_MAIN',910,250);wire('+3V3_MAIN',(910,250),(910,280))
p=pin('U4',6,'BST',600,220,'R','BST_MAIN');wire('BST_MAIN',p,(660,220));part('C502','100n',(660,220),(660,280),'BST_MAIN','SW_MAIN');wire('SW_MAIN',(660,280),(705,280));dot(660,280)
p=pin('U4',1,'FB',600,355,'R','+3V3_MAIN');wire('+3V3_MAIN',p,(820,355),(820,280));dot(820,280)
shunt('C503','22u / 6.3V',865,280,'+3V3_MAIN');shunt('C504','22u / 6.3V',945,280,'+3V3_MAIN');wire('+3V3_MAIN',(910,280),(945,280))
chip('U5','TPS2553DBVR',1130,175,340,240)
p=pin('U5',1,'IN',1130,245,'L','+5V_IN');wire('+5V_IN',p,(1040,245));port('+5V_IN',1040,245)
p=pin('U5',3,'EN',1130,335,'L','RX_PWR_EN');wire('RX_PWR_EN',p,(1020,335));port('RX_PWR_EN',1020,335);shunt('R501','100k',1050,335,'RX_PWR_EN')
p=pin('U5',6,'OUT',1470,245,'R','+5V_RX');wire('+5V_RX',p,(1590,245));port('+5V_RX',1590,245,align='right');shunt('C505','10u / 10V',1530,245,'+5V_RX')
p=pin('U5',2,'GND',1240,415,'B','GND');ground(*p)
p=pin('U5',5,'ILIM',1360,415,'B','ILIM');wire('ILIM',p,(1360,455));shunt('R502','49.9k / 1%',1360,455,'ILIM')
pin('U5',4,'FAULT#',1470,355,'R','NC')
shunt('C506','100n',1040,245,'+5V_IN',55,label=-1)
txt(1220,575,'Ограничение тока около 0,5 А; проверить запуск RTL + R820.',10)

def ldo(ref,name,x,y,out,base):
    chip(ref,name,x,y,280,170)
    a=pin(ref,1,'IN',x,y+70,'L','+5V_RX');b=pin(ref,3,'EN',x,y+130,'L','+5V_RX')
    wire('+5V_RX',a,(x-100,y+70),(x-100,y+130),b);port('+5V_RX',x-100,y+70)
    shunt(f'C{base}','1u',x-75,y+70,'+5V_RX',30,label=1)
    p=pin(ref,5,'OUT',x+280,y+70,'R',out);wire(out,p,(x+400,y+70));port(out,x+370,y+45);wire(out,(x+370,y+45),(x+370,y+70))
    shunt(f'C{base+1}','10u',x+350,y+70,out)
    p=pin(ref,2,'GND',x+140,y+170,'B','GND');ground(*p);pin(ref,4,'NC',x+280,y+135,'R','NC')
ldo('U6','TLV75533PDBVR',165,515,'+3V3_RTL',507)
ldo('U7','TLV75533PDBVR',720,515,'+3V3_RF',509)
note(1220,630,385,'Питание RF','При I=100 мА каждый LDO рассеивает примерно 0,17 Вт. Проверить реальные токи и температуру корпуса. Входной источник должен выдерживать пуск и передачу Wi-Fi. Земля общая, без разреза под USB.')

chip('U2','Встроенный преобразователь 1.2V',210,830,420,190)
p=pin('U2','25,26','SW_VDD3',210,900,'L','+3V3_RTL');wire('+3V3_RTL',p,(85,900));port('+3V3_RTL',85,900);shunt('C511','10u',115,900,'+3V3_RTL',40)
p=pin('U2',27,'ENSWREG',210,975,'L','+3V3_RTL');wire('+3V3_RTL',p,(85,975),(85,900));dot(85,900)
p=pin('U2',24,'REG_OUT',630,900,'R','SW_RTL');wire('SW_RTL',p,(690,900));part('L502','10uH / Isat >=0.5A',(690,900),(800,900),'SW_RTL','+1V2_RTL','L');wire('+1V2_RTL',(800,900),(950,900));port('+1V2_RTL',950,900,'лист 3')
p=pin('U2',23,'FB',630,975,'R','+1V2_RTL');wire('+1V2_RTL',p,(835,975),(835,900));dot(835,900);shunt('C512','10u',895,900,'+1V2_RTL')
note(70,770,1000,'Развязка RTL2832U','C513-C516: по 100 нФ у каждого VDD1 (12/20/28/34). C517/C518: по 100 нФ у VDD3 (14/33). Конденсаторы - лист 7; аналоговые ветви - лист 6.')
part('R108','1k *',(1110,930),(1210,930),'+3V3_MAIN','LCD_LED_3V3');port('+3V3_MAIN',1025,930);wire('+3V3_MAIN',(1025,930),(1110,930));wire('LCD_LED_3V3',(1210,930),(1450,930));port('LCD_LED_3V3',1450,930,'J11.7, лист 2')
note(1050,1000,500,'Подсветка','* R108=1 кОм перенесён из исходного интерфейса. Проверить, является ли J11.7 управляющим входом или питанием LED. Для силового LED потребуется отдельный драйвер.')
end()

# 6. Remaining peripherals and analog supply filtering.
start('6. LoRa, RS-485, сервис C6 и развязка RTL','RFM95PW: питание 5 В, логика 3,3 В. MAX3485: питание 3,3 В. Замена MAX485 на MAX3485 исключает 5-вольтовый выход RO на входе P4.')
chip('U11','RFM95PW',410,160,360,325)
for pn,nam,yy,net,src in [(11,'MOSI',235,'SPI_MOSI',None),(10,'MISO',280,'SPI_MISO',None),(12,'SCK',325,'SPI_SCK',None),(13,'NSS',370,'LORA_CS',(59,'GPIO32')),(14,'RESET',415,'LORA_RST',(19,'GPIO4')),(6,'DIO0',460,'LORA_DIO0',(60,'GPIO33'))]:
    q=pin('U11',pn,nam,410,yy,'L',net)
    if src:
        p=pin('U1',src[0],'U1 '+src[1],180,yy,'R',net);box(40,yy-16,140,32)
    else:p=(220,yy);port(net,*p,'лист 2')
    wire(net,p,q)
p=pin('U11',5,'VCC / 5V',680,160,'T','+5V_IN');wire('+5V_IN',p,(680,135),(760,135));port('+5V_IN',760,135)
p=pin('U11','2,16,17','GND / EP',560,485,'B','GND');ground(*p)
p=pin('U11',1,'ANT',770,265,'R','LORA_RF');wire('LORA_RF',p,(880,265));register('J601',1,'RF',(880,265),'LORA_RF');txt(875,245,'J601 SMA',10,True);register('J601',2,'GND',(880,290),'GND');ground(880,290);txt(900,300,'2',9)
pin('U11','3,4,7,8,15','DIO1..5',770,380,'R','NC')
shunt('C601','100n',820,150,'+5V_IN',50);wire('+5V_IN',(760,135),(820,135),(820,150))
shunt('C602','10u',940,150,'+5V_IN',50);wire('+5V_IN',(820,150),(940,150))
p=pin('U11',9,'3V3 OUT',770,450,'R','LORA_3V3_OUT');wire('LORA_3V3_OUT',p,(940,450));shunt('C604','10u',825,450,'LORA_3V3_OUT',40);shunt('C605','100n',940,450,'LORA_3V3_OUT',40)
txt(610,560,'U11.9: только развязка; не соединять с +3V3_MAIN.',10)
# UART RS485 using 3.3V transceiver, original A/B naming preserved.
chip('U10','MAX3485ESA+ / 3.3V',1180,200,260,300)
for pn,nam,yy,net,mp,gpio in [(1,'RO',290,'RS485_RX',17,'GPIO2'),(4,'DI',350,'RS485_TX',18,'GPIO3'),('2,3','RE# + DE',420,'RS485_DE',81,'GPIO53')]:
    q=pin('U10',pn,nam,1180,yy,'L',net);p=pin('U1',mp,'U1 '+gpio,990,yy,'R',net);wire(net,p,q)
p=pin('U10',8,'VCC',1300,200,'T','+3V3_MAIN');wire('+3V3_MAIN',p,(1300,140));port('+3V3_MAIN',1300,140);shunt('C603','100n',1440,140,'+3V3_MAIN');wire('+3V3_MAIN',(1300,140),(1440,140))
p=pin('U10',5,'GND',1300,500,'B','GND');ground(*p)
for pn,nam,yy,net,jp in [(6,'A',300,'RS485_A',1),(7,'B',380,'RS485_B',2)]:
    p=pin('U10',pn,nam,1440,yy,'R',net);wire(net,p,(1600,yy));register('J9',jp,nam,(1600,yy),net);txt(1600,yy-12,'J9.'+str(jp),10,True,align='right')
part('R601','120R / DNP',(1510,300),(1510,380),'RS485_A','RS485_B');dot(1510,300);dot(1510,380)
shunt('R602','100k',1090,420,'RS485_DE')
note(1060,555,560,'Линия RS-485','R601 устанавливать только на конце линии. Внешнее смещение A/B предусмотреть в одном узле сети. В Rev A не показана защита внешних портов от ESD/перенапряжений; её нужно добавить перед выпуском PCB.')
# Module C6 service exposed pins; no external RF ANT route until actual IPEX jumper checked.
chip('U1','Сервис встроенного C6',70,620,470,220)
for pn,nam,yy,net,jp in [(4,'C6_U0RXD',700,'C6_RX',3),(5,'C6_U0TXD',760,'C6_TX',2)]:
    p=pin('U1',pn,nam,540,yy,'R',net);wire(net,p,(745,yy));register('J602',jp,nam,(745,yy),net);txt(750,yy+5,'J602.'+str(jp),10)
register('J602',1,'GND',(745,815),'GND');ground(745,815);txt(760,822,'J602.1',10)
p=pin('U1',9,'C6_GPIO9 / BOOT',70,720,'L','C6_BOOT');wire('C6_BOOT',p,(35,720),(35,875),(220,875));part('SW601','C6 BOOT / NO',(220,875),(220,945),'C6_BOOT','GND');ground(220,945)
p=pin('U1',10,'C6_GPIO8 / strap',400,620,'T','C6_STRAP');wire('C6_STRAP',p,(400,570));part('R603','10k',(400,520),(400,570),'+3V3_MAIN','C6_STRAP');port('+3V3_MAIN',400,520)
note(335,865,600,'Антенна 2,4 ГГц','Использовать установленный IPEX модуля; проверить положение RF-перемычки по плате. Контакт 2 LNA_OUT не соединять с антенной ADS-B. GPIO54 P4 управляет сбросом C6 внутри модуля, внешний RESET C6 выполняется программно.')
# RTL analog supplies: grouped sections with direct filtering and caps.
for idx,pn,nam,rail,base,x,y in [(1,'44,47','VDDA','+1V2_RTL',610,1050,725),(2,'7','VDDPLL','+1V2_RTL',613,1050,850),(3,'42','UVDDA','+1V2_RTL',616,1050,975)]:
    out='RTL_A'+str(idx);port(rail,x,y-30);wire(rail,(x,y-30),(x,y));part('FB60'+str(idx),'120R@100MHz',(x,y),(x+110,y),rail,out,'L');wire(out,(x+110,y),(x+420,y))
    shunt('C'+str(base),'2.2u',x+165,y,out,45);shunt('C'+str(base+1),'100n',x+315,y,out,45)
    q=pin('U2',pn,'U2 '+nam,x+485,y,'L',out);wire(out,(x+420,y),q)
    if idx==1:shunt('C'+str(base+2),'100n',x+400,y,out,45)
port('+3V3_RTL',70,1000);wire('+3V3_RTL',(70,1000),(70,1030));part('FB604','120R@100MHz',(70,1030),(180,1030),'+3V3_RTL','+3V3_RTL_A','L');wire('+3V3_RTL_A',(180,1030),(600,1030));port('+3V3_RTL_A',600,1030,'U2.43, лист 3')
shunt('C619','2.2u',270,1030,'+3V3_RTL_A',45);shunt('C620','100n',440,1030,'+3V3_RTL_A',45)
txt(700,1040,'FB: DCR <=0.3R, ток >=0.3A.',10)
end()

# 7. Local decoupling, defined boot states and engineering handoff notes.
start('7. Развязка, кнопки и условия проверки','Эта версия задаёт электрические соединения прототипа. Исходники генератора и список цепей сохраняются рядом с PDF.')
for i in range(4):
    x=90+i*180;port('+1V2_RTL',x,170);shunt('C'+str(513+i),'100n / U2.'+str([12,20,28,34][i]),x,170,'+1V2_RTL')
for i in range(2):
    x=850+i*205;port('+3V3_RTL',x,170);shunt('C'+str(517+i),'100n / U2.'+str([14,33][i]),x,170,'+3V3_RTL')
txt(70,285,'Конденсаторы располагать у соответствующих выводов U2; соединения питания - листы 3 и 5.',11)
for i,(net,r) in enumerate([('LCD_CS','R701'),('SD_CS','R702'),('ETH_CS','R703'),('LORA_CS','R704')]):
    x=100+i*225;port('+3V3_MAIN',x,335);part(r,'10k',(x,335),(x,405),'+3V3_MAIN',net);wire(net,(x,405),(x,440));port(net,x,440,'листы 2/6')
for pn,gpio,net,x in [(77,'GPIO49','BTN_SOS',1130),(78,'GPIO50','BTN_USER',1450)]:
    p=pin('U1',pn,'U1 '+gpio,x,355,'T',net);wire(net,p,(x,300),(x+130,300));part('R'+str(pn+630),'10k',(x+130,250),(x+130,300),'+3V3_MAIN',net);port('+3V3_MAIN',x+130,250)
    part('SW'+str(pn+630),'NO',(x+130,300),(x+130,380),net,'GND');ground(x+130,380)
note(55,490,745,'Что подтверждено документами','Использован Waveshare ESP32-P4-Module 16 MB, схема производителя V1.1. USB HS - контакты модуля 48/49. Питание - 3,3 В. GPIO6 и GPIO54 имеют внутренние связи с C6; GPIO14-19 - SDIO. По фото не определяется ревизия кристалла P4: сверить esptool chip-id и выбрать совместимый ESP-IDF до переноса приложения.')
note(870,490,745,'Что требуется от прошивки','P4 принимает USB I/Q, вычисляет огибающую и декодирует ADS-B. ПЧ R820T2 и DDC RTL2832U должны совпадать. Сначала RX_PWR_EN=0, затем запуск USB Host и питание приёмника по процедуре драйвера. C6 работает через ESP-Hosted. Текущий драйвер захвата импульсов GPIO2 из S3 не переносится как источник ADS-B.')
note(55,670,745,'Проверки макета','1. Напряжения +3V3_MAIN, +3V3_RF, +3V3_RTL, +1V2_RTL; запуск, пульсации и нагрев. 2. Обе опоры 28,8 МГц. 3. Определение USB на High Speed, тюнера и корректного VID/PID. 4. Непрерывный поток 2,0 и 2,4 MS/s с контролем потерь. 5. Декодирование ADS-B одновременно с TFT, LoRa, GPS и Wi-Fi. 6. Измерить чувствительность, подавление помех и согласование входа.')
note(870,670,745,'Открытые аппаратные вопросы','RF-номиналы C401/L401 и нагрузочные ёмкости кварцев - стартовые. Проверить совместимость выбранной партии RTL2832U и R820T2 с драйвером. Уточнить питание/подсветку конкретного TFT и уровни GPS/Ethernet. Добавить ESD-защиту внешних разъёмов. GPIO39-48 не задействованы; VO4 нельзя напрямую соединять с шиной 3,3 В.')
used=set(map(int,p4))
unused=sorted(set(range(1,89))-used)
txt(55,865,'Оставшиеся контакты U1 без внешнего подключения:',12,True)
para(55,880,1550,', '.join(map(str,unused))+'. Контакт 2 - RF 2,4 ГГц; 16/88 - кварц LP; 50/51 - USB FS; 67-76 - домен VO4. Неиспользуемые входы настроить в безопасное состояние средствами SDK.',11)
txt(55,952,'Источники и пределы проверки',12,True)
for i,s in enumerate([
    'Waveshare: files.waveshare.com/wiki/ESP32-P4-Module/ESP32-P4-Module-datasheet.pdf (схема V1.1); фото пользователя: Flash 16MB.',
    'Realtek RTL2832U, Rev 1.4, таблица выводов и рис. 9: www.rlocman.ru/i/File/2025/11/03/Data_rtl2832u.pdf.',
    'Rafael R820T datasheet + исходная плата emeb/r820t2: распиновка и стартовая обвязка; RF-валидация R820T2 обязательна.',
    'HopeRF RFM95PW Rev1.1 (питание 5 В, выводы 5/6/10/12); Diodes AP63203; TI TPS2553 / TLV75533; исходная ModuleBase_26_09_10_03.PDF: внешняя периферия и разъёмы.',
    'Проверка PDF и списка цепей не заменяет ERC в САПР, SI/RF-проверку и испытания устройства. Драйвер: github.com/hardcoreerik/esp-rtl-sdr.'
]):txt(55,979+i*22,s,10)
end()

# Inspect electrical completeness of drawn terminals, not merely PDF appearance.
def on_seg(pt,a,b):
    return ((a[0]==b[0]==pt[0] and min(a[1],b[1])<=pt[1]<=max(a[1],b[1])) or
            (a[1]==b[1]==pt[1] and min(a[0],b[0])<=pt[0]<=max(a[0],b[0])))
errors=[]
for p in pins:
    if p['net']=='NC':continue
    point=(p['x'],p['y'])
    joined_part=any(q is not p and q['page']==p['page'] and q['net']==p['net'] and (q['x'],q['y'])==point for q in pins)
    if not joined_part and not any(pg==p['page'] and net==p['net'] and on_seg(point,a,b) for pg,net,a,b in wires) and not any(pg==p['page'] and net==p['net'] and point==pt for pg,net,pt in ports):
        errors.append('UNCONNECTED '+p['ref']+'.'+p['pin']+' '+p['net'])
for p in pins:
    if p['net']=='NC':continue
    pt=(p['x'],p['y'])
    for pg,net,a,b in wires:
        if pg==p['page'] and net!=p['net'] and on_seg(pt,a,b):
            errors.append('CROSS_NET_TERMINAL '+p['ref']+'.'+p['pin']+' '+p['net']+' / '+net)
for i,(pg,net,a,b) in enumerate(wires):
    if a==b:continue
    for pg2,net2,c1,d in wires[i+1:]:
        if pg!=pg2 or net==net2 or c1==d:continue
        if any(on_seg(pt,c1,d) for pt in [a,b]) or any(on_seg(pt,a,b) for pt in [c1,d]):
            errors.append('CROSS_NET_WIRE sheet '+str(pg)+' '+net+' / '+net2+' '+str((a,b,c1,d)))
by_device=defaultdict(dict)
for p in pins:
    key=p['pin']
    if key in by_device[p['ref']]:errors.append('DUPLICATE '+p['ref']+'.'+key)
    by_device[p['ref']][key]=p['net']
assert set(map(int,by_device['U2']))==set(range(1,50)),('RTL2832U missing pins',set(range(1,50))-set(map(int,by_device['U2'])))
assert set(map(int,by_device['U11']))==set(range(1,18))
assert by_device['U11']['5']=='+5V_IN' and by_device['U11']['9']=='LORA_3V3_OUT'
assert by_device['U11']['10']=='SPI_MISO' and by_device['U11']['12']=='SPI_SCK'
assert set(map(int,by_device['U3']))==set(range(1,26)),('R820T2 missing pins',set(range(1,26))-set(map(int,by_device['U3'])))
for n in [6,54]:
    assert all(p['name']!='GPIO'+str(n) for p in pins if p['ref']=='U1')
assert by_device['U1']['48']=='USB_DM_P4' and by_device['U1']['49']=='USB_DP_P4'
assert page==7,page
check=dict(pages=page,terminals=len(pins),wire_segments=len(wires),passive_parts=len(parts),errors=errors,
           scope='Endpoint connectivity, physical-pin uniqueness and cross-net terminal/T-junction checks. Not a full CAD ERC, layout validation, or hardware test.')
(ROOT/'ModuleBase_ESP32P4_RTL2832U_revA_check.json').write_text(json.dumps(check,indent=2,ensure_ascii=False),encoding='utf-8')
if errors:raise RuntimeError('\n'.join(errors))
c.save()
netlist=dict(revision='P4 Rev A prototype',module='Waveshare ESP32-P4-Module 16MB',pins=pins,parts=parts,wires=wires,unused_module_contacts=unused,
             sources=['https://files.waveshare.com/wiki/ESP32-P4-Module/ESP32-P4-Module-datasheet.pdf','https://www.rlocman.ru/i/File/2025/11/03/Data_rtl2832u.pdf'])
(ROOT/'ModuleBase_ESP32P4_RTL2832U_revA_connections.json').write_text(json.dumps(netlist,indent=2,ensure_ascii=False),encoding='utf-8')
with (ROOT/'ModuleBase_ESP32P4_RTL2832U_revA_pins.csv').open('w',encoding='utf-8-sig',newline='') as f:
    w=csv.writer(f,delimiter=';');w.writerow(['Device','Physical pin','Function','Net','Sheet'])
    for p in pins:
        if p['ref'] in ('U1','U2','U3'):w.writerow([p['ref'],p['pin'],p['name'],p['net'],p['page']])
print(json.dumps(check,ensure_ascii=True))
print(str(OUT))

