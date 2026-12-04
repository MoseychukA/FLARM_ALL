from pathlib import Path
import json, math
from reportlab.pdfgen import canvas
from reportlab.lib.pagesizes import A3, landscape
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib.colors import HexColor, white
from reportlab.platypus import Paragraph
from reportlab.lib.styles import ParagraphStyle

ROOT=Path(__file__).resolve().parent
OUT=ROOT/'ADSB_R820T2_ModuleBase_revB.pdf'
OUT.parent.mkdir(parents=True,exist_ok=True)
pdfmetrics.registerFont(TTFont('Arial','C:/Windows/Fonts/arial.ttf'))
pdfmetrics.registerFont(TTFont('ArialB','C:/Windows/Fonts/arialbd.ttf'))
W,H=landscape(A3)
c=canvas.Canvas(str(OUT),pagesize=(W,H))
c.setTitle('ADS-B 1090 MHz | R820T2 + AD8310 + LMV7219 | ModuleBase | Rev B')
c.setAuthor('Engineering concept prepared with Codex')
INK=HexColor('#172C3B'); BLUE=HexColor('#126279'); GREY=HexColor('#59707D'); LIGHT=HexColor('#EDF3F5')
parts={}; pins={}; page=0

def text(x,y,s,size=10,bold=False,color=INK,align='left'):
    c.setFillColor(color); c.setFont('ArialB' if bold else 'Arial',size)
    {'left':c.drawString,'center':c.drawCentredString,'right':c.drawRightString}[align](x,H-y,s)
def line(x1,y1,x2,y2,width=.8,color=INK):
    c.setStrokeColor(color); c.setLineWidth(width); c.line(x1,H-y1,x2,H-y2)
def poly(points,width=.8):
    for a,b in zip(points,points[1:]):line(*a,*b,width)
def box(x,y,w,h,fill=None):
    c.setStrokeColor(INK);c.setLineWidth(.8);c.setFillColor(fill or white);c.rect(x,H-y-h,w,h,fill=bool(fill),stroke=1)
def dot(x,y):
    c.setFillColor(INK);c.circle(x,H-y,2,fill=1,stroke=0)
def nc(x,y):
    line(x-3,y-3,x+3,y+3);line(x-3,y+3,x+3,y-3)
def gnd(x,y):
    line(x,y,x,y+8);line(x-9,y+8,x+9,y+8);line(x-6,y+12,x+6,y+12);line(x-3,y+16,x+3,y+16)
def net(x,y,s,side='left'):
    text(x,y-5,s,9,True,BLUE,align='right' if side=='left' else 'left')
def para(x,y,w,s,size=11,leading=16):
    p=Paragraph(s,ParagraphStyle('p',fontName='Arial',fontSize=size,leading=leading,textColor=INK))
    pw,ph=p.wrap(w,1000);p.drawOn(c,x,H-y-ph);return ph
def section(x,y,s):text(x,y,s,13,True,BLUE)
def register(ref,value,a,b,kind=''):
    assert ref not in parts,ref
    parts[ref]={'value':value,'nodes':[a,b],'kind':kind,'sheet':page}
def comp(x,y,ref,val,a,b,kind='R',length=96,labels=True):
    register(ref,val,a,b,kind)
    if labels:net(x,y,a);net(x+length,y,b,'right')
    mid=x+length/2
    line(x,y,mid-17,y);line(mid+17,y,x+length,y)
    if kind=='C':
        line(mid-17,y,mid-4,y);line(mid+4,y,mid+17,y)
        line(mid-4,y-10,mid-4,y+10);line(mid+4,y-10,mid+4,y+10)
    elif kind=='L':
        for i in range(4):
            xx=mid-16+i*8;c.setStrokeColor(INK);c.arc(xx,H-y-4,xx+8,H-y+4,0,180)
    elif kind=='Y':
        box(mid-9,y-12,18,24);line(mid-15,y-12,mid-15,y+12);line(mid+15,y-12,mid+15,y+12)
        line(mid-17,y,mid-15,y);line(mid+15,y,mid+17,y)
    else:box(mid-17,y-5,34,10)
    text(mid,y-24 if kind=='Y' else y-17,ref,9.5,True,align='center');text(mid,y+26 if kind=='Y' else y+17,val,9.5,align='center')
def shunt(x,y,ref,val,a,kind='C',height=64):
    register(ref,val,a,'GND',kind);mid=y+height/2
    line(x,y,x,mid-12);line(x,mid+12,x,y+height)
    if kind=='C':line(x-10,mid-3,x+10,mid-3);line(x-10,mid+3,x+10,mid+3);line(x,mid-12,x,mid-3);line(x,mid+3,x,mid+12)
    else:box(x-5,mid-12,10,24)
    text(x+15,mid-4,ref,9,True);text(x+15,mid+10,val,9);gnd(x,y+height)
def chip(x,y,w,ref,value,left,right,step=27):
    h=65+max(len(left),len(right))*step
    box(x,y,w,h,LIGHT);text(x+w/2,y+22,ref,13,True,align='center');text(x+w/2,y+40,value,11,True,align='center')
    pp={};pins[ref]={}
    for side,arr in [('L',left),('R',right)]:
        for i,(num,name,n) in enumerate(arr):
            yy=y+65+i*step;xx=x if side=='L' else x+w;end=xx-22 if side=='L' else xx+22
            line(xx,yy,end,yy)
            text(xx+8 if side=='L' else xx-8,yy+3,name,9,align='left' if side=='L' else 'right')
            text((xx+end)/2,yy-5,str(num),7,align='center')
            if n=='NC':nc(end,yy)
            elif n:net(end-4 if side=='L' else end+4,yy,n,'left' if side=='L' else 'right')
            pp[str(num)]=(end,yy);pins[ref][str(num)]={'name':name,'net':n}
    return pp
def wirepin(pp,p,netname): pins[pp[0]][str(p)]['net']=netname
def begin(title,subtitle):
    global page
    page+=1
    text(34,36,'ADS-B / 1090 МГц',12,True,BLUE);text(W-34,36,'ПРИНЦИПИАЛЬНАЯ СХЕМА • REV B',10,True,align='right')
    text(34,68,title,22,True);text(34,89,subtitle,10,color=GREY)
    line(34,102,W-34,102,1.2,BLUE)
    line(34,H-43,W-34,H-43,.6,GREY)
    text(34,H-25,'01.10.2026 | Схема прототипа. Требуются настройка ПЧ, проверка согласования и испытания приёмника.',9,color=GREY)
    text(W-34,H-25,f'{page} / 7',10,True,align='right')
def end():c.showPage()
def note(x,y,w,title,body):
    section(x,y,title);return para(x,y+12,w,body,10,14)

def table(x,y,width,rows,cols,rowh=29,size=10):
    for i,row in enumerate(rows):
        yy=y+i*rowh
        if i==0:
            c.setFillColor(LIGHT);c.rect(x,H-yy-rowh,width,rowh,fill=1,stroke=0)
        line(x,yy+rowh,x+width,yy+rowh,.35,GREY)
        for j,s in enumerate(row):text(x+cols[j]+7,yy+19,s,size,i==0)

# 1. Explicit host interface and removal points.
begin('01. Замена приёмника ModuleBase','Основание: ModuleBase_26_09_10_03.PDF. Питание 5 В и использование общей I²C подтверждены заказчиком.')
section(40,133,'Приём и управление без дополнительных GPIO')
blocks=[(40,190,145,'J1 / SAW','1090 МГц'),(220,190,165,'U1 R820T2','ПЧ 5 МГц'),(420,190,170,'U2 AD8310','Огибающая'),(625,190,185,'U4 LMV7219','Импульсы 3.3 В'),(850,190,295,'ESP32-S3 ModuleBase','GPIO2: прежний вход')]
for x,y,w,a,b in blocks:
    box(x,y,w,75,LIGHT);text(x+w/2,y+28,a,12,True,align='center');text(x+w/2,y+53,b,11,align='center')
for a,b in [(185,220),(385,420),(590,625),(810,850)]:line(a,227,b,227,1.3);poly([(b-6,223),(b,227),(b-6,231)])
text(300,165,'GPIO8 SDA / GPIO9 SCL: настройка U1',11,True,BLUE)
text(660,291,'GPIO48 PWM -> фильтр -> порог U4',11,True,BLUE)
text(425,314,'U2 -> фильтр RSSI -> GPIO3',11,True,BLUE)
table(40,342,1105,[
 ('J2 модуля','Цепь','Подключение к ModuleBase','Назначение'),
 ('1','+5V_IN','VCC, в том числе J7.1','Питание нового приёмника'),
 ('2','GND','GND, в том числе J7.2','Общая земля'),
 ('3','SDA_HOST','GPIO8, J7.4','I²C SDA, логика 3.3 В'),
 ('4','SCL_HOST','GPIO9, J7.3','I²C SCL, логика 3.3 В'),
 ('5','PULSE_OUT','GPIO2 / OUT1','Цифровые импульсы, активный высокий'),
 ('6','RSSI_HOST','GPIO3 / RSSI','Медленная аналоговая огибающая'),
 ('7','PWM_HOST','GPIO48 / PWM','Порог: прежний PWM 20 кГц'),
 ],[0,110,280,675],30,11)
pins['J2']={str(i):{'name':n,'net':n} for i,n in enumerate(['+5V_IN','GND','SDA_HOST','SCL_HOST','PULSE_OUT','RSSI_HOST','PWM_HOST'],1)}
note(40,618,530,'Подключение вместо старого тракта','Разорвать старую связь U17 -> R37 -> GPIO2: снять R37. Снять C50 (220 пФ), R42 (старый RSSI) и R28 (старый PWM). Новый PULSE_OUT подключить к площадке R37 со стороны GPIO2; RSSI_HOST - к GPIO3, PWM_HOST - к GPIO48. Старый C47 снять: фильтр RSSI установлен на новом модуле.')
note(620,618,525,'Условия замены','Обесточить прежний RF-тракт, не отключая питание ESP32-S3 и остальных узлов. Не соединять выходы двух компараторов. GPIO2 получает пороговую огибающую PPM; декодирование ADS-B остаётся в ESP32-S3. AD9280 и отдельный контроллер не используются. Старый Rev A этой заменой не является.')
para(40,744,1100,'J2 - новый 7-контактный разъём, его нумерация не совпадает с J7 ModuleBase. GND на всех листах соединён. Одинаковые имена цепей означают электрическое соединение.',10,14)
end()

# 2. Tuner support. Net labels are intentional electrical connections.
begin('02. R820T2 и входной фильтр 1090 МГц','Обвязка тюнера основана на открытом проекте emeb/r820t2. Номиналы согласования требуют проверки на выбранной плате.')
chip(158,130,218,'U1','R820T2 / QFN-24 + EP',[
 ('24','RF_IN','RF_IN'),('6','SCL','TUN_SCL'),('7','SDA','TUN_SDA'),('8','XTAL_I','XTAL_I'),('9','XTAL_O','XTAL_O'),
 ('4','DET1','DET1'),('5','DET2','DET2'),('15','CP','CP'),('14','IF_AGC','IF_AGC'),('1','NC','NC'),('3','LT','NC'),('10','CLK_OUT','NC')],[
 ('13','IF_P','IF_P'),('12','IF_N','IF_N'),('22','TF1P','TF1P'),('21','TF1N','TF1N'),('20','TF2P','TF2P'),('19','TF2N','TF2N'),
 ('2,11,18','VCC','+3V3_RF'),('23','VCC','VCC23'),('17','VDD_PLL','VDD_PLL'),('16,EP','GND','GND')],step=25)
chip(580,123,225,'U7','TA1090EC / SAW 50 Ω',[('2','IN (B)','RF_J1'),('1,3,4,6','GND (A,C,D,F)','GND')],[('5','OUT (E)','RF_SAW')],step=25)
box(895,133,230,90);text(910,157,'J1 SMA, вход 50 Ω',12,True);text(910,182,'Центр: RF_J1',11);text(910,204,'Корпус: GND',11)
pins['J1']={'1':{'name':'CENTER','net':'RF_J1'},'2':{'name':'SHELL','net':'GND'}}
comp(590,287,'C1','10 nF / RF','RF_SAW','RF_AC','C')
comp(925,287,'C2','330 pF / C0G','RF_AC','RF_MATCH','C')
comp(590,368,'L1','8.2 nH / RF','RF_MATCH','RF_IN','L')
comp(925,368,'L2','150 nH / RF','TF1P','TF1N','L')
comp(925,450,'L3','150 nH / RF','TF2P','TF2N','L')
section(525,505,'PLL / детекторы')
for x,ref,val,n in [(565,'C3','1 µF','DET1'),(738,'C4','100 nF','DET2'),(908,'C5','100 nF','VDD_PLL'),(1080,'C6','330 pF','CP')]:
    net(x,535,n,'right');shunt(x,535,ref,val,n,height=52)
comp(590,669,'R1','1.8 kΩ','CP','CP_FILT')
net(815,655,'CP_FILT','right');shunt(815,655,'C7','6.8 nF','CP_FILT',height=52)
net(1030,655,'IF_AGC','right');shunt(1030,655,'C8','100 nF','IF_AGC',height=52)
section(40,553,'Кварц 28.8 МГц')
comp(120,602,'Y1','28.8 MHz, CL=16 pF','XTAL_I','XTAL_O','Y',length=145)
net(82,660,'XTAL_I','right');shunt(82,660,'C9','27 pF*','XTAL_I',height=45)
net(272,660,'XTAL_O','right');shunt(272,660,'C10','27 pF*','XTAL_O',height=45)
para(40,736,440,'* Подбор по кварцу и паразитным ёмкостям. Для 4-pad кварца: 1/3 - сигнал, 2/4 - GND. Проверить корпус выбранного изделия.',9,12)
para(525,744,610,'VDD_PLL - выход внутреннего стабилизатора: внешнее питание не подавать. EP припаять к GND. IF_AGC: ручной VGA; внешняя AGC отключена. Питание и I²C - лист 5.',10,14)
end()

# 3. Envelope and logic output.
begin('03. Детектор и выход импульсов GPIO2','ПЧ поступает дифференциально. GPIO2 получает активные высокие импульсы; параллельного АЦП нет.')
p=chip(390,160,205,'U2','AD8310ARMZ / MSOP-8',[
 ('8','INHI',''),('1','INLO',''),('3','OFLT','NC'),('2','COMM','GND')],[
 ('4','VOUT','DET_OUT'),('6','BFIN','BFIN'),('5','VPOS','+3V3_DET'),('7','ENBL','+3V3_DET')],step=46)
comp(100,225,'R2','220 Ω','IF_P','IFP_R',length=90)
comp(237,225,'C11','10 nF','IFP_R','INHI','C',length=108,labels=False);line(190,225,237,225);line(345,225,*p['8'])
comp(100,271,'R3','220 Ω','IF_N','IFN_R',length=90)
comp(237,271,'C12','10 nF','IFN_R','INLO','C',length=108,labels=False);line(190,271,237,271);line(345,271,*p['1'])
pins['U2']['8']['net']='INHI';pins['U2']['1']['net']='INLO'
comp(835,170,'R4','499 Ω / 1%','DET_OUT','CMP_SIG',length=105)
net(1040,170,'CMP_SIG','right');shunt(1040,170,'R5','499 Ω / 1%','CMP_SIG','R',height=65)
chip(805,315,210,'U4','LMV7219M5 / SOT-23-5',[('3','+IN','CMP_SIG'),('4','-IN','CMP_THR'),('2','GND','GND')],[('1','OUT','CMP_OUT'),('5','VCC','+3V3_A')],step=31)
comp(865,530,'R6','33 Ω','CMP_OUT','PULSE_OUT')
net(1070,520,'PULSE_OUT','right');shunt(1070,520,'C14','DNP / 22 pF','PULSE_OUT',height=55)
text(807,594,'R6 у U4; C14 по умолчанию не устанавливать.',9)
net(410,457,'BFIN','right');shunt(410,457,'C13','22 pF* / C0G','BFIN',height=56)
comp(150,478,'R7','4.7 Ω','+3V3_A','+3V3_DET')
for x,ref,val,n in [(100,'C15','100 nF','+3V3_DET'),(275,'C16','1 µF','+3V3_DET'),(530,'C17','100 nF','+3V3_A')]:
    net(x,569,n,'right');shunt(x,569,ref,val,n,height=50)
text(480,652,'C17 у U4.5',9)
note(40,685,525,'Согласование и полоса','R2/R3 - стартовая развязка, вход AD8310 дифференциальный около 1.1 кΩ; 50 Ω поперёк IF не ставить. C13 задаёт ориентировочно 2.2 МГц; подбор 10...33 пФ по остаточной ПЧ и форме импульсов 0.5 мкс. OFLT оставлен открытым для ПЧ 5 МГц.')
note(620,647,525,'Уровни компаратора','CMP_SIG = 0.5 × DET_OUT. При DET_OUT до 2.6 В на входе U4 до 1.3 В. Порог также делится пополам (лист 4). Это укладывает оба входа в допустимый синфазный диапазон LMV7219 при 3.3 В. Гистерезис около 7 мВ тип., эквивалентно 14 мВ на DET_OUT; учитывать при настройке чувствительности.')
para(620,746,520,'TP1: DET_OUT; TP2: CMP_SIG; TP3: PULSE_OUT. Прямое подключение IF или AD8310 к GPIO2 недопустимо.',10,14)
end()

# 4. Existing PWM scaling and ADC RSSI.
begin('04. Порог GPIO48 и RSSI GPIO3','Сохранён коэффициент порога 1.51 из существующей схемы и прошивки; добавлена вторая ступень фильтра PWM.')
section(40,135,'PWM 20 кГц / 10 бит')
comp(150,200,'R8','10 kΩ','PWM_HOST','PWM_F1')
net(320,200,'PWM_F1','right');shunt(320,200,'C18','100 nF','PWM_F1',height=75)
comp(540,200,'R9','10 kΩ','PWM_F1','PWM_F2')
net(710,200,'PWM_F2','right');shunt(710,200,'C19','100 nF','PWM_F2',height=75)
chip(885,138,190,'U3','OPA320AIDBVR',[('3','+IN','PWM_F2'),('4','-IN','THR_FB'),('2','V-','GND')],[('1','OUT','THR_RAW'),('5','V+','+3V3_A')],step=35)
comp(150,362,'R10','510 Ω / 1%','THR_RAW','THR_FB')
net(340,362,'THR_FB','right');shunt(340,362,'R11','1.00 kΩ / 1%','THR_FB','R',height=65)
comp(575,362,'R12','499 Ω / 1%','THR_RAW','CMP_THR')
net(757,362,'CMP_THR','right');shunt(757,362,'R13','499 Ω / 1%','CMP_THR','R',height=65)
net(1010,362,'+3V3_A','right');shunt(1010,362,'C20','100 nF','+3V3_A',height=65)
text(984,455,'C20 у U3.5',9)
section(40,494,'RSSI: только медленный контроль уровня')
comp(150,551,'R14','10 kΩ','DET_OUT','RSSI_HOST')
net(340,551,'RSSI_HOST','right');shunt(340,551,'C21','1 nF','RSSI_HOST',height=65)
box(530,502,570,116,LIGHT)
text(550,530,'THR_RAW ≈ 1.51 × 3.3 × duty',15,True)
text(550,559,'CMP_THR ≈ 0.755 × 3.3 × duty',13)
text(550,588,'Переключение: DET_OUT > THR_RAW',13,True)
text(550,607,'Без учёта смещения и внутреннего гистерезиса U4.',9,color=GREY)
note(40,666,525,'Совместимость с прошивкой','При прежнем диапазоне 400...1500 мВ duty ≈ 0.080...0.301. Установленные 910 мВ - только начальное значение: уровень шума и передаточная характеристика нового тракта другие. После изменения PWM выдержать 20 мс перед оценкой уровня. Две RC-ступени имеют взаимную нагрузку; это не два независимых буферированных фильтра.')
note(620,666,525,'Калибровка RSSI','R14/C21 дают τ = 10 мкс; RSSI не заменяет быстрый тракт GPIO2. Прежнюю привязку ADC -> dBm не переносить: учитывать настройку усиления R820T2 и логарифмический отклик AD8310. Настроить диапазон ADC ESP32-S3 и проверить насыщение; реальный верхний уровень измерить на TP1.')
end()

# 5. Power and shared bus.
begin('05. Питание 5 В и общая шина I²C','Раздельные стабилизаторы RF и аналогового тракта; их земли соединены сплошным полигоном.')
chip(185,135,238,'U5','TLV75533PDBVR / RF',[('1','IN','+5V_IN'),('3','EN','+5V_IN'),('2','GND','GND')],[('5','OUT','+3V3_RF'),('4','NC','NC')],step=31)
chip(775,135,238,'U6','TLV75533PDBVR / A',[('1','IN','+5V_IN'),('3','EN','+5V_IN'),('2','GND','GND')],[('5','OUT','+3V3_A'),('4','NC','NC')],step=31)
for x,ref,val,n in [(75,'C22','1 µF / 10 V','+5V_IN'),(280,'C23','10 µF','+3V3_RF'),(480,'C24','100 nF','+3V3_RF'),(665,'C25','1 µF / 10 V','+5V_IN'),(860,'C26','10 µF','+3V3_A'),(1060,'C27','100 nF','+3V3_A')]:
    net(x,332,n,'right');shunt(x,332,ref,val,n,height=50)
section(40,440,'Развязка непосредственно у U1')
for x,ref,pin in [(85,'C28','2'),(265,'C29','11'),(445,'C30','18')]:
    net(x,486,'+3V3_RF','right');shunt(x,486,ref,'100 nF', '+3V3_RF',height=50);text(x-10,565,'у вывода '+pin,9)
comp(755,480,'R15','10 Ω','+3V3_RF','VCC23')
net(1030,480,'VCC23','right');shunt(1030,480,'C31','100 nF','VCC23',height=50)
section(40,614,'I²C, 100 кГц для первого включения')
comp(160,668,'R16','33 Ω','SDA_HOST','TUN_SDA')
comp(510,668,'R17','33 Ω','SCL_HOST','TUN_SCL')
para(740,622,400,'Подтяжки уже есть на ModuleBase: R9 на SDA и R8 на SCL, по 3.3 кΩ к 3V3_ESP. Дополнительных подтяжек на модуле нет. SDA/SCL не подтягивать к 5 В. Все платы включаются от общего питания.',11,16)
para(40,727,630,'U1: адрес 0x1A (7 бит), байт записи 0x34. В Arduino Wire передавать 0x1A. В RF.h заданы SDA=8/SCL=9; Baro.cpp использует 0x77. Проверить остальные устройства сканированием общей шины.',10,14)
para(740,727,400,'Закладывать источник 5 В с запасом 300 мА на модуль. Это бюджет питания, не измеренный ток. Проверить нагрев U5 и выходы LDO под нагрузкой.',10,14)
end()

# 6. Clear implementation boundary and validation requirements.
begin('06. Настройка и проверка прототипа','Схема не заменяет драйвер R820T2: без инициализации регистров приёмник не обеспечивает заданные частоту и полосу.')
section(40,140,'Настройка установленной ESP32-S3')
steps=[
 ('1. Общая шина', 'Использовать существующий Wire на GPIO8/GPIO9, 100 кГц. Не повторять Wire.begin() из разных подсистем. Защитить доступ общей блокировкой, если барометр/экран/тюнер вызываются из разных задач.'),
 ('2. Драйвер', 'Основа для переноса: emeb/r820t2, каталог f030_r820t2. Драйвер должен выполнять полный init, калибровку фильтра и проверку PLL. В чтении R820T2 порядок битов байтов специфичен: сохранить преобразование из проверенного драйвера.'),
 ('3. Частота и ПЧ', 'Кварц 28.8 МГц, RF = 1090 МГц, начальная ПЧ = 5 МГц. При верхней настройке LO = 1095 МГц. ПЧ согласовать с выбранным набором регистров фильтра, а не только с арифметикой PLL.'),
 ('4. Усиление', 'Начать с ручного LNA/mixer/VGA и умеренного усиления. Внешний IF_AGC отключить. Полосу ПЧ около 6 МГц считать стартовой целью; выбрать поддерживаемый режим драйвера и измерить прохождение ADS-B импульсов.'),
 ('5. Порог и захват', 'Сначала запустить PWM и дождаться установления порога, затем разрешить захват GPIO2. Сохранить прежнюю полярность. Калибровать порог по шуму и статистике CRC; GPIO3 использовать для медленных измерений, не для распознавания импульсов.'),
 ]
y=166
for title,body in steps:
    text(40,y,title,12,True,BLUE);para(200,y-13,925,body,11,16);y+=88
section(40,625,'Что проверить на стенде до изготовления окончательной платы')
para(40,646,530,'Питания, потребление, кварц и ответ I²C. Затем генератор 1090 МГц с ADS-B-посылками: уровень обнаружения при заданной доле успешных CRC; частота ложных срабатываний без сигнала; форма импульсов 0.5 мкс на TP1/TP3. Подобрать C13, усиление и порог совместно.',11,16)
para(620,646,525,'Сравнить со старым трактом при одинаковых антенне, кабеле и тестовом сигнале. Отдельно испытать сильные внеполосные сигналы и влияние Wi-Fi/DC-DC. SAW поставить у разъёма; RF 50 Ω, короткая дифференциальная ПЧ, экран над RF/кварцем, PWM и I²C вдали от входа.',11,16)
para(40,751,1100,'R820T2 позволяет сузить тракт и управлять усилением, но улучшение «на порядок» не подтверждено расчётом или измерением. Внутриполосные помехи и наложения ADS-B сообщений пороговый тракт не устраняет.',10,14)
end()

# 7. Compact complete passive BOM and source references.
begin('07. Перечень элементов и источники','Полная таблица соединений также сохранена в ADSB_R820T2_ModuleBase_revB_connections.json. Номера выводов указаны на листах 1...5.')
section(40,136,'Микросхемы, разъёмы и кварц')
rows=[('Поз.','Тип / назначение'),('U1','R820T2, QFN-24 + EP'),('U2','AD8310ARMZ, MSOP-8'),('U3','OPA320AIDBVR, SOT-23-5'),('U4','LMV7219M5, SOT-23-5'),('U5, U6','TLV75533PDBVR, SOT-23-5'),('U7','TA1090EC, footprint по datasheet'),('J1 / J2','SMA 50 Ω / 1×7, шаг по плате'),('Y1','28.8 MHz, CL 16 pF; уточнить MPN')]
table(40,151,505,rows,[0,82],24,10)
section(600,136,'Резисторы / индуктивности')
rr=[('Поз.','Номинал'),('R1','1.8 kΩ'),('R2, R3','220 Ω'),('R4, R5, R12, R13','499 Ω, 1%'),('R6, R16, R17','33 Ω'),('R7','4.7 Ω'),('R8, R9, R14','10 kΩ'),('R10 / R11','510 Ω / 1.00 kΩ, 1%'),('R15','10 Ω'),('L1 / L2, L3','8.2 nH / 150 nH; RF, проверить SRF')]
table(600,151,545,rr,[0,170],24,10)
section(40,405,'Конденсаторы')
cc=[('Поз.','Номинал'),('C1, C11, C12','10 nF'),('C2, C6','330 pF, C0G'),('C3, C16, C22, C25','1 µF, X7R'),('C4, C5, C8, C15, C17...20','100 nF, X7R'),('C24, C27...31','100 nF, X7R'),('C7','6.8 nF, C0G'),('C9, C10','27 pF*, C0G'),('C13','22 pF*, C0G'),('C14','DNP, опция 22 pF'),('C21','1 nF, C0G'),('C23, C26','10 µF, X7R, effective ≥ 1 µF')]
table(40,420,505,cc,[0,238],24,9.5)
section(600,426,'Документы для проверки и переноса в CAD')
sources=[
 ('[1] ModuleBase_26_09_10_03.PDF','Исходная схема заказчика, листы 1 и 2; пути в TXT.'),
 ('[2] Analog Devices AD8310, Rev. F','analog.com/media/en/technical-documentation/data-sheets/AD8310.pdf'),
 ('[3] TI LMV7219 / OPA320 / TLV755P','ti.com/lit/ds/symlink/lmv7219.pdf ; opa320.pdf ; tlv755p.pdf'),
 ('[4] emeb/r820t2, схема и драйвер','github.com/emeb/r820t2 (схема: MIT, Eric Brombaugh)'),
 ('[5] Tai-Saw TA1090EC, Rev. 3.0','taisaw.com/assets/PDF/TA1090EC%20_Rev.3.0_.pdf'),
 ('[6] FlyRf_Base_26_10_01_03','RF.h, Baro.cpp, ADSBReceiverESP32.cpp/.h'),
 ]
yy=451
for title,url in sources:
    text(600,yy,title,10.5,True);para(600,yy+6,545,url,9,12);yy+=43
para(600,719,545,'R: 0402/0603, ≥ 0.063 Вт; C: ≥ 10 В. RF-пассивы выбирать по модели/частоте собственного резонанса. Звёздочкой отмечен подбор. Это PDF-схема прототипа, не проект Proteus и не проверенная серийная конструкция.',10,14)
end()

assert page==7
c.save()
payload={'revision':'B','status':'prototype - hardware validation required','host':'ModuleBase_26_09_10_03','power':'5 V confirmed by user','parts':parts,'pins':pins}
(ROOT/'ADSB_R820T2_ModuleBase_revB_connections.json').write_text(json.dumps(payload,ensure_ascii=False,indent=2),encoding='utf-8')
print(OUT)

