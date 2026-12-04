from pathlib import Path
import json, math
from analyze_revC import run, plot_drawing
from reportlab.graphics import renderPDF, renderSVG
RESULTS=run()
from reportlab.pdfgen import canvas
from reportlab.lib.pagesizes import A3, landscape
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib.colors import HexColor, white
from reportlab.platypus import Paragraph
from reportlab.lib.styles import ParagraphStyle

ROOT=Path(__file__).resolve().parent
OUT=ROOT/'ADSB_R820T2_ModuleBase_revC.pdf'
OUT.parent.mkdir(parents=True,exist_ok=True)
pdfmetrics.registerFont(TTFont('Arial','C:/Windows/Fonts/arial.ttf'))
pdfmetrics.registerFont(TTFont('ArialB','C:/Windows/Fonts/arialbd.ttf'))
W,H=landscape(A3)
c=canvas.Canvas(str(OUT),pagesize=(W,H))
c.setTitle('ADS-B 1090 MHz | R820T2 + AD8310 + LMV7219 | ModuleBase | Rev C')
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
    text(34,36,'ADS-B / 1090 МГц',12,True,BLUE);text(W-34,36,'ПРИНЦИПИАЛЬНАЯ СХЕМА • REV C',10,True,align='right')
    text(34,68,title,22,True);text(34,89,subtitle,10,color=GREY)
    line(34,102,W-34,102,1.2,BLUE)
    line(34,H-43,W-34,H-43,.6,GREY)
    text(34,H-25,'01.10.2026 | Схема прототипа. Требуются настройка ПЧ, проверка согласования и испытания приёмника.',9,color=GREY)
    text(W-34,H-25,f'{page} / 9',10,True,align='right')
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
blocks=[(40,190,145,'J1 / SAW','1090 МГц'),(220,190,165,'U1 R820T2','ПЧ 5 МГц'),(420,190,170,'AD8310 + ФНЧ','Огибающая'),(625,190,185,'U4 LMV7219','Импульсы 3.3 В'),(850,190,295,'ESP32-S3 ModuleBase','GPIO2: прежний вход')]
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
para(525,744,610,'VDD_PLL - выход внутреннего стабилизатора: внешнее питание не подавать. EP припаять к GND. IF_AGC: ручной VGA; внешняя AGC отключена. Питание и I²C - лист 6.',10,14)
end()

# 3. Detector, including the offset-loop capacitor.
begin('03. AD8310: детектор ПЧ и OFLT','ПЧ 5 МГц. U2 детектирует амплитуду; селективность до детектора обеспечивается настройкой R820T2.')
p=chip(390,155,205,'U2','AD8310ARMZ / MSOP-8',[
 ('8','INHI',''),('1','INLO',''),('3','OFLT','OFLT'),('2','COMM','GND')],[
 ('4','VOUT','DET_OUT'),('6','BFIN','BFIN'),('5','VPOS','+3V3_DET'),('7','ENBL','+3V3_DET')],step=46)
comp(100,220,'R2','220 Ω','IF_P','IFP_R',length=90)
comp(237,220,'C11','10 nF','IFP_R','INHI','C',length=108,labels=False);line(190,220,237,220);line(345,220,*p['8'])
comp(100,266,'R3','220 Ω','IF_N','IFN_R',length=90)
comp(237,266,'C12','10 nF','IFN_R','INLO','C',length=108,labels=False);line(190,266,237,266);line(345,266,*p['1'])
pins['U2']['8']['net']='INHI';pins['U2']['1']['net']='INLO'
section(760,146,'Цепи частотной коррекции')
net(805,201,'BFIN','right');shunt(805,201,'C13','10 pF / C0G','BFIN',height=72)
net(1025,201,'OFLT','right');shunt(1025,201,'C34','1 nF / C0G','OFLT',height=72)
para(760,320,380,'C13: первый полюс фильтра огибающей. Без паразитной ёмкости f ≈ 4.38 МГц; в расчётной модели с 0.5 пФ монтажа f ≈ 4.21 МГц. Остальные два полюса - на листе 4.',11,16)
section(40,457,'Развязка питания')
comp(160,501,'R7','4.7 Ω','+3V3_A','+3V3_DET')
for x,ref,val,n in [(445,'C15','100 nF','+3V3_DET'),(680,'C16','1 µF','+3V3_DET')]:
    net(x,480,n,'right');shunt(x,480,ref,val,n,height=60)
box(875,458,250,105,LIGHT);text(890,484,'TP1: DET_OUT',13,True);para(890,497,220,'На фильтр огибающей, лист 4, и на медленный RSSI, лист 5.',11,16)
note(40,610,530,'Согласование входа','R2/R3 и C11/C12 одинаковы в двух плечах. Вход U2 около 1 кΩ дифференциально; не нагружать IF резистором 50 Ω. Проверить уровень ПЧ при максимальном сигнале и выбранном усилении. Внешний фильтр ПЧ пока не добавлен; сначала измерить внутреннюю полосу R820T2.')
note(620,610,525,'Назначение C34','C34 снижает частоту контура компенсации смещения примерно до 60 кГц по формуле ADI. Это не видеополюс и не ФНЧ огибающей. Шум и восстановление после перегрузки проверить на макете; C34 допустимо снять для сравнения с Rev B.')
para(40,740,1100,'Все расчётные результаты относятся к линейному фильтру огибающей. Импульсный отклик логарифмического детектора на 2.5 периода ПЧ 5 МГц необходимо проверить отдельно.',10,14)
end()

# 4. Fully wired passive ladder; the existing divider is incorporated.
begin('04. Фильтр огибающей и компаратор','R4/R5 сохраняют масштаб 1:2. C32, R18 и C33 добавляют два полюса без дополнительного операционного усилителя.')
section(40,145,'ФНЧ: C13 в U2 + нагруженная RC-цепь ниже')
comp(140,235,'R4','499 Ω / 1%','DET_OUT','ENV_DIV',length=140,labels=False);net(140,235,'DET_OUT')
line(280,235,470,235);dot(320,235);dot(420,235);net(335,235,'ENV_DIV','right')
shunt(320,235,'R5','499 Ω / 1%','ENV_DIV','R',height=85)
shunt(420,235,'C32','120 pF / 5%','ENV_DIV',height=150)
comp(470,235,'R18','1.00 kΩ / 1%','ENV_DIV','CMP_SIG',length=150,labels=False)
line(620,235,848,235);dot(715,235);net(680,222,'CMP_SIG','right')
shunt(715,235,'C33','39 pF / 5%','CMP_SIG',height=145)
p=chip(870,170,190,'U4','LMV7219M5',[('3','+IN',''),('4','-IN','CMP_THR'),('2','GND','GND')],[('1','OUT','CMP_OUT'),('5','VCC','+3V3_A')],step=35)
pins['U4']['3']['net']='CMP_SIG'
text(874,365,'SOT-23-5, питание 3.3 В',10)
net(150,451,'+3V3_A','right');shunt(150,451,'C17','100 nF','+3V3_A',height=58)
text(130,542,'C17 у U4.5',10)
comp(835,520,'R6','33 Ω','CMP_OUT','PULSE_OUT')
net(1060,505,'PULSE_OUT','right');shunt(1060,505,'C14','DNP / 22 pF','PULSE_OUT',height=65)
para(390,432,300,'TP2: CMP_SIG. TP3: PULSE_OUT. На TP2 - малoёмкостный щуп: обычный щуп добавит ёмкость к C33 и изменит полосу.',11,16)
text(810,589,'R6 у выхода U4; C14 не установлен.',10)
note(40,611,530,'Расчётный результат, лист 9','Полоса по -3 дБ около 1.89 МГц; ослабление на 10 МГц 24.8 дБ относительно DC. Фронт 10...90% около 182 нс; пик одиночного импульса 0.5 мкс около 99.86% установившегося уровня. RC-звенья нагружают друг друга: считать их независимыми нельзя.')
note(620,611,525,'Уровни и ограничения','DC: CMP_SIG = 0.5 × DET_OUT. Даже при DET_OUT = 3.3 В вход U4 не выше 1.65 В. Гистерезис U4 около 7 мВ тип. соответствует 14 мВ на DET_OUT; смещение также удваивается при пересчёте. C32/C33 - C0G. Увеличение ёмкостей уменьшает пульсации, но растягивает импульсы.')
para(40,746,1100,'Фильтр после детектора не предотвращает перегрузку R820T2/AD8310. SAW, полоса ПЧ и усиление настраиваются до оценки результата на GPIO2.',10,14)
end()

# 5. Threshold resistance balanced with the new signal filter.
begin('05. Порог GPIO48 и RSSI GPIO3','Коэффициент порога 1.51 сохранён. R19 уравнивает DC-сопротивления источников на входах U4; C35 фильтрует порог.')
section(40,135,'PWM 20 кГц / 10 бит')
comp(150,200,'R8','10 kΩ','PWM_HOST','PWM_F1')
net(320,200,'PWM_F1','right');shunt(320,200,'C18','100 nF','PWM_F1',height=75)
comp(540,200,'R9','10 kΩ','PWM_F1','PWM_F2')
net(710,200,'PWM_F2','right');shunt(710,200,'C19','100 nF','PWM_F2',height=75)
chip(885,138,190,'U3','OPA320AIDBVR',[('3','+IN','PWM_F2'),('4','-IN','THR_FB'),('2','V-','GND')],[('1','OUT','THR_RAW'),('5','V+','+3V3_A')],step=35)
comp(150,356,'R10','510 Ω / 1%','THR_RAW','THR_FB')
net(340,356,'THR_FB','right');shunt(340,356,'R11','1.00 kΩ / 1%','THR_FB','R',height=60)
comp(575,356,'R12','499 Ω / 1%','THR_RAW','THR_DIV')
net(757,356,'THR_DIV','right');shunt(757,356,'R13','499 Ω / 1%','THR_DIV','R',height=60)
net(1010,350,'+3V3_A','right');shunt(1010,350,'C20','100 nF','+3V3_A',height=60)
section(40,470,'Медленный RSSI')
comp(150,520,'R14','10 kΩ','DET_OUT','RSSI_HOST')
net(340,520,'RSSI_HOST','right');shunt(340,520,'C21','1 nF','RSSI_HOST',height=55)
section(620,470,'Подключение порога к U4.4')
comp(795,520,'R19','1.00 kΩ / 1%','THR_DIV','CMP_THR',length=115)
net(1050,520,'CMP_THR','right');shunt(1050,520,'C35','10 nF','CMP_THR',height=55)
text(40,633,'THR_RAW ≈ 4.983 × duty; CMP_THR ≈ 2.4915 × duty, В.',12,True)
text(640,633,'DC-сопротивление обоих входов U4 ≈ 1.2495 кΩ.',11,True)
note(40,678,530,'Установка порога','После изменения PWM ждать 20 мс. При 10 битах шаг порога, приведённый к DET_OUT, около 4.87 мВ. Диапазон 400...1500 мВ сохранён как исходный; если шум выше верхнего предела, уменьшить усиление тюнера. Автонастройка требует изменений прошивки, см. лист 7.')
note(620,678,525,'RSSI и точность','R14/C21: τ = 10 мкс; это усреднённый уровень, не отсчёты каждого импульса. Калибровать ADC GPIO3 и исходную линию шума. R19 уменьшает ошибку от общего входного тока; смещение и разность входных токов U4 остаются. Не переводить показания сразу в dBm.')
end()

# 5. Power and shared bus.
begin('06. Питание 5 В и общая шина I²C','Раздельные стабилизаторы RF и аналогового тракта; их земли соединены сплошным полигоном.')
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
begin('07. Настройка и проверка прототипа','Схема не заменяет драйвер R820T2: без инициализации регистров приёмник не обеспечивает заданные частоту и полосу.')
section(40,140,'Настройка установленной ESP32-S3')
steps=[
 ('1. Общая шина', 'Использовать существующий Wire на GPIO8/GPIO9, 100 кГц. Не повторять Wire.begin() из разных подсистем. Защитить доступ общей блокировкой, если барометр/экран/тюнер вызываются из разных задач.'),
 ('2. Драйвер', 'Основа для переноса: emeb/r820t2, каталог f030_r820t2. Драйвер должен выполнять полный init, калибровку фильтра и проверку PLL. В чтении R820T2 порядок битов байтов специфичен: сохранить преобразование из проверенного драйвера.'),
 ('3. Частота и ПЧ', 'Кварц 28.8 МГц, RF = 1090 МГц, начальная ПЧ = 5 МГц. При верхней настройке LO = 1095 МГц. ПЧ согласовать с выбранным набором регистров фильтра, а не только с арифметикой PLL.'),
 ('4. Усиление', 'Начать с ручного LNA/mixer/VGA и умеренного усиления. Внешний IF_AGC отключить. Полосу ПЧ около 6 МГц считать стартовой целью; выбрать поддерживаемый режим драйвера и измерить прохождение ADS-B импульсов.'),
 ('5. Порог и захват', 'Собрать уровни GPIO3 при фиксированном усилении; нижняя часть распределения даёт начальную оценку фона. Добавить подбираемый запас, установить PWM и ждать 20 мс. Оптимизировать по CRC и ложным событиям GPIO2. По RSSI нельзя восстановить быстрые пики шума.'),
 ]
y=166
for title,body in steps:
    text(40,y,title,12,True,BLUE);para(200,y-13,925,body,11,16);y+=88
section(40,625,'Что проверить на стенде до изготовления окончательной платы')
para(40,646,530,'Питания, потребление, кварц и ответ I²C. Затем генератор 1090 МГц с ADS-B-посылками: уровень обнаружения при заданной доле успешных CRC; частота ложных срабатываний без сигнала; форма импульсов 0.5 мкс на TP1/TP3. Проверить C13/C32/C33 и длительности выходных импульсов при слабом и сильном сигнале. Коэффициент порога 50% из расчёта не поддерживается автоматически.',11,16)
para(620,646,525,'Сравнить со старым трактом при одинаковых антенне, кабеле и тестовом сигнале. Отдельно испытать сильные внеполосные сигналы и влияние Wi-Fi/DC-DC. SAW поставить у разъёма; RF 50 Ω, короткая дифференциальная ПЧ, экран над RF/кварцем, PWM и I²C вдали от входа.',11,16)
para(40,751,1100,'Автопорог изменять медленно, между интервалами приёма; не отслеживать каждый ADS-B импульс. Цифровой обработки RTL2832 здесь нет. Усиление чувствительности в dB и работа при наложении пакетов расчётом ФНЧ не доказаны.',10,14)
end()

# 8. Complete BOM and primary sources.
begin('08. Перечень элементов и источники','Новые позиции Rev C: R18/R19 и C32...C35. C13 изменён с 22 пФ на 10 пФ. Таблица цепей - в JSON рядом с PDF.')
section(40,136,'Микросхемы, разъёмы и кварц')
rows=[('Поз.','Тип / назначение'),('U1','R820T2, QFN-24 + EP'),('U2','AD8310ARMZ, MSOP-8'),('U3','OPA320AIDBVR, SOT-23-5'),('U4','LMV7219M5, SOT-23-5'),('U5, U6','TLV75533PDBVR, SOT-23-5'),('U7','TA1090EC, footprint по datasheet'),('J1 / J2','SMA 50 Ω / 1×7, шаг по плате'),('Y1','28.8 MHz, CL 16 pF; уточнить MPN')]
table(40,151,505,rows,[0,82],23,10)
section(600,136,'Резисторы / индуктивности')
rr=[('Поз.','Номинал'),('R1','1.8 kΩ'),('R2, R3','220 Ω'),('R4, R5, R12, R13','499 Ω, 1%'),('R6, R16, R17','33 Ω'),('R7','4.7 Ω'),('R8, R9, R14','10 kΩ'),('R10','510 Ω, 1%'),('R11, R18, R19','1.00 kΩ, 1%'),('R15','10 Ω'),('L1 / L2, L3','8.2 nH / 150 nH; RF, проверить SRF')]
table(600,151,545,rr,[0,170],23,10)
section(40,387,'Конденсаторы (напряжение ≥ 10 В)')
cc=[('Поз.','Номинал'),('C1, C11, C12, C35','10 nF'),('C2, C6','330 pF, C0G'),('C3, C16, C22, C25','1 µF, X7R'),('C4, C5, C8, C15, C17...20','100 nF, X7R'),('C24, C27...31','100 nF, X7R'),('C7','6.8 nF, C0G'),('C9, C10','27 pF*, C0G'),('C13','10 pF ± 0.5 pF, C0G'),('C14','DNP, опция 22 pF'),('C21, C34','1 nF, C0G'),('C23, C26','10 µF, X7R, effective ≥ 1 µF'),('C32','120 pF, 5%, C0G'),('C33','39 pF, 5%, C0G')]
table(40,402,505,cc,[0,238],23,9.5)
section(600,444,'Источники и границы проверки')
sources=[
 ('[1] ModuleBase_26_09_10_03.PDF','Схема заказчика; подключение и демонтаж - лист 1.'),
 ('[2] Analog Devices AD8310, Rev. F','analog.com/media/en/technical-documentation/data-sheets/AD8310.pdf'),
 ('[3] TI LMV7219 / OPA320 / TLV755P','ti.com/lit/ds/symlink/lmv7219.pdf ; opa320.pdf ; tlv755p.pdf'),
 ('[4] emeb/r820t2','github.com/emeb/r820t2 (схема: MIT, Eric Brombaugh)'),
 ('[5] Tai-Saw TA1090EC, Rev. 3.0','taisaw.com/assets/PDF/TA1090EC%20_Rev.3.0_.pdf'),
 ('[6] Расчёт фильтра Rev C','analyze_revC.py; результаты и условия в filter_results.json'),
 ]
yy=469
for title,url in sources:
    text(600,yy,title,10.5,True);para(600,yy+6,545,url,9,12);yy+=39
para(600,715,545,'R: ≥ 0.063 Вт. Звёздочка - подбор по кварцу. RF-пассивы выбирать по модели и SRF. Схема прототипа: макет, измерение ПЧ и проверка CAD/ERC ещё необходимы. Прошивка не изменена.',10,14)
end()

# 9. Standalone vector plots generated from the exact RC equations.
begin('09. Расчёт фильтра огибающей','Линейная модель. АЧХ нормирована на DC; физический коэффициент делителя равен 0.5. Это не модель всего приёмника.')
for x,kind in [(40,'frequency'),(625,'pulse')]:
    d=plot_drawing(kind);renderPDF.draw(d,c,x,H-135-d.height)
    renderSVG.drawToFile(d,str(ROOT/f'ADSB_R820T2_ModuleBase_revC_{kind}.svg'))
m=RESULTS['nominal'];b=RESULTS['revB_reference'];bounds=RESULTS['sensitivity_1000_uniform_cases_seed_1090']
section(40,407,'Номинальная модель')
table(40,420,530,[('Параметр','Rev B','Rev C'),
 ('Полоса -3 дБ, МГц',f"{b['fc_MHz']:.2f}",f"{m['fc_MHz']:.2f}"),
 ('Подавление 10 МГц, дБ',f"{b['attenuation_10MHz_dB']:.1f}",f"{m['attenuation_10MHz_dB']:.1f}"),
 ('Фронт 10...90%, нс',f"{b['rise_10_90_ns']:.0f}",f"{m['rise_10_90_ns']:.0f}"),
 ('Пик импульса 0.5 мкс, %',f"{b['peak_500ns']*100:.2f}",f"{m['peak_500ns']*100:.2f}"),
 ('Ширина при пороге 50%, нс',f"{b['widths']['0.5']['width_ns']:.1f}",f"{m['widths']['0.5']['width_ns']:.1f}")],[0,330,420],24,10)
section(625,407,'1000 случайных сочетаний допусков')
table(625,420,520,[('Параметр','Полученный диапазон'),
 ('Полоса -3 дБ, МГц',f"{bounds['fc_MHz'][0]:.2f}...{bounds['fc_MHz'][1]:.2f}"),
 ('Подавление 10 МГц, дБ',f"{bounds['attenuation_10MHz_dB'][0]:.1f}...{bounds['attenuation_10MHz_dB'][1]:.1f}"),
 ('Фронт 10...90%, нс',f"{bounds['rise_10_90_ns'][0]:.0f}...{bounds['rise_10_90_ns'][1]:.0f}"),
 ('Пик импульса 0.5 мкс, %',f"{bounds['peak_500ns'][0]*100:.2f}...{bounds['peak_500ns'][1]*100:.2f}"),
 ('Передача на DC',f"{bounds['DC_gain'][0]:.4f}...{bounds['DC_gain'][1]:.4f}")],[0,285],24,10)
para(40,591,535,'Модель: H(s) = 0.5 / [(1 + sτd)(1 + as + bs²)]. Rs = R4 || R5; a = Rs·Ca + (Rs + R18)·Cb; b = Rs·R18·Ca·Cb. Ca = 122 пФ; Cb = 43 пФ; τd = 37.8 нс. Включены принятые паразитные ёмкости.',10,14)
para(625,591,520,'Допуски: R 1%; C32/C33 5%; C13 ±0.5 пФ. Паразитные ёмкости: BFIN 0...1 пФ, ENV_DIV 1...4 пФ, CMP_SIG 2...8 пФ. Внутренние 3 кΩ/2.1 пФ AD8310 фиксированы. Это исследование чувствительности, не гарантированные границы.',10,14)
note(40,688,535,'Порог влияет на длительность','Для Rev C при порогах 20 / 50 / 80% от высоты импульса получено 617 / 500 / 383 нс. Порог 50% не обеспечивается фиксированным PWM при разной амплитуде сообщений. Нужно проверить допуски декодера и приём слабых/сильных пакетов.')
note(625,688,520,'Что расчёт не проверяет','Шум, нелинейность AD8310, начальную фазу ПЧ, фильтры R820T2, перегрузку, разброс внутренних параметров и задержку/гистерезис U4. Сохраняются потери информации после компаратора; равенство RTL-SDR не заявляется.')
end()

assert page==9
c.save()
payload={'revision':'C','status':'prototype - hardware validation required','host':'ModuleBase_26_09_10_03','power':'5 V confirmed by user','parts':parts,'pins':pins}
(ROOT/'ADSB_R820T2_ModuleBase_revC_connections.json').write_text(json.dumps(payload,ensure_ascii=False,indent=2),encoding='utf-8')
print(OUT)

