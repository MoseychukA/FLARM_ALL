from math import atan2, cos, sin
from pathlib import Path

from docx import Document
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Inches, Pt, RGBColor
from PIL import Image, ImageDraw, ImageFont

work = Path(__file__).parent
fonts = Path("C:/Windows/Fonts")
ink = "#152D40"
line = "#597792"
fill = "#F2F6F9"
focus = "#E0EEF7"


class Diagram:
    def __init__(self, height):
        self.image = Image.new("RGB", (1536, height), "#FFFFFF")
        self.draw = ImageDraw.Draw(self.image)
        self.bold = ImageFont.truetype(str(fonts / "arialbd.ttf"), 41)
        self.normal = ImageFont.truetype(str(fonts / "arial.ttf"), 37)

    def box(self, x, y, w, h, title, detail="", strong=False):
        self.draw.rounded_rectangle(
            (x, y, x + w, y + h), radius=18, fill=focus if strong else fill,
            outline=line, width=3,
        )
        center = x + w / 2
        self.draw.text((center, y + h / 2 - (24 if detail else 0)),
                       title, font=self.bold, fill=ink, anchor="mm")
        if detail:
            self.draw.text((center, y + h / 2 + 27), detail,
                           font=self.normal, fill=ink, anchor="mm")

    def arrow(self, *points):
        self.draw.line(points, fill=line, width=5, joint="curve")
        x, y = points[-1]
        px, py = points[-2]
        angle = atan2(y - py, x - px)
        self.draw.polygon(
            [(x, y), (x - 21*cos(angle-.5), y - 21*sin(angle-.5)),
             (x - 21*cos(angle+.5), y - 21*sin(angle+.5))], fill=line,
        )

    def save(self, name):
        path = work / name
        self.image.save(path)
        return path


def architecture():
    d = Diagram(630)
    for x, title, detail in [
        (14, "GNSS и BMP180", "Положение и высота"),
        (538, "LoRa SX127x", "Приём радиопакетов"),
        (1062, "Приёмник 1090 МГц", "Декодирование ADS-B"),
    ]:
        d.box(x, 12, 460, 116, title, detail)
    d.arrow((244, 128), (244, 220))
    d.arrow((768, 128), (768, 174), (1030, 174), (1030, 220))
    d.arrow((1292, 128), (1292, 174), (1400, 174), (1400, 220))
    d.box(14, 220, 704, 121, "ThisAircraft", "Состояние своего устройства", True)
    d.box(818, 220, 704, 121, "Container", "Принятые воздушные цели", True)
    d.arrow((244, 341), (244, 496))
    d.arrow((565, 341), (565, 425), (850, 425), (850, 496))
    d.arrow((1168, 341), (1168, 496))
    d.box(14, 496, 460, 120, "LoRa SX127x", "Передача своих данных")
    d.box(546, 496, 976, 120, "Отображение и выдача данных",
          "TFT, веб-монитор и внешние интерфейсы")
    return d.save("architecture.png")


def lifecycle():
    d = Diagram(826)
    steps = [
        ("Запуск", "Загрузка настроек и инициализация узлов"),
        ("Обновить своё состояние", "GNSS, барометр, режим и срок жизни целей"),
        ("Обработать радиотрафик", "Приём LoRa, передача LoRa, возврат к приёму, ADS-B"),
        ("Обслужить интерфейсы", "Wi-Fi и WEB, LAN, USART, RS485 и Bluetooth"),
        ("Обновить TFT по таймеру", "Проверить HTTP-запросы и повторить цикл"),
    ]
    for i, (title, detail) in enumerate(steps):
        y = 8 + i * 164
        d.box(120, y, 1240, 118, title, detail, strong=i == 0)
        if i < 4:
            d.arrow((740, y + 118), (740, y + 164))
    d.arrow((1360, 723), (1460, 723), (1460, 231), (1360, 231))
    return d.save("lifecycle.png")


def interfaces():
    d = Diagram(645)
    rows = [
        ("Состояние и цели", "ThisAircraft и Container", "TFT и внешние выходы", "USART, RS485, UDP и BLE"),
        ("Браузер по Wi-Fi", "Точка доступа устройства", "Встроенный веб-сервер", "Монитор, настройки и OTA"),
        ("Параметры в WEB", "Применение в прошивке", "EEPROM во flash", "Хранение между запусками"),
    ]
    for i, (left, l_detail, right, r_detail) in enumerate(rows):
        y = 14 + i * 217
        d.box(14, y, 663, 165, left, l_detail, strong=i == 0)
        d.box(859, y, 663, 165, right, r_detail)
        d.arrow((677, y + (65 if i == 1 else 82)), (859, y + (65 if i == 1 else 82)))
        if i == 1:
            d.arrow((859, y + 105), (677, y + 105))
    return d.save("interfaces.png")


doc = Document()
doc.core_properties.title = "Архитектура прошивки FlyRF Base"
doc.core_properties.subject = "Технический обзор FlyRf_Base_26_10_07_00"
doc.core_properties.author = "FlyRF Base"
section = doc.sections[0]
section.page_width = Inches(8.5)
section.page_height = Inches(11)
section.top_margin = Inches(.68)
section.bottom_margin = Inches(.68)
section.left_margin = Inches(.82)
section.right_margin = Inches(.82)

for name, size in [("Normal", 12), ("Title", 26), ("Heading 1", 24),
                   ("Heading 2", 14), ("Caption", 10.5)]:
    style = doc.styles[name]
    style.font.name = "Arial"
    style.font.size = Pt(size)
    style.font.color.rgb = RGBColor.from_string("000000")
    style.font.italic = False
    rf = style.element.get_or_add_rPr().rFonts
    for key in ("asciiTheme", "hAnsiTheme", "eastAsiaTheme", "cstheme"):
        rf.attrib.pop(qn(f"w:{key}"), None)
    for key in ("ascii", "hAnsi", "eastAsia", "cs"):
        rf.set(qn(f"w:{key}"), "Arial")

normal = doc.styles["Normal"].paragraph_format
normal.space_after = Pt(9)
normal.line_spacing = 1.15
for name, before, after in [("Title", 0, 8), ("Heading 1", 0, 11),
                            ("Heading 2", 10, 5), ("Caption", 2, 12)]:
    fmt = doc.styles[name].paragraph_format
    fmt.space_before = Pt(before)
    fmt.space_after = Pt(after)
    fmt.keep_with_next = name != "Caption"
    fmt.line_spacing = 1.05
doc.styles["Title"].font.bold = True
title_props = doc.styles["Title"].element.get_or_add_pPr()
border = title_props.find(qn("w:pBdr"))
if border is not None:
    title_props.remove(border)

footer = section.footer.paragraphs[0]
footer.alignment = WD_ALIGN_PARAGRAPH.RIGHT
footer.paragraph_format.space_after = Pt(0)
run = footer.add_run("FlyRF Base   /   ")
run.font.size = Pt(9)
field = OxmlElement("w:fldSimple")
field.set(qn("w:instr"), "PAGE")
footer._p.append(field)


def para(text, lead=""):
    p = doc.add_paragraph()
    if lead:
        p.add_run(lead + " ").bold = True
    p.add_run(text)
    return p


def figure(path, caption, alt):
    p = doc.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.paragraph_format.space_before = Pt(4)
    p.paragraph_format.space_after = Pt(3)
    p.paragraph_format.keep_with_next = True
    shape = p.add_run().add_picture(str(path), width=Inches(6.78))
    shape._inline.docPr.set("descr", alt)
    doc.add_paragraph(caption, style="Caption")


doc.add_paragraph("Архитектура прошивки FlyRF Base", "Title")
p = para("Версия FlyRf_Base_26_10_07_00  •  ESP32-S3")
p.runs[0].font.color.rgb = RGBColor.from_string("456078")
p.paragraph_format.space_after = Pt(14)
para("Прошивка принимает данные о воздушных судах по LoRa и ADS-B на 1090 МГц, "
     "собирает их в общей таблице целей и показывает на TFT. Браузер используется "
     "для просмотра данных, изменения настроек и обновления прошивки. "
     "Внешние устройства получают данные через выбранные каналы вывода.")
figure(architecture(), "Рис. 1. Узлы и основные потоки данных",
       "GNSS и барометр формируют ThisAircraft. LoRa и ADS-B обновляют Container. "
       "Оба набора данных используются для отображения и выдачи, свои данные также передаются по LoRa.")
doc.add_heading("Состояние устройства и цели", 2)
para("Хранит адрес, позывной, тип объекта, координаты, высоту и параметры движения "
     "своего устройства. В обычном режиме используются GNSS и данные барометра. "
     "Для испытаний предусмотрены локальные координаты и имитация движения целей.", "ThisAircraft.")
para("Таблица в оперативной памяти хранит до 12 целей. Запись обновляется по адресу цели. "
     "Устаревшие записи удаляются. Текущие данные читают экран, веб-монитор и модули вывода.", "Container.")
para("Для собственного статического объекта высота берётся из настроек, скорость, "
     "курс и вертикальная скорость обнуляются. Принятые статические цели на TFT "
     "обозначаются перевёрнутой буквой Т без линии курса.", "Статический объект.")

doc.add_page_break()
doc.add_heading("Запуск и главный цикл", 1)
para("Скетч запускает Serial и передаёт управление в SystemSetup(). Он загружает "
     "настройки, подготавливает общую таблицу и запускает датчики, радиомодули, "
     "дисплей и интерфейсы. Затем loop() повторно вызывает SystemLoop().")
figure(lifecycle(), "Рис. 2. Обычный проход главного цикла",
       "После запуска цикл обновляет положение и очищает цели, обрабатывает радио, "
       "обслуживает интерфейсы, обновляет TFT по таймеру и повторяется.")
doc.add_heading("Особенности обработки", 2)
para("LoRa работает в полудуплексе. Прошивка забирает ожидающий пакет перед своей "
     "передачей и сразу после неё снова включает приём. Результат декодирования "
     "попадает в Container. Приёмник ADS-B обновляет ту же таблицу, переводя "
     "высоту из футов в метры при подготовке данных.")
para("WEB получает несколько вызовов за проход, в том числе после TFT. "
     "Ожидание DHCP для W5500 ограничено, чтобы запрос адреса не задерживал главный цикл надолго. "
     "При обновлении прошивки запускается сервисный режим с обслуживанием Wi-Fi, WEB и OTA.")

doc.add_page_break()
doc.add_heading("Интерфейсы и карта исходников", 1)
figure(interfaces(), "Рис. 3. Вывод данных и управление устройством",
       "Состояние и цели поступают на TFT и внешние выходы. Браузер обменивается "
       "данными с веб-сервером через Wi-Fi. Сохранённые параметры хранятся в EEPROM.")
para("WEB доступен через точку Wi-Fi устройства по адресу 192.168.1.1. "
     "Страница /health показывает время работы, память, состояния интерфейсов "
     "и максимальную паузу между вызовами WEB. W5500 обслуживает проводной обмен "
     "данными, в том числе выход NMEA по UDP.")
para("NMEA, включая предложения $FLYRF, направляется по настройкам в USART, UDP "
     "или Bluetooth LE. Для USART и RS485 предусмотрены отдельные режимы. "
     "По RS485 можно подключить внешний дисплей.")
doc.add_heading("Где искать код", 2)
for lead, body in [
    ("Запуск и режимы.", "Скетч .ino и System.cpp. Датчики обслуживают GNSS.cpp и Baro.cpp."),
    ("Радио и таблица целей.", "RF.cpp, OGNTP.cpp, ADSBReceiverESP32.cpp и Container.cpp."),
    ("Экран и настройки.", "ESP32RF.cpp, WebRF.cpp, WiFiRF.cpp и EEPROMRF.cpp. Обновление обслуживает OTA.cpp."),
    ("Внешние каналы.", "NMEA.cpp, LANRF.cpp, Bluetooth.cpp, RS485Display.cpp и Mavlink.cpp."),
]:
    para(body, lead)
para("Плата ESP32S3 Dev Module, Arduino ESP32 Core 3.3.10, Flash 16 МБ (QIO), "
     "PSRAM OPI для буферов TFT. Скетч и решение Visual Studio находятся в корне проекта.", "Профиль сборки.")

doc.save(work / "guide.docx")
