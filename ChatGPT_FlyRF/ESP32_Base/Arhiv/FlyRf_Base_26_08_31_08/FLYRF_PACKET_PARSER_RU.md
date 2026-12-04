# Разбор пакетов `$FLYRF`

## 1. Назначение

`$FLYRF` — текстовый пакет FlyRF для передачи сведений о стороннем воздушном судне между программами и устройствами. В проекте `FlyRf_Base_26_08_31_08` пакет передаётся через выбранный NMEA-выход, в том числе отдельной UDP-датаграммой.

Формат похож на NMEA 0183:

```text
$<тело пакета>*<контрольная сумма><CR><LF>
```

Пример полного пакета:

```text
$FLYRF,15200F,2756,#000007B,3000,3000,0,0,0,55.955010,37.231660,15,1,9,44,0*7B\r\n
```

Этот пакет описывает статический объект типа `AIRCRAFT_TYPE_STATIC` с адресом `0x15200F`, высотой 3000 м и числовым наименованием борта `123`. В пакете числовое имя хранится как `#000007B`.

## 2. Общая структура

Тело пакета содержит ровно 16 полей, включая слово `FLYRF`:

```text
FLYRF,<ADDR>,<SQUAWK>,<CALLSIGN>,<ALT>,<PALT>,<SPEED>,<COURSE>,<VERT_RATE>,<LAT>,<LON>,<AIRCRAFT_TYPE>,<SOURCE>,<HOUR>,<MINUTE>,<DELAY>
```

Полный пакет получается добавлением символа `$` перед телом, затем `*HH` и `\r\n`.

| № | Поле | Формат и допустимый диапазон | Назначение |
|---:|---|---|---|
| 0 | `FLYRF` | точная строка `FLYRF` | Идентификатор типа пакета. Регистр имеет значение. |
| 1 | `ADDR` | HEX, `000001`–`FFFFFF` | 24-битный адрес воздушного судна. Передатчик обычно формирует ровно 6 HEX-символов. |
| 2 | `SQUAWK` | десятичное, `0`–`9999` | Код ответчика. |
| 3 | `CALLSIGN` | от 0 до 8 байт ASCII; штатно 8 байт | Наименование борта в исходном внутреннем формате FlyRF. |
| 4 | `ALT` | целое, рекомендуемый контроль `-5000`–`100000` | Геометрическая высота, метры. |
| 5 | `PALT` | целое, рекомендуемый контроль `-5000`–`100000` | Барометрическая высота, метры. |
| 6 | `SPEED` | целое, `0`–`10000` | Скорость без дополнительного пересчёта. В текущих источниках GNSS и ADS-B — узлы. |
| 7 | `COURSE` | целое; штатно `0`–`359` | Курс, градусы. Парсер `_05` принимает `-360`–`720` и нормализует к диапазону `0`–`359`. |
| 8 | `VERT_RATE` | целое, `-100000`–`100000` | Вертикальная скорость, футы в минуту. |
| 9 | `LAT` | число с точкой, `-90`–`90` | Широта, десятичные градусы. Передатчик выдаёт 6 знаков после точки. |
| 10 | `LON` | число с точкой, `-180`–`180` | Долгота, десятичные градусы. Передатчик выдаёт 6 знаков после точки. |
| 11 | `AIRCRAFT_TYPE` | целое, `0`–`15` | Тип воздушного судна. |
| 12 | `SOURCE` | целое, `0`–`2` | Исходный источник данных: `0` — неизвестный/другой, `1` — FLARM/LoRa, `2` — ADS-B/DUMP1090. |
| 13 | `HOUR` | целое, `0`–`23` | Час времени исходного сообщения. |
| 14 | `MINUTE` | целое, `0`–`59` | Минута времени исходного сообщения. |
| 15 | `DELAY` | целое, `0`–`65535` | Задержка/возраст исходного сообщения. Текущая версия переносит значение как `uint16_t`; единицу измерения следует согласовать между отправителем и получателем. |

Важно: фактическая функция формирования `_05` передаёт `SOURCE` как `0`, `1` или `2` в соответствии с таблицей выше. При переносе кода следует ориентироваться на работу `exportSignalSource()`, а не на устаревший поясняющий комментарий рядом с ней.

## 3. Типы воздушного судна

Поле `AIRCRAFT_TYPE` имеет следующие значения:

| Значение | Константа | Тип |
|---:|---|---|
| 0 | `AIRCRAFT_TYPE_UNKNOWN` | Неизвестный |
| 1 | `AIRCRAFT_TYPE_GLIDER` | Планер |
| 2 | `AIRCRAFT_TYPE_TOWPLANE` | Буксировщик |
| 3 | `AIRCRAFT_TYPE_HELICOPTER` | Вертолёт |
| 4 | `AIRCRAFT_TYPE_PARACHUTE` | Парашют |
| 5 | `AIRCRAFT_TYPE_DROPPLANE` | Самолёт выброски |
| 6 | `AIRCRAFT_TYPE_HANGGLIDER` | Дельтаплан |
| 7 | `AIRCRAFT_TYPE_PARAGLIDER` | Параплан |
| 8 | `AIRCRAFT_TYPE_POWERED` | Моторный самолёт |
| 9 | `AIRCRAFT_TYPE_JET` | Реактивный самолёт |
| 10 | `AIRCRAFT_TYPE_UFO` | Прочий/неопознанный объект |
| 11 | `AIRCRAFT_TYPE_BALLOON` | Воздушный шар |
| 12 | `AIRCRAFT_TYPE_ZEPPELIN` | Дирижабль |
| 13 | `AIRCRAFT_TYPE_UAV` | БПЛА |
| 14 | `AIRCRAFT_TYPE_RESERVED` | Зарезервировано |
| 15 | `AIRCRAFT_TYPE_STATIC` | Статический объект |

Для `AIRCRAFT_TYPE_STATIC` после разбора необходимо принудительно установить:

```cpp
speed = 0;
course = 0;
verticalRate = 0;
```

Это защищает отображение от ошибочных значений в принятом пакете. На экране такой объект следует рисовать отдельным символом `⊥`, без кружка и без линии курса.

В версии `_08` для связи между двумя устройствами FlyRF через OGNTP действует
дополнение: у статического объекта 28 бит числового имени временно занимают
неиспользуемые поля скорости, курса и вертикальной скорости, а отдельный бит
служит маркером. Получатель `_08` восстанавливает из них внутренний вид
`#` + 7 HEX и затем всё равно устанавливает три параметра движения в ноль.
Это дополнение нужно именно потому, что стандартный OGNTP-пакет положения не
содержит `callsign`; сетевой пакет `$FLYRF` при этом остаётся без изменений.

## 4. Формат `CALLSIGN`

### 4.1. Внутреннее хранение

В FlyRF поле имеет тип строго `char callsign[8]`. Девятого байта для завершающего `NUL` внутри структуры нет.

Нельзя выполнять:

```cpp
strcpy(aircraft.callsign, field); // опасно: strcpy записывает завершающий NUL
```

Безопасное копирование:

```cpp
const size_t length = strlen(field);
if (length > 8) return false;

memset(aircraft.callsign, ' ', sizeof(aircraft.callsign));
memcpy(aircraft.callsign, field, length);
```

Пробелы являются байтами поля и занимают место. Перед проверкой checksum или копированием `CALLSIGN` нельзя выполнять общее `trim()` всей строки.

### 4.2. Текстовое имя

Текстовое имя:

- начинается с латинской буквы;
- содержит не более 8 символов;
- сохраняется без преобразования;
- свободные байты справа заполняются пробелами.

При отображении удаляются только завершающие пробелы и нулевые байты. Начальные и внутренние символы не изменяются.

### 4.3. Числовое имя

Числовое имя:

- вводится как десятичное число длиной до 9 цифр;
- не превышает `268435455`, то есть `0x0FFFFFFF`;
- хранится как `#` и семь HEX-символов;
- занимает ровно 8 байт.

Примеры:

```text
123       -> #000007B
1         -> #0000001
268435455 -> #FFFFFFF
```

Обратное преобразование для WEB/TFT:

```cpp
bool decodeFlyrfCallsign(const char callsign[8], char* output, size_t outputSize)
{
    if (callsign == nullptr || output == nullptr || outputSize == 0) return false;

    // '$' принимается только для чтения данных старых версий FlyRF.
    if (callsign[0] == '#' || callsign[0] == '$')
    {
        uint32_t value = 0;
        for (size_t i = 1; i < 8; ++i)
        {
            int digit = -1;
            if (callsign[i] >= '0' && callsign[i] <= '9') digit = callsign[i] - '0';
            else if (callsign[i] >= 'A' && callsign[i] <= 'F') digit = callsign[i] - 'A' + 10;
            else if (callsign[i] >= 'a' && callsign[i] <= 'f') digit = callsign[i] - 'a' + 10;
            if (digit < 0) return false;
            value = (value << 4) | (uint32_t)digit;
        }
        if (value > 268435455UL) return false;
        snprintf(output, outputSize, "%lu", (unsigned long)value);
        return true;
    }

    size_t length = 8;
    while (length > 0 && (callsign[length - 1] == ' ' || callsign[length - 1] == '\0'))
    {
        --length;
    }
    if (length + 1 > outputSize) return false;
    memcpy(output, callsign, length);
    output[length] = '\0';
    return length != 0;
}
```

Новые передатчики должны формировать только префикс `#`. Префикс `$`
принимается исключительно для чтения настроек и пакетов старых версий FlyRF.
При первом запуске `_08` сохранённое в EEPROM имя `$` + 7 HEX автоматически
переписывается как `#` + те же 7 HEX без изменения числового значения.
Текстовые имена по действующим правилам начинаются с латинской буквы, поэтому
`#` однозначно отличает числовой формат и не конфликтует с началом `$FLYRF`.

## 5. Контрольная сумма

Контрольная сумма — XOR всех байтов тела пакета:

- символ `$` не включается;
- символ `*` не включается;
- два символа checksum не включаются;
- `\r` и `\n` не включаются;
- запятые, пробелы, знак минус и десятичная точка включаются.

```cpp
uint8_t flyrfChecksum(const char* body)
{
    uint8_t checksum = 0;
    while (body != nullptr && *body != '\0')
    {
        checksum ^= (uint8_t)*body++;
    }
    return checksum;
}
```

Для тела:

```text
FLYRF,15200F,2756,#000007B,3000,3000,0,0,0,55.955010,37.231660,15,1,9,44,0
```

результат равен `0x7B`, поэтому окончание строки — `*7B\r\n`.

Проверять checksum необходимо до замены запятых или `*` нулевыми байтами.

## 6. Последовательность разбора

Рекомендуемый алгоритм:

1. Принять UDP-датаграмму в ограниченный буфер.
2. Отклонить датаграмму, которая не помещается целиком. Усечённый пакет разбирать нельзя.
3. Добавить `NUL` только во внешний рабочий буфер. Этот байт не относится к протоколу.
4. Разделить содержимое датаграммы по `\r` и `\n`. Получатель может поддерживать несколько строк в одной датаграмме.
5. Убедиться, что строка начинается с `$`.
6. Найти последний символ `*`.
7. Убедиться, что после `*` находятся ровно два HEX-символа.
8. Вычислить XOR между `$` и `*` и сравнить его с принятым значением.
9. Удалить часть `*HH` только после успешной проверки.
10. Разделить тело по запятым с сохранением пустых полей и пробелов.
11. Проверить, что полей ровно 16, а поле 0 равно `FLYRF`.
12. Преобразовать каждое числовое поле строго: после числа не должно оставаться посторонних символов.
13. Проверить диапазоны из таблицы.
14. Отклонить цель, если одновременно `LAT == 0` и `LON == 0`.
15. Скопировать `CALLSIGN` побайтно, без `strcpy()` и без удаления пробелов.
16. Для статического объекта обнулить скорость, курс и вертикальную скорость.
17. Присвоить локальное время приёма. Оно надёжнее для удаления устаревших записей, чем время из пакета.
18. Обновить существующую цель по адресу либо добавить новую запись.
19. Не принимать собственный адрес устройства как стороннюю цель.

Не рекомендуется использовать обычный `strtok()`/`strtok_r()`, если программа должна сохранять пустые CSV-поля: эти функции могут скрыть последовательные разделители. Надёжнее пройти строку вручную и заменить каждую запятую на `NUL`.

## 7. Переносимый пример C/C++

Ниже приведён независимый от конкретной аппаратной платформы и среды разработки разбор одной строки. Строка передаётся в изменяемом буфере без `\r\n`; функция изменяет этот буфер.

```cpp
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>

static constexpr size_t FLYRF_FIELD_COUNT = 16;
static constexpr uint8_t AIRCRAFT_TYPE_STATIC = 15;

struct FlyrfPacket
{
    uint32_t address;
    uint16_t squawk;
    char callsign[8];
    int altitudeMeters;
    int pressureAltitudeMeters;
    int speed;
    int courseDegrees;
    int verticalRateFpm;
    double latitude;
    double longitude;
    uint8_t aircraftType;
    uint8_t originalSource;
    uint8_t hour;
    uint8_t minute;
    uint16_t delay;
};

static int hexValue(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static bool parseUnsigned(const char* text, unsigned long minimum,
                          unsigned long maximum, unsigned long& result,
                          int base = 10)
{
    if (text == nullptr || *text == '\0' || *text == '+' || *text == '-') return false;
    errno = 0;
    char* end = nullptr;
    const unsigned long value = std::strtoul(text, &end, base);
    if (errno == ERANGE || end == text || *end != '\0') return false;
    if (value < minimum || value > maximum) return false;
    result = value;
    return true;
}

static bool parseSigned(const char* text, long minimum, long maximum, long& result)
{
    if (text == nullptr || *text == '\0') return false;
    errno = 0;
    char* end = nullptr;
    const long value = std::strtol(text, &end, 10);
    if (errno == ERANGE || end == text || *end != '\0') return false;
    if (value < minimum || value > maximum) return false;
    result = value;
    return true;
}

static bool parseReal(const char* text, double minimum, double maximum, double& result)
{
    if (text == nullptr || *text == '\0') return false;
    errno = 0;
    char* end = nullptr;
    const double value = std::strtod(text, &end);
    if (errno == ERANGE || end == text || *end != '\0' || !std::isfinite(value)) return false;
    if (value < minimum || value > maximum) return false;
    result = value;
    return true;
}

static bool verifyChecksum(char* line)
{
    if (line == nullptr || line[0] != '$') return false;

    char* star = std::strrchr(line, '*');
    if (star == nullptr || star <= line + 1) return false;
    if (star[1] == '\0' || star[2] == '\0' || star[3] != '\0') return false;

    const int high = hexValue(star[1]);
    const int low = hexValue(star[2]);
    if (high < 0 || low < 0) return false;

    uint8_t calculated = 0;
    for (char* p = line + 1; p < star; ++p)
    {
        calculated ^= static_cast<uint8_t>(*p);
    }

    const uint8_t received = static_cast<uint8_t>((high << 4) | low);
    if (calculated != received) return false;

    *star = '\0';
    return true;
}

static bool splitFields(char* body, char* fields[FLYRF_FIELD_COUNT])
{
    if (body == nullptr) return false;
    size_t count = 0;
    fields[count++] = body;

    for (char* p = body; *p != '\0'; ++p)
    {
        if (*p != ',') continue;
        if (count >= FLYRF_FIELD_COUNT) return false;
        *p = '\0';
        fields[count++] = p + 1;
    }
    return count == FLYRF_FIELD_COUNT;
}

bool parseFlyrfLine(char* line, FlyrfPacket& packet)
{
    if (!verifyChecksum(line)) return false;

    char* field[FLYRF_FIELD_COUNT] = {};
    if (!splitFields(line + 1, field)) return false;
    if (std::strcmp(field[0], "FLYRF") != 0) return false;

    unsigned long address = 0, squawk = 0, type = 0, source = 0;
    unsigned long hour = 0, minute = 0, delay = 0;
    long altitude = 0, pressureAltitude = 0, speed = 0, course = 0, verticalRate = 0;
    double latitude = 0.0, longitude = 0.0;

    if (!parseUnsigned(field[1], 1, 0xFFFFFF, address, 16) ||
        !parseUnsigned(field[2], 0, 9999, squawk) ||
        std::strlen(field[3]) > 8 ||
        !parseSigned(field[4], -5000, 100000, altitude) ||
        !parseSigned(field[5], -5000, 100000, pressureAltitude) ||
        !parseSigned(field[6], 0, 10000, speed) ||
        !parseSigned(field[7], -360, 720, course) ||
        !parseSigned(field[8], -100000, 100000, verticalRate) ||
        !parseReal(field[9], -90.0, 90.0, latitude) ||
        !parseReal(field[10], -180.0, 180.0, longitude) ||
        !parseUnsigned(field[11], 0, 15, type) ||
        !parseUnsigned(field[12], 0, 2, source) ||
        !parseUnsigned(field[13], 0, 23, hour) ||
        !parseUnsigned(field[14], 0, 59, minute) ||
        !parseUnsigned(field[15], 0, 65535, delay))
    {
        return false;
    }

    if (latitude == 0.0 && longitude == 0.0) return false;

    packet = {};
    packet.address = static_cast<uint32_t>(address);
    packet.squawk = static_cast<uint16_t>(squawk);
    std::memset(packet.callsign, ' ', sizeof(packet.callsign));
    std::memcpy(packet.callsign, field[3], std::strlen(field[3]));
    packet.altitudeMeters = static_cast<int>(altitude);
    packet.pressureAltitudeMeters = static_cast<int>(pressureAltitude);
    packet.speed = static_cast<int>(speed);
    packet.courseDegrees = static_cast<int>(course % 360);
    if (packet.courseDegrees < 0) packet.courseDegrees += 360;
    packet.verticalRateFpm = static_cast<int>(verticalRate);
    packet.latitude = latitude;
    packet.longitude = longitude;
    packet.aircraftType = static_cast<uint8_t>(type);
    packet.originalSource = static_cast<uint8_t>(source);
    packet.hour = static_cast<uint8_t>(hour);
    packet.minute = static_cast<uint8_t>(minute);
    packet.delay = static_cast<uint16_t>(delay);

    if (packet.aircraftType == AIRCRAFT_TYPE_STATIC)
    {
        packet.speed = 0;
        packet.courseDegrees = 0;
        packet.verticalRateFpm = 0;
    }
    return true;
}
```

## 8. Приём UDP

Пример общей схемы приёма UDP во встраиваемой C/C++-системе:

```cpp
constexpr size_t RX_BUFFER_SIZE = 512;
char payload[RX_BUFFER_SIZE];

int packetSize = udp.parsePacket();
if (packetSize > 0)
{
    const int maximum = static_cast<int>(sizeof(payload)) - 1;
    const int requested = packetSize < maximum ? packetSize : maximum;
    const int received = udp.read(reinterpret_cast<uint8_t*>(payload), requested);

    // Обязательно удалить остаток слишком длинной датаграммы из UDP-буфера.
    for (int left = packetSize - (received > 0 ? received : 0); left > 0; --left)
    {
        udp.read();
    }

    if (received > 0 && packetSize <= maximum)
    {
        payload[received] = '\0';

        char* line = payload;
        while (*line != '\0')
        {
            while (*line == '\r' || *line == '\n') ++line;
            if (*line == '\0') break;

            char* end = std::strpbrk(line, "\r\n");
            if (end != nullptr) *end = '\0';

            FlyrfPacket packet;
            if (parseFlyrfLine(line, packet))
            {
                // Передать packet в очередь или обновить базу целей.
            }

            if (end == nullptr) break;
            line = end + 1;
        }
    }
}
```

Если сетевой callback выполняется в другом потоке или прерывании, лучше не менять базу целей прямо в callback. Поместите разобранный объект в потокобезопасную очередь, а базу обновляйте в основном цикле программы.

## 9. Защита от циклической ретрансляции

Если устройство одновременно принимает и передаёт `$FLYRF` в одной локальной сети, простая повторная отправка всех целей создаёт цикл:

```text
устройство A -> устройство B -> устройство A -> ...
```

В принимающей программе необходимо хранить признак происхождения цели, например:

```cpp
enum InternalTrafficSource
{
    SOURCE_UNKNOWN = 0,
    SOURCE_FLARM_LORA = 1,
    SOURCE_ADSB = 2,
    SOURCE_FLYRF_LAN = 3
};
```

После приёма:

```cpp
traffic.internalSource = SOURCE_FLYRF_LAN;
traffic.originalSource = packet.originalSource;
```

Перед отправкой:

```cpp
if (traffic.internalSource == SOURCE_FLYRF_LAN)
{
    return; // не возвращать принятую LAN-цель обратно в LAN
}
```

Лучше хранить `originalSource` и `internalSource` в разных полях. В `FlyRf_Base_26_08_31_08` отдельного поля для исходного источника нет, поэтому после проверки принятого `SOURCE` внутреннее поле цели заменяется значением `TRAFFIC_SOURCE_FLYRF_LAN`.

## 10. Обновление базы целей

После успешного разбора рекомендуется:

- отклонить адрес `0`;
- отклонить адрес собственного устройства;
- применить список заблокированных адресов;
- искать существующую запись по 24-битному адресу;
- при совпадении полностью обновлять параметры и локальное время приёма;
- если новый пакет положения не содержит имени, сохранять ранее принятое по
  тому же адресу поле `callsign`; это важно при совместной работе OGNTP и
  `$FLYRF`, поскольку пакет положения OGNTP не переносит наименование борта;
- новую цель помещать в свободную запись;
- при заполненной таблице заменять самую старую цель;
- удалять записи, не обновлявшиеся заданное время, например 25 секунд;
- расстояние и азимут рассчитывать от локальных координат после обновления `LAT`/`LON`.

Для определения устаревания используйте локальный монотонный таймер, например системный счётчик времени или `std::chrono::steady_clock`, а не только `HOUR`, `MINUTE` или `DELAY` из недоверенного пакета.

## 11. Ограничения формата

Формат является простым CSV без кавычек и экранирования. Поэтому текстовый `CALLSIGN` не должен содержать:

- запятую `,`;
- символы `\r` и `\n`;
- желательно символ `*`;
- символ `#` в первой позиции, если имя не является числовым;
- устаревший числовой префикс `$` в первой позиции текстового имени.

Передатчик и WEB-интерфейс другой программы должны запрещать эти символы. Если необходим произвольный UTF-8-текст, протокол следует расширить: добавить версию формата и безопасное кодирование, например HEX/Base64 или CSV с полноценным экранированием.

## 12. Безопасность и диагностика

Контрольная сумма XOR обнаруживает случайное повреждение, но не защищает от подделки. Для работы вне доверенной локальной сети нужны дополнительные меры: фильтрация IP, отдельная VLAN/VPN, ключ проверки подлинности или криптографическая подпись.

Полезные диагностические счётчики:

- всего принятых UDP-датаграмм;
- слишком длинные датаграммы;
- неверное начало/окончание строки;
- ошибка checksum;
- неверное количество полей;
- ошибка преобразования или диапазона;
- собственный/заблокированный адрес;
- успешно добавленные и обновлённые цели.

Не выводите входной пакет в лог через функции форматирования как готовую форматную строку. Безопасный вариант:

```cpp
printf("RX FLYRF: %s\n", line);
```

## 13. Контрольные испытания

Минимальный набор тестов:

1. Корректный текстовый `CALLSIGN` длиной 1 и 8 символов.
2. Числовые имена `0`, `123`, `268435455` и обратное преобразование.
3. Неверный HEX после `#` в `CALLSIGN`.
4. Правильная строка с checksum в верхнем и нижнем регистре.
5. Изменение одного байта при неизменной checksum — пакет должен быть отклонён.
6. Отсутствие `$`, `*`, одного или обоих символов checksum.
7. 15 и 17 полей вместо 16.
8. Адрес `000000` и адрес больше `FFFFFF`.
9. Широта `90`, `-90`, `90.000001`; долгота `180`, `-180`, `180.000001`.
10. `AIRCRAFT_TYPE_STATIC` с ненулевой скоростью и курсом — после разбора должны быть нули.
11. Пара координат `0,0` — цель должна быть отклонена.
12. Пакет ровно по размеру буфера и пакет на один байт больше.
13. Несколько строк `\r\n` в одной UDP-датаграмме.
14. Повторная цель с тем же адресом — запись должна обновиться, а не дублироваться.
15. Принятая LAN-цель не должна повторно передаваться как `$FLYRF`.

Контрольная корректная строка:

```text
$FLYRF,15200F,2756,#000007B,3000,3000,0,0,0,55.955010,37.231660,15,1,9,44,0*7B
```

Ожидаемый результат:

```text
address             = 0x15200F
squawk              = 2756
callsign raw        = "#000007B"
callsign displayed  = "123"
altitude            = 3000 m
pressure altitude   = 3000 m
speed               = 0
course              = 0
vertical rate       = 0
latitude            = 55.955010
longitude           = 37.231660
aircraft type       = 15 (STATIC)
original source     = 1 (FLARM/LoRa)
hour/minute         = 09:44
delay               = 0
```

## 14. Где находится эталонная реализация

В проекте `FlyRf_Base_26_08_31_08`:

- формирование пакета — `NMEA.cpp`, функция `sendAircraftFLYRF()`;
- checksum передатчика — `NMEA.cpp`, функции `nmeaChecksum()` и `wrapNMEALine()`;
- разбор и проверка — `LANRF.cpp`, функции `verifyAndRemoveNmeaChecksum()` и `parseFlyrfSentence()`;
- разбор UDP-буфера — `LANRF.cpp`, общая функция `LAN_parseNmeaPayload()`;
- приём UDP через Ethernet — `LANRF.cpp`, функция `LAN_loop()`;
- приём UDP через точку доступа Wi-Fi — `WiFiRF.cpp`, функция `WiFi_loop()`;
- типы воздушных судов и структура цели — `Container.h`;
- преобразование `CALLSIGN` — `Callsign.cpp`;
- сохранение уже известного имени при приходе безымянного радиопакета —
  `Container.cpp`, функция `Traffic_Add()`;
- защита от LAN-цикла — `TrafficTypes.h` и проверка в `sendAircraftFLYRF()`.
