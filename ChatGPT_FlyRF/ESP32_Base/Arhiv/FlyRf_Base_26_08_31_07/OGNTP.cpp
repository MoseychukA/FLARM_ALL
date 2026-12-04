/*
  Модуль OGNTP.cpp
  Назначение:
  - Поддержка протокола OGNTP для LoRa-обмена.

  Основные задачи модуля:
  - Описывать параметры радиопротокола OGNTP.
  - Кодировать данные нашего самолета в формат OGNTP.
  - Декодировать принятые пакеты и извлекать данные сторонних целей.
*/


#include <stdint.h>

#include <protocol.h>
#include <TimeLib.h>
#include "RF.h"
#include "EEPROMRF.h"
#include <TinyGPS++.h>

const rf_proto_desc_t ogntp_proto_desc = {
  .name            = "OGNTP",
  .type            = RF_PROTOCOL_OGNTP,
  .modulation_type = RF_MODULATION_TYPE_2FSK,
  .preamble_type   = OGNTP_PREAMBLE_TYPE,
  .preamble_size   = OGNTP_PREAMBLE_SIZE,
  .syncword        = OGNTP_SYNCWORD,
  .syncword_size   = OGNTP_SYNCWORD_SIZE,
  .net_id          = 0x0000, /* not in use */
  .payload_type    = RF_PAYLOAD_INVERTED,
  .payload_size    = OGNTP_PAYLOAD_SIZE,
  .payload_offset  = 0,
  .crc_type        = OGNTP_CRC_TYPE,
  .crc_size        = OGNTP_CRC_SIZE,

  .bitrate         = RF_BITRATE_100KBPS,
  .deviation       = RF_FREQUENCY_DEVIATION_50KHZ,
  .whitening       = RF_WHITENING_MANCHESTER,
  .bandwidth       = RF_RX_BANDWIDTH_SS_125KHZ,

  .air_time        = OGNTP_AIR_TIME,

#if defined(USE_TIME_SLOTS)
  .tm_type         = RF_TIMING_2SLOTS_PPS_SYNC,
#else
  .tm_type         = RF_TIMING_INTERVAL,
#endif
  .tx_interval_min = OGNTP_TX_INTERVAL_MIN,  // 600
  .tx_interval_max = OGNTP_TX_INTERVAL_MAX,  // 1400
  .slot0           = {400,  800},
  .slot1           = {800, 1200}
};

static GPS_Position pos;
static OGN_TxPacket ogn_tx_pkt;
static OGN_RxPacket ogn_rx_pkt;

// Для статического объекта поля движения не используются. FlyRF помещает в
// них 28 бит числового callsign; старший бит ClimbRate и байт TurnRate=0xA5
// служат маркером, чтобы не принять обычные данные движения за имя.
// Формат не меняет длину OGNTP-пакета и распознается только для AcftType=15.
static const uint16_t OGN_STATIC_CALLSIGN_MARKER = 0x0100U;
static const uint8_t OGN_STATIC_CALLSIGN_MAGIC = 0xA5U;

static int8_t ognCallsignHexValue(char c)
{
  if (c >= '0' && c <= '9') return (int8_t)(c - '0');
  if (c >= 'A' && c <= 'F') return (int8_t)(c - 'A' + 10);
  if (c >= 'a' && c <= 'f') return (int8_t)(c - 'a' + 10);
  return -1;
}

static bool decodeStoredNumericCallsign(const char callsign[8], uint32_t& value)
{
  if (callsign == nullptr || callsign[0] != '$') return false;

  uint32_t decoded = 0U;
  for (size_t i = 1U; i < 8U; ++i)
  {
    const int8_t digit = ognCallsignHexValue(callsign[i]);
    if (digit < 0) return false;
    decoded = (decoded << 4U) | (uint32_t)digit;
  }
  if (decoded > 0x0FFFFFFFUL) return false;
  value = decoded;
  return true;
}

static void restoreStoredNumericCallsign(uint32_t value, char callsign[8])
{
  char encoded[9] = {};
  snprintf(encoded, sizeof(encoded), "$%07lX", (unsigned long)(value & 0x0FFFFFFFUL));
  memcpy(callsign, encoded, 8U);
}

static_assert(AIRCRAFT_TYPE_STATIC == 0x0F,
              "OGN AcftType is a 4-bit field; static target must be type 15");

void ogntp_init()
{
  pos.Clear();
  ogn_rx_pkt.Clear();
}

void ogntp_fini()
{

}

// - key: Параметр геометрии, координаты, размера или угла.
bool ogntp_decode(void *pkt, ufo_t *this_aircraft, ufo_t *fop) {

  uint32_t *key = settings->igc_key;

  ogn_rx_pkt.recvBytes((uint8_t *) pkt);

/* that has been alreay done by RFHelper */
//  if (ogn_rx_pkt.checkFEC()) {
//    return false;
//  }

  if ( ogn_rx_pkt.Packet.Header.Other ||
#if defined(USE_OGN_ENCRYPTION)
      (ogn_rx_pkt.Packet.Header.Encrypted &&
       !(key[0] || key[1] || key[2] || key[3]))
#else
       ogn_rx_pkt.Packet.Header.Encrypted
#endif
     ) {
    return false;
  }

#if !defined(FLYRF_ADDRESS)
  uint8_t addr_type = ADDR_TYPE_ANONYMOUS;
#else
  uint8_t addr_type = (this_aircraft->addr == FLYRF_ADDRESS ?
                        ADDR_TYPE_ICAO : ADDR_TYPE_ANONYMOUS);
#endif

  /* ignore this device own (relayed) packets */
  if ((ogn_rx_pkt.Packet.Header.Address    == this_aircraft->addr) &&
      (ogn_rx_pkt.Packet.Header.AddrType   == addr_type          ) &&
      (ogn_rx_pkt.Packet.Header.RelayCount > 0 )) {
    return false;
  }

#if defined(USE_OGN_ENCRYPTION)
  if (ogn_rx_pkt.Packet.Header.Encrypted)
    ogn_rx_pkt.Packet.Decrypt(key);
  else
#endif
    ogn_rx_pkt.Packet.Dewhiten();

  fop->protocol  = RF_PROTOCOL_OGNTP;

  fop->addr      = ogn_rx_pkt.Packet.Header.Address;
  fop->latitude  = ogn_rx_pkt.Packet.DecodeLatitude() * 0.0001/60;
  fop->longitude = ogn_rx_pkt.Packet.DecodeLongitude() * 0.0001/60;
  fop->altitude  = (float) ogn_rx_pkt.Packet.DecodeAltitude();
  fop->pressure_altitude = (float) ogn_rx_pkt.Packet.DecodeStdAltitude();
  // AcftType occupies four bits in the received OGN position packet.
  // Preserve that received type explicitly so the radar can select the
  // inverted-T glyph for AIRCRAFT_TYPE_STATIC instead of the moving circle.
  fop->aircraft_type = (uint8_t)(ogn_rx_pkt.Packet.Position.AcftType & 0x0FU);
  if (fop->aircraft_type == AIRCRAFT_TYPE_STATIC)
  {
    const uint16_t rawClimb = (uint16_t)ogn_rx_pkt.Packet.Position.ClimbRate;
    if ((rawClimb & OGN_STATIC_CALLSIGN_MARKER) != 0U &&
        ogn_rx_pkt.Packet.Position.TurnRate == OGN_STATIC_CALLSIGN_MAGIC)
    {
      const uint32_t number =
          (uint32_t)ogn_rx_pkt.Packet.Position.Speed |
          ((uint32_t)ogn_rx_pkt.Packet.Position.Heading << 10U) |
          ((uint32_t)(rawClimb & 0x00FFU) << 20U);
      restoreStoredNumericCallsign(number, fop->callsign);
    }

    // Закодированные биты никогда не должны превращаться на экране или в
    // выходном $FLYRF в скорость, курс либо вертикальную скорость.
    fop->course = 0.0f;
    fop->speed = 0.0f;
    fop->vs = 0.0f;
    fop->vert_rate = 0;
  }
  else
  {
    fop->course = ogn_rx_pkt.Packet.DecodeHeading() * 0.1;
    fop->speed = (ogn_rx_pkt.Packet.DecodeSpeed() * 0.1) / _GPS_MPS_PER_KNOT;
    fop->vs = (ogn_rx_pkt.Packet.DecodeClimbRate() * 0.1) * (_GPS_FEET_PER_METER * 60.0);
  }
  fop->hdop      = (ogn_rx_pkt.Packet.DecodeDOP() + 10) * 10;

  fop->addr_type = ogn_rx_pkt.Packet.Header.AddrType;
  fop->timestamp = this_aircraft->timestamp;

  fop->stealth   = ogn_rx_pkt.Packet.Position.Stealth;
  fop->no_track  = 0;
  //fop->ns[0] = 0; fop->ns[1] = 0;
  //fop->ns[2] = 0; fop->ns[3] = 0;
  //fop->ew[0] = 0; fop->ew[1] = 0;
  //fop->ew[2] = 0; fop->ew[3] = 0;

  return true;
}

// - key: Параметр геометрии, координаты, размера или угла.
size_t ogntp_encode(void *pkt, ufo_t *this_aircraft) {

  uint32_t *key = settings->igc_key;

  pos.Latitude  = (int32_t) (this_aircraft->latitude * 600000);
  pos.Longitude = (int32_t) (this_aircraft->longitude * 600000);
  pos.Altitude  = (int32_t) (this_aircraft->altitude * 10);
  if (this_aircraft->pressure_altitude != 0.0) {
    pos.StdAltitude = (int32_t) (this_aircraft->pressure_altitude * 10);
    pos.ClimbRate = this_aircraft->stealth ?
                    0 : (int32_t) (this_aircraft->vs / (_GPS_FEET_PER_METER * 6.0));
  }
  pos.Heading = (int16_t) (this_aircraft->course * 10);
  pos.Speed   = (int16_t) (this_aircraft->speed * 10 * _GPS_MPS_PER_KNOT);
  pos.HDOP    = (uint8_t) (this_aircraft->hdop / 10);

  pos.Encode(ogn_tx_pkt.Packet);

  ogn_tx_pkt.Packet.HeaderWord      = 0;
  ogn_tx_pkt.Packet.Header.Address  = this_aircraft->addr;

#if !defined(FLYRF_ADDRESS)
  ogn_tx_pkt.Packet.Header.AddrType = ADDR_TYPE_ANONYMOUS;
#else
  ogn_tx_pkt.Packet.Header.AddrType = (this_aircraft->addr == FLYRF_ADDRESS ?
                                      ADDR_TYPE_ICAO : ADDR_TYPE_ANONYMOUS);
#endif

#if defined(USE_OGN_ENCRYPTION)
  if (key[0] || key[1] || key[2] || key[3])
    ogn_tx_pkt.Packet.Header.Encrypted = 1;
  else
#endif
    ogn_tx_pkt.Packet.Header.Encrypted = 0;

  ogn_tx_pkt.Packet.calcAddrParity();

  ogn_tx_pkt.Packet.Position.AcftType =
      (int16_t)(this_aircraft->aircraft_type & 0x0FU);
  ogn_tx_pkt.Packet.Position.Stealth  = (int16_t) this_aircraft->stealth;
  ogn_tx_pkt.Packet.Position.Time     = second();

  if ((this_aircraft->aircraft_type & 0x0FU) == AIRCRAFT_TYPE_STATIC)
  {
    uint32_t number = 0U;
    if (decodeStoredNumericCallsign(this_aircraft->callsign, number))
    {
      ogn_tx_pkt.Packet.Position.Speed = (uint16_t)(number & 0x03FFU);
      ogn_tx_pkt.Packet.Position.Heading = (uint16_t)((number >> 10U) & 0x03FFU);
      ogn_tx_pkt.Packet.Position.ClimbRate =
          (uint16_t)(OGN_STATIC_CALLSIGN_MARKER | ((number >> 20U) & 0x00FFU));
      ogn_tx_pkt.Packet.Position.TurnRate = OGN_STATIC_CALLSIGN_MAGIC;
    }
  }

#if defined(USE_OGN_ENCRYPTION)
  if (ogn_tx_pkt.Packet.Header.Encrypted)
    ogn_tx_pkt.Packet.Encrypt(key);
  else
#endif
    ogn_tx_pkt.Packet.Whiten();

  ogn_tx_pkt.calcFEC();

  memcpy((void *) pkt,  ogn_tx_pkt.Byte(), ogn_tx_pkt.Bytes);
  return (ogn_tx_pkt.Bytes);
}
