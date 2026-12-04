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
#include "Callsign.h"
#include "Container.h"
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

// Дополнительный пакет FlyRF передаётся как OGN Other. Старые прошивки
// штатно игнорируют такие пакеты, а обычный позиционный пакет не меняется.
// Между служебными пакетами передаётся 15 обычных пакетов координат.
static const uint8_t OGN_FLYRF_IDENTITY_VERSION = 1U;
static const uint8_t OGN_FLYRF_IDENTITY_INTERVAL = 16U;
static uint8_t ogn_packets_until_identity = OGN_FLYRF_IDENTITY_INTERVAL - 1U;

struct __attribute__((packed)) OgnFlyRfIdentityPayload
{
  char magic[4];
  uint8_t version;
  uint8_t aircraft_type;
  uint8_t reserved[2];
  char callsign[8];
};

static_assert(sizeof(OgnFlyRfIdentityPayload) == sizeof(ogn_tx_pkt.Packet.Data),
              "FlyRF OGN identity payload must occupy 16 bytes");

static bool isFlyRfIdentityPacket(const OGN_Packet& packet,
                                  OgnFlyRfIdentityPayload& payload)
{
  memcpy(&payload, packet.Data, sizeof(payload));
  return payload.magic[0] == 'F' && payload.magic[1] == 'R' &&
         payload.magic[2] == 'I' && payload.magic[3] == 'D' &&
         payload.version == OGN_FLYRF_IDENTITY_VERSION &&
         Callsign_isStoredValueValid(payload.callsign);
}

static bool shouldSendFlyRfIdentity(const ufo_t *aircraft)
{
  if (aircraft == nullptr ||
      !Callsign_isStoredValueValid(aircraft->callsign))
  {
    ogn_packets_until_identity = OGN_FLYRF_IDENTITY_INTERVAL - 1U;
    return false;
  }

  if (ogn_packets_until_identity > 0U)
  {
    --ogn_packets_until_identity;
    return false;
  }

  ogn_packets_until_identity = OGN_FLYRF_IDENTITY_INTERVAL - 1U;
  return true;
}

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

  if (ogn_rx_pkt.Packet.Header.Other)
  {
    // Служебный пакет не шифруется: снимаем стандартное OGN-отбеливание,
    // проверяем сигнатуру и обновляем только callsign существующей цели.
    if (ogn_rx_pkt.Packet.Header.Encrypted)
    {
      return false;
    }

    ogn_rx_pkt.Packet.Dewhiten();
    OgnFlyRfIdentityPayload identity = {};
    if (isFlyRfIdentityPacket(ogn_rx_pkt.Packet, identity) &&
        ogn_rx_pkt.Packet.Header.Address != this_aircraft->addr)
    {
      Traffic_UpdateCallsign(ogn_rx_pkt.Packet.Header.Address,
                             identity.callsign);
    }
    return false;
  }

  if (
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
  fop->aircraft_type = ogn_rx_pkt.Packet.Position.AcftType;
  fop->course    = ogn_rx_pkt.Packet.DecodeHeading() * 0.1;
  fop->speed     = (ogn_rx_pkt.Packet.DecodeSpeed() * 0.1) / _GPS_MPS_PER_KNOT;
  fop->vs        = (ogn_rx_pkt.Packet.DecodeClimbRate() * 0.1) * (_GPS_FEET_PER_METER * 60.0);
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
  const bool sendIdentity = shouldSendFlyRfIdentity(this_aircraft);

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
  ogn_tx_pkt.Packet.Header.Other    = sendIdentity ? 1U : 0U;

#if !defined(FLYRF_ADDRESS)
  ogn_tx_pkt.Packet.Header.AddrType = ADDR_TYPE_ANONYMOUS;
#else
  ogn_tx_pkt.Packet.Header.AddrType = (this_aircraft->addr == FLYRF_ADDRESS ?
                                      ADDR_TYPE_ICAO : ADDR_TYPE_ANONYMOUS);
#endif

#if defined(USE_OGN_ENCRYPTION)
  if (!sendIdentity && (key[0] || key[1] || key[2] || key[3]))
    ogn_tx_pkt.Packet.Header.Encrypted = 1;
  else
#endif
    ogn_tx_pkt.Packet.Header.Encrypted = 0;

  ogn_tx_pkt.Packet.calcAddrParity();

  if (sendIdentity)
  {
    OgnFlyRfIdentityPayload identity = {};
    identity.magic[0] = 'F';
    identity.magic[1] = 'R';
    identity.magic[2] = 'I';
    identity.magic[3] = 'D';
    identity.version = OGN_FLYRF_IDENTITY_VERSION;
    identity.aircraft_type = this_aircraft->aircraft_type;
    memcpy(identity.callsign, this_aircraft->callsign,
           sizeof(identity.callsign));
    memcpy(ogn_tx_pkt.Packet.Data, &identity, sizeof(identity));
  }
  else
  {
    ogn_tx_pkt.Packet.Position.AcftType = (int16_t) this_aircraft->aircraft_type;
    ogn_tx_pkt.Packet.Position.Stealth  = (int16_t) this_aircraft->stealth;
    ogn_tx_pkt.Packet.Position.Time     = second();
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
