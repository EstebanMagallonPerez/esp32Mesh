#ifndef MESH_PROTOCOL_H
#define MESH_PROTOCOL_H

#include <esp_now.h>
#include <stdint.h>

static constexpr uint32_t NETWORK_ID = 0x00000004;
static constexpr uint8_t WIFI_CHANNEL = 1;
static constexpr uint8_t MAX_DEPTH = 8;
static constexpr uint8_t MAX_PAYLOAD = 190;
static constexpr uint8_t MSG_DATA = 1;
static constexpr uint8_t MSG_DISCOVERY_PING = 2;
static constexpr uint8_t MSG_DISCOVERY_RESPONSE = 3;
static constexpr uint8_t FLAG_MESH = 0x01;
static constexpr uint8_t DUPLICATE_CACHE_SIZE = 64;

static const uint8_t BROADCAST_ID[6] = {
    0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF
};

#pragma pack(push, 1)

struct NetworkMessage {
    uint32_t networkID;
    uint8_t sourceID[6];
    uint8_t destinationID[6];
    uint32_t messageID;
    uint8_t ttl;
    uint8_t type;
    uint8_t flags;
    uint8_t length;
    uint8_t payload[MAX_PAYLOAD];
};

struct EncryptedPacket {
    uint8_t nonce[12];
    uint8_t ciphertext[sizeof(NetworkMessage)];
    uint8_t tag[16];
};

#pragma pack(pop)

static_assert(
    sizeof(EncryptedPacket) <= ESP_NOW_MAX_DATA_LEN,
    "Packet exceeds ESP-NOW v1 maximum payload"
);

#endif
