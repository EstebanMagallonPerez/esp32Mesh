#include "MeshMessages.h"

#include "MeshCrypto.h"

#include <esp_now.h>
#include <esp_system.h>
#include <esp_wifi.h>

#include <string.h>

namespace {

uint8_t localMAC[6];
uint32_t messageCounter = 0;

struct DuplicateEntry {
    uint8_t sourceID[6];
    uint32_t messageID;
    bool valid;
};

DuplicateEntry duplicateCache[DUPLICATE_CACHE_SIZE] = {};
uint8_t duplicateIndex = 0;

bool transmitPacket(
    const uint8_t* destination,
    const EncryptedPacket& packet
) {
    if (!addPeer(destination))
        return false;

    return esp_now_send(
        destination,
        reinterpret_cast<const uint8_t*>(&packet),
        sizeof(packet)
    ) == ESP_OK;
}

}

void initializeMessages(const uint8_t sourceID[6]) {
    memcpy(localMAC, sourceID, sizeof(localMAC));
    messageCounter = esp_random();
    memset(duplicateCache, 0, sizeof(duplicateCache));
    duplicateIndex = 0;
}

bool addPeer(const uint8_t* mac) {
    if (esp_now_is_peer_exist(mac))
        return true;

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, mac, 6);
    peer.channel = WIFI_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;

    esp_err_t result = esp_now_add_peer(&peer);
    return result == ESP_OK || result == ESP_ERR_ESPNOW_EXIST;
}

bool isDuplicate(const NetworkMessage& message) {
    for (const DuplicateEntry& entry : duplicateCache) {
        if (
            entry.valid &&
            entry.messageID == message.messageID &&
            memcmp(entry.sourceID, message.sourceID, 6) == 0
        ) {
            return true;
        }
    }

    return false;
}

void rememberMessage(const NetworkMessage& message) {
    DuplicateEntry& entry = duplicateCache[duplicateIndex];
    memcpy(entry.sourceID, message.sourceID, 6);
    entry.messageID = message.messageID;
    entry.valid = true;
    duplicateIndex = (duplicateIndex + 1) % DUPLICATE_CACHE_SIZE;
}

bool sendEncryptedMessage(
    const uint8_t* destination,
    const uint8_t* data,
    uint16_t length,
    uint8_t type,
    uint8_t ttl,
    uint8_t flags,
    const uint8_t* radioDestination
) {
    if (length > MAX_PAYLOAD)
        return false;

    NetworkMessage message = {};
    message.networkID = NETWORK_ID;
    memcpy(message.sourceID, localMAC, 6);
    memcpy(message.destinationID, destination, 6);
    message.messageID = ++messageCounter;
    message.type = type;
    message.ttl = ttl;
    message.flags = flags;
    message.length = static_cast<uint8_t>(length);

    if (length > 0)
        memcpy(message.payload, data, length);

    rememberMessage(message);

    EncryptedPacket packet = {};
    if (!encryptMessage(message, packet))
        return false;

    return transmitPacket(radioDestination, packet);
}

bool sendMessage(const uint8_t target[6], const String& data) {
    return sendEncryptedMessage(
        target,
        reinterpret_cast<const uint8_t*>(data.c_str()),
        data.length(),
        MSG_DATA,
        0,
        0,
        target
    );
}

bool sendMessage(
    const uint8_t target[6],
    const String& data,
    uint8_t depth
) {
    if (depth > MAX_DEPTH || data.length() > MAX_PAYLOAD)
        return false;

    return sendEncryptedMessage(
        target,
        reinterpret_cast<const uint8_t*>(data.c_str()),
        data.length(),
        MSG_DATA,
        depth,
        FLAG_MESH,
        BROADCAST_ID
    );
}

bool relayMessage(NetworkMessage& message) {
    if (message.ttl == 0)
        return false;

    message.ttl--;

    EncryptedPacket packet = {};
    if (!encryptMessage(message, packet))
        return false;

    return transmitPacket(BROADCAST_ID, packet);
}

bool sendDiscoveryResponse(const uint8_t* baseStation, const uint8_t* data, uint16_t length) {
    return sendEncryptedMessage(
        baseStation,
        data,
        length,
        MSG_DISCOVERY_RESPONSE,
        MAX_DEPTH,
        FLAG_MESH,
        BROADCAST_ID
    );
}
