#ifndef MESH_MESSAGES_H
#define MESH_MESSAGES_H

#include "MeshProtocol.h"

#include <Arduino.h>

void initializeMessages(const uint8_t sourceID[6]);
bool addPeer(const uint8_t* mac);
bool isDuplicate(const NetworkMessage& message);
void rememberMessage(const NetworkMessage& message);

bool sendEncryptedMessage(
    const uint8_t* destination,
    const uint8_t* data,
    uint16_t length,
    uint8_t type,
    uint8_t ttl,
    uint8_t flags,
    const uint8_t* radioDestination
);
bool sendMessage(const uint8_t target[6], const String& data);
bool sendMessage(const uint8_t target[6], const String& data, uint8_t depth);
bool relayMessage(NetworkMessage& message);
bool sendDiscoveryResponse(const uint8_t* baseStation, const uint8_t* data, uint16_t length);

#endif
