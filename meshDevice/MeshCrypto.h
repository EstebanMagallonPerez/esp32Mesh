#ifndef MESH_CRYPTO_H
#define MESH_CRYPTO_H

#include "MeshProtocol.h"

void initializeEncryption();
bool encryptMessage(const NetworkMessage& message, EncryptedPacket& packet);
bool decryptMessage(const EncryptedPacket& packet, NetworkMessage& message);

#endif
