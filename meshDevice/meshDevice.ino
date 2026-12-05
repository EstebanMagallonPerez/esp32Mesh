
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_system.h>
#include <Preferences.h>
#include <mbedtls/gcm.h>

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include <string.h>

// ============================================================
// CONFIGURATION
// ============================================================
#define LED_PIN 15
const int BUTTON_PIN = 0;

//#define DEVICE_ROLE_BASE
#define DEVICE_ROLE_NODE

// Both versions must use the same settings.

static constexpr uint32_t NETWORK_ID = 0x00000004;
static constexpr uint8_t WIFI_CHANNEL = 1;

static constexpr uint8_t MAX_DEPTH = 8;
static constexpr uint8_t MAX_PAYLOAD = 190;

static constexpr uint8_t MSG_DATA = 1;
static constexpr uint8_t MSG_DISCOVERY_PING = 2;
static constexpr uint8_t MSG_DISCOVERY_RESPONSE = 3;

static constexpr uint8_t FLAG_MESH = 0x01;

static constexpr uint8_t DUPLICATE_CACHE_SIZE = 64;
static constexpr uint8_t RX_QUEUE_SIZE = 12;

static constexpr uint32_t DISCOVERY_TIMEOUT = 4000;


static const uint8_t NETWORK_KEY[32] = {
    0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x04
};

// ============================================================
// CONSTANTS
// ============================================================
//Used for broadcasting a message to all devices
static const uint8_t BROADCAST_ID[6] = {
    0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF
};

// ============================================================
// PACKET STRUCTURES
// ============================================================

#pragma pack(push, 1)

// Entire message is encrypted.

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

// Only this structure travels over ESP-NOW.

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

// 12 + 214 + 16 = 242 bytes? 
// Actual NetworkMessage size is 214 bytes.
// Total encrypted packet size is 242 bytes.

// ============================================================
// GLOBAL STATE
// ============================================================

// Local device identifier.

uint8_t localMAC[6];

// Message counter.

uint32_t messageCounter = 0;

// AES-GCM nonce generation.
// Each device uses its own random boot prefix.

uint8_t noncePrefix[8];
uint32_t nonceCounter = 0;

// ============================================================
// DUPLICATE CACHE
// ============================================================

struct DuplicateEntry {
    uint8_t sourceID[6];
    uint32_t messageID;
    bool valid;
};

DuplicateEntry duplicateCache[DUPLICATE_CACHE_SIZE] = {};

uint8_t duplicateIndex = 0;

// ============================================================
// RECEIVE QUEUE
// ============================================================

struct ReceivedPacket {
    uint8_t senderMAC[6];
    uint16_t length;
    uint8_t data[ESP_NOW_MAX_DATA_LEN];
};

QueueHandle_t receiveQueue = nullptr;

#ifdef DEVICE_ROLE_NODE
uint8_t baseStationMAC[6];
char baseStationMACString[18];
bool baseStationKnown = false;
Preferences statePreferences;
bool stateStorageReady = false;
bool switchState = false;
#endif

// ============================================================
// MESH DISCOVERY
// ============================================================

#ifdef DEVICE_ROLE_BASE

static constexpr uint8_t MAX_DISCOVERED_DEVICES = 64;
uint8_t discoveredDevices[MAX_DISCOVERED_DEVICES][6];
uint8_t discoveredCount = 0;
bool discoveryRunning = false;

#endif

// ============================================================
// IDENTIFIER HELPERS
// ============================================================

bool isBroadcast(const uint8_t* id) {
    return memcmp(id, BROADCAST_ID, 6) == 0;
}

bool isMe(const uint8_t* id) {
    return memcmp(id, localMAC, 6) == 0;
}

bool sameMAC(
    const uint8_t* a,
    const uint8_t* b
) {

    return memcmp(a, b, 6) == 0;
}

void formatMAC(
    const uint8_t* mac,
    char* output,
    size_t outputSize
) {

    snprintf(
        output,
        outputSize,
        "%02X:%02X:%02X:%02X:%02X:%02X",
        mac[0], mac[1], mac[2],
        mac[3], mac[4], mac[5]
    );
}

bool parseMAC(
    const String& input,
    uint8_t* mac
) {
    unsigned int values[6];

    if (sscanf(
        input.c_str(),
        "%x:%x:%x:%x:%x:%x",
        &values[0],
        &values[1],
        &values[2],
        &values[3],
        &values[4],
        &values[5]
    ) != 6) {

        return false;
    }

    for (int i = 0; i < 6; i++)
        mac[i] = (uint8_t)values[i];

    return true;
}

// ============================================================
// DUPLICATE DETECTION
// ============================================================

bool isDuplicate(const NetworkMessage& message) {

    for (int i = 0; i < DUPLICATE_CACHE_SIZE; i++) {
        const DuplicateEntry& entry = duplicateCache[i];

        if (
            entry.valid &&
            entry.messageID == message.messageID &&
            sameMAC(entry.sourceID, message.sourceID)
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

// ============================================================
// ENCRYPTION INITIALIZATION
// ============================================================

void initializeEncryption() {
    esp_fill_random(
        noncePrefix,
        sizeof(noncePrefix)
    );
    nonceCounter = 0;
    messageCounter = esp_random();
}

bool generateNonce(uint8_t* nonce) {
    if (nonceCounter == UINT32_MAX)
        return false;

    memcpy(nonce, noncePrefix, 8);
    uint32_t counter = nonceCounter++;
    memcpy(nonce + 8, &counter, 4);

    return true;
}

int prepCryptoContext(mbedtls_gcm_context* ctx) {
    mbedtls_gcm_init(ctx);

    int result = mbedtls_gcm_setkey(
        ctx,
        MBEDTLS_CIPHER_ID_AES,
        NETWORK_KEY,
        256
    );

    return result;
}

// ============================================================
// ENCRYPTION/DECRYPTION FUNCTIONS
// ============================================================

bool encryptMessage(
    const NetworkMessage& message,
    EncryptedPacket& packet
) {
    if (message.length > MAX_PAYLOAD || !generateNonce(packet.nonce))
        return false;

    mbedtls_gcm_context ctx;
    int result = prepCryptoContext(&ctx);

    if (result == 0) {

        result = mbedtls_gcm_crypt_and_tag(
            &ctx,
            MBEDTLS_GCM_ENCRYPT,
            sizeof(NetworkMessage),
            packet.nonce,
            sizeof(packet.nonce),
            nullptr,
            0,
            (const uint8_t*)&message,
            packet.ciphertext,
            sizeof(packet.tag),
            packet.tag
        );
    }

    mbedtls_gcm_free(&ctx);

    return result == 0;
}

bool decryptMessage(
    const EncryptedPacket& packet,
    NetworkMessage& message
) {

    mbedtls_gcm_context ctx;
    int result = prepCryptoContext(&ctx);

    if (result == 0) {

        result = mbedtls_gcm_auth_decrypt(
            &ctx,
            sizeof(NetworkMessage),
            packet.nonce,
            sizeof(packet.nonce),
            nullptr,
            0,
            packet.tag,
            sizeof(packet.tag),
            packet.ciphertext,
            (uint8_t*)&message
        );
    }

    mbedtls_gcm_free(&ctx);

    if (result != 0 || message.length > MAX_PAYLOAD)
        return false;

    return true;
}

// ============================================================
// ESP-NOW PEER MANAGEMENT
// ============================================================

bool addPeer(const uint8_t* mac) {

    if (esp_now_is_peer_exist(mac))
        return true;

    esp_now_peer_info_t peer = {};

    memcpy(peer.peer_addr, mac, 6);
    peer.channel = WIFI_CHANNEL;
    peer.ifidx = WIFI_IF_STA;

    // Application-layer encryption is used.
    peer.encrypt = false;

    esp_err_t result = esp_now_add_peer(&peer);

    return result == ESP_OK ||
           result == ESP_ERR_ESPNOW_EXIST;
}

// ============================================================
// LOW LEVEL TRANSMISSION
// ============================================================

bool transmitPacket(
    const uint8_t* destination,
    const EncryptedPacket& packet
) {

    if (!addPeer(destination))
        return false;

    return esp_now_send(destination, (const uint8_t*)&packet, sizeof(packet)) == ESP_OK;
}

// ============================================================
// INTERNAL MESSAGE SENDER
// ============================================================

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
    message.length = (uint8_t)length;

    if (length > 0) {
        memcpy(message.payload, data, length);
    }

    rememberMessage(message);
    EncryptedPacket packet = {};
    if (!encryptMessage(message, packet))
        return false;

    return transmitPacket(radioDestination, packet);
}

// ============================================================
// PUBLIC API: SEND MESSAGE
// ============================================================

bool sendMessage(
    const uint8_t target[6],
    const String& data
) {

    return sendEncryptedMessage(
        target,
        (const uint8_t*)data.c_str(),
        data.length(),
        MSG_DATA,
        0,
        0,
        target
    );
}

// Mesh transmission.
// Depth represents the maximum number of relay hops.

bool sendMessage(
    const uint8_t target[6],
    const String& data,
    uint8_t depth
) {
    if (depth > MAX_DEPTH || data.length() > MAX_PAYLOAD)
        return false;

    return sendEncryptedMessage(
        target,
        (const uint8_t*)data.c_str(),
        data.length(),
        MSG_DATA,
        depth,
        FLAG_MESH,
        BROADCAST_ID
    );
}

// ============================================================
// RELAY
// ============================================================

bool relayMessage(NetworkMessage& message) {

    if (message.ttl == 0)
        return false;
    message.ttl--;

    EncryptedPacket packet = {};
    if (!encryptMessage(message, packet))
        return false;

    return transmitPacket(BROADCAST_ID, packet);
}

// ============================================================
// APPLICATION MESSAGE HANDLER
// ============================================================

// Internal application handler.
// Add your device-specific logic here.

void processApplicationMessage(
    const NetworkMessage& message
) {
    char mac[18];
    formatMAC(
        message.sourceID,
        mac,
        sizeof(mac)
    );

    String payload;

    for (int i = 0; i < message.length; i++) {
        payload += (char)message.payload[i];
    }

#ifdef DEVICE_ROLE_BASE

    Serial.printf(
        "RX|%s|%s\n",
        mac,
        payload.c_str()
    );

#else
    if(payload == "TOGGLE"){
        toggle();
    }
    if(payload == "TRUE"){
        setState(true);
    }
    if(payload == "FALSE"){
        setState(false);
    }
    Serial.printf(
        "MESSAGE FROM %s: %s\n",
        mac,
        payload.c_str()
    );

#endif
}

// ============================================================
// DISCOVERY RESPONSE
// ============================================================

void sendDiscoveryResponse(
    const uint8_t* baseStation
) {
    sendEncryptedMessage(
        baseStation,
        nullptr,
        0,
        MSG_DISCOVERY_RESPONSE,
        MAX_DEPTH,
        FLAG_MESH,
        BROADCAST_ID
    );
}

// ============================================================
// DISCOVERY DEVICE REGISTRATION
// ============================================================

#ifdef DEVICE_ROLE_BASE

void registerDiscoveredDevice(
    const uint8_t* mac
) {
    // Ignore the base station itself.
    if (isMe(mac))
        return;

    // Ignore existing entries.
    for (int i = 0; i < discoveredCount; i++) {
        if (sameMAC(discoveredDevices[i], mac))
            return;
    }

    if (discoveredCount >= MAX_DISCOVERED_DEVICES)
        return;

    memcpy(discoveredDevices[discoveredCount], mac, 6);
    discoveredCount++;

    char formatted[18];

    formatMAC(mac, formatted, sizeof(formatted));

    // Machine-readable PC output.
    Serial.printf("MESH_DEVICE|%s\n", formatted);
}

#endif

// ============================================================
// MESSAGE ROUTING
// ============================================================

void handleNetworkMessage(
    NetworkMessage& message
) {

    if (message.networkID != NETWORK_ID || isDuplicate(message))
        return;

    rememberMessage(message);

    bool broadcast = isBroadcast(message.destinationID);
    bool addressedToMe = isMe(message.destinationID);

    if (broadcast || addressedToMe) {
        switch (message.type) {
            case MSG_DATA:
                processApplicationMessage(message);
                break;
            case MSG_DISCOVERY_PING:
#ifndef DEVICE_ROLE_BASE
                memcpy(baseStationMAC, message.sourceID, 6);
                formatMAC(
                    baseStationMAC,
                    baseStationMACString,
                    sizeof(baseStationMACString)
                );
                baseStationKnown = true;
                sendDiscoveryResponse(message.sourceID);
#endif
                break;
            case MSG_DISCOVERY_RESPONSE:
#ifdef DEVICE_ROLE_BASE
                if (discoveryRunning) {
                    registerDiscoveredDevice(message.sourceID);
                }
#endif
                break;
        }
    }

    bool shouldRelay = (message.flags & FLAG_MESH) && message.ttl > 0 && (broadcast || !addressedToMe);

    if (shouldRelay) {
        relayMessage(message);
    }
}

// ============================================================
// ESP-NOW RECEIVE CALLBACK
// ============================================================

void onDataReceived(
    const esp_now_recv_info_t* info,
    const uint8_t* data,
    int length
) {
    if (length != sizeof(EncryptedPacket) || receiveQueue == nullptr)
        return;

    ReceivedPacket packet = {};

    memcpy(packet.senderMAC, info->src_addr, 6);
    packet.length = length;

    memcpy(packet.data, data, length);

    // If the queue is full, drop the packet.
    xQueueSend(receiveQueue, &packet, 0);
}

// ============================================================
// NETWORK MESSAGE SERVICE
// ============================================================

void serviceNetwork() {

    ReceivedPacket incoming;

    while (xQueueReceive(receiveQueue, &incoming, 0) == pdTRUE) {

        if (incoming.length != sizeof(EncryptedPacket)) {
            Serial.println("ERR|PACKET_SIZE");
            continue;
        }

        EncryptedPacket packet;

        memcpy(&packet, incoming.data, sizeof(packet));

        NetworkMessage message = {};

        if (!decryptMessage(packet, message)) {
            Serial.println("ERR|DECRYPT");
            continue;
        }

        if (message.networkID != NETWORK_ID) {
            Serial.println("ERR|NETWORK_ID");
            continue;
        }

        handleNetworkMessage(message);
    }
}

// ============================================================
// NETWORK INITIALIZATION
// ============================================================

void initializeNetwork() {

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();

    esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);

    esp_wifi_get_mac(WIFI_IF_STA, localMAC);

    char mac[18];

    formatMAC(localMAC, mac, sizeof(mac));

    Serial.printf("DEVICE_MAC|%s\n",mac);

    receiveQueue = xQueueCreate(RX_QUEUE_SIZE,sizeof(ReceivedPacket));

    if (receiveQueue == nullptr) {
        Serial.println("ERR|QUEUE_INIT");
        while (true)
            delay(1000);
    }

    if (esp_now_init() != ESP_OK) {
        Serial.println("ERR|ESPNOW_INIT");
        while (true)
            delay(1000);
    }

    if (!addPeer(BROADCAST_ID)) {
        Serial.println("ERR|BROADCAST_PEER");
        while (true)
            delay(1000);
    }

    initializeEncryption();
    esp_now_register_recv_cb(onDataReceived);

    Serial.println("NETWORK_READY");
}

// ============================================================
// BASE STATION: MESH DISCOVERY
// ============================================================

#ifdef DEVICE_ROLE_BASE

void detectMesh() {

    if (discoveryRunning)
        return;

    discoveredCount = 0;
    discoveryRunning = true;
    Serial.println("MESH_BEGIN");

    // Broadcast a discovery request.
    bool sent = sendEncryptedMessage(
        BROADCAST_ID,
        nullptr,
        0,
        MSG_DISCOVERY_PING,
        MAX_DEPTH,
        FLAG_MESH,
        BROADCAST_ID
    );

    if (!sent) {
        Serial.println("MESH_ERROR|TX_FAILED");
        discoveryRunning = false;
        Serial.println("MESH_END|0");
        return;
    }

    uint32_t start = millis();

    // Process incoming messages while discovery runs.
    while (
        (uint32_t)(millis() - start) <
        DISCOVERY_TIMEOUT
    ) {
        serviceNetwork();
        delay(2);
    }

    // Process any packets already queued at timeout.
    serviceNetwork();

    discoveryRunning = false;

    Serial.printf("MESH_END|%u\n",discoveredCount);
}

#endif

// ============================================================
// BASE STATION: PC UART COMMAND INTERFACE
// ============================================================

#ifdef DEVICE_ROLE_BASE

String serialBuffer;

void printStatus() {
    char mac[18];
    formatMAC(localMAC, mac, sizeof(mac));
    Serial.printf("STATUS|READY|%s|%u\n",mac,discoveredCount);
}

void parseCommand(String command);

void handleSerialCommand(String command) {

    command.trim();
    if (command.length() == 0)
        return;

    if (command == "DISCOVER")
        detectMesh();
    else if (command == "STATUS")
        printStatus();
    else if (command.startsWith("SEND|"))
        parseCommand(command);
    else
        Serial.println("ERR|UNKNOWN_COMMAND");
}

void parseCommand(String command) {

    command.remove(0, 5);
    String arguments[3] = {};
    int argIndex = 0;
    int separator = 0;
    
    while(separator != -1)
    {
        separator = command.indexOf('|');
        Serial.println(argIndex);
        Serial.println(command);
        arguments[argIndex++] = command.substring(0, separator);
        command.remove(0, separator+1);
    } 

    if (argIndex < 2) {
        Serial.println("ERR|INVALID_SEND");
        return;
    }

    String targetString = arguments[0];
    Serial.println(arguments[0]);
    uint8_t target[6];
    if (targetString == "*") {
        memcpy(target, BROADCAST_ID, 6);
    } else if (!parseMAC(targetString, target)) {
        Serial.println("ERR|INVALID_MAC");
        return;
    }

    String payload = arguments[1];
    Serial.println(arguments[1]);
    bool success;
    if (argIndex == 2) {
        success = sendMessage(target, payload);
    } else {
        int depth = arguments[2].toInt();
        Serial.println(arguments[2]);
        success = sendMessage(target, payload, (uint8_t)depth);
    }

    Serial.println(
        success ? "TX|OK" : "TX|FAILED"
    );
}

// =====================================================
// UART SERVICE
// =====================================================

void serviceSerial() {
    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\r')
            continue;

        if (c == '\n') {
            String command = serialBuffer;
            serialBuffer = "";
            handleSerialCommand(command);

        } else if (serialBuffer.length() < 240) {
            serialBuffer += c;
        } else {
            serialBuffer = "";
            Serial.println("ERR|COMMAND_TOO_LONG");
        }
    }
}

#endif
#ifdef DEVICE_ROLE_NODE
void setState(bool newState) {
    bool changed = switchState != newState;
    switchState = newState;
    digitalWrite(LED_PIN, switchState?HIGH:LOW);

    if (changed) {
        if (!stateStorageReady) {
            Serial.println("ERR|STATE_STORAGE_UNAVAILABLE");
        } else if (statePreferences.putBool("switch", switchState) == 0) {
            Serial.println("ERR|STATE_SAVE_FAILED");
        }
    }

    if (baseStationKnown) {
        String payload = String("STATE:") + (switchState ? "TRUE" : "FALSE");
        bool sent = sendMessage(baseStationMAC, payload, MAX_DEPTH);
        Serial.println(sent ? "TX|OK" : "TX|FAILED");
    }
}
void toggle(){
    setState(!switchState);
}
#endif

// ============================================================
// ARDUINO SETUP
// ============================================================

void setup() {
    pinMode(LED_PIN, OUTPUT);
    pinMode(BUTTON_PIN, INPUT_PULLUP);

    Serial.begin(115200);
    delay(500);

    Serial.println();
    Serial.println("ESP-NOW NETWORK");

#ifdef DEVICE_ROLE_NODE
    if (statePreferences.begin("mesh-state", false)) {
        stateStorageReady = true;
        switchState = statePreferences.getBool("switch", false);
        digitalWrite(LED_PIN, switchState?HIGH:LOW);
        Serial.printf("STATE|%s\n", switchState ? "TRUE" : "FALSE");
    } else {
        Serial.println("ERR|STATE_STORAGE_INIT");
    }
#endif

    initializeNetwork();

#ifdef DEVICE_ROLE_BASE

    Serial.println("ROLE|BASE");

    // Run discovery once at startup.
    detectMesh();

#else

    Serial.println("ROLE|NODE");

#endif

}



// ============================================================
// ARDUINO LOOP
// ============================================================
int lastState = HIGH;
void loop() {

    if (digitalRead(BUTTON_PIN) == LOW && lastState != digitalRead(BUTTON_PIN) ) {
        Serial.println("Button 0 pressed");
        lastState = LOW;
        #ifdef DEVICE_ROLE_BASE
            detectMesh();
        #endif
        #ifdef DEVICE_ROLE_NODE
            toggle();
        #endif

    }
    if (digitalRead(BUTTON_PIN) == HIGH && lastState == LOW ){
        Serial.println("Button 0 released");
        lastState = HIGH;
    }
    // Receive and route ESP-NOW packets.
    serviceNetwork();

#ifdef DEVICE_ROLE_BASE

    // Receive commands from PC.
    serviceSerial();

#endif

    delay(1);
}
