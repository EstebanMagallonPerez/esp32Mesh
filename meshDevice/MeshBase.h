#pragma once

namespace {

constexpr uint8_t MAX_DISCOVERED_DEVICES = 64;
constexpr uint32_t DISCOVERY_TIMEOUT = 4000;

uint8_t discoveredDevices[MAX_DISCOVERED_DEVICES][6];
bool discoveredStates[MAX_DISCOVERED_DEVICES];
uint8_t discoveredCount = 0;
bool discoveryRunning = false;
String serialBuffer;

int8_t findDiscoveredDevice(const uint8_t* mac) {
    for (uint8_t i = 0; i < discoveredCount; i++) {
        if (sameMAC(discoveredDevices[i], mac))
            return i;
    }

    return -1;
}

void printDiscoveredState(const uint8_t* mac, bool state) {
    char formatted[18];
    formatMAC(mac, formatted, sizeof(formatted));
    Serial.printf(
        "MESH_DEVICE_STATE|%s|%s\n",
        formatted,
        state ? "TRUE" : "FALSE"
    );
}

void registerDiscoveredDevice(const uint8_t* mac, bool state) {
    if (isMe(mac))
        return;

    int8_t index = findDiscoveredDevice(mac);
    if (index < 0) {
        if (discoveredCount >= MAX_DISCOVERED_DEVICES)
            return;

        index = discoveredCount++;
        memcpy(discoveredDevices[index], mac, 6);

        char formatted[18];
        formatMAC(mac, formatted, sizeof(formatted));
        Serial.printf("MESH_DEVICE|%s\n", formatted);
    }

    discoveredStates[index] = state;
    printDiscoveredState(mac, state);
}

void updateDiscoveredState(const uint8_t* mac, bool state) {
    int8_t index = findDiscoveredDevice(mac);
    if (index < 0)
        return;

    discoveredStates[index] = state;
    printDiscoveredState(mac, state);
}

void queryDiscoveredState(const String& macText) {
    uint8_t mac[6];
    if (!parseMAC(macText, mac)) {
        Serial.println("ERR|INVALID_MAC");
        return;
    }

    int8_t index = findDiscoveredDevice(mac);
    if (index < 0) {
        Serial.println("ERR|STATE_UNKNOWN");
        return;
    }

    char formatted[18];
    formatMAC(mac, formatted, sizeof(formatted));
    Serial.printf(
        "STATE|%s|%s\n",
        formatted,
        discoveredStates[index] ? "TRUE" : "FALSE"
    );
}

void printDiscoveredStates() {
    Serial.printf("MESH_STATES_BEGIN|%u\n", discoveredCount);

    for (uint8_t i = 0; i < discoveredCount; i++)
        printDiscoveredState(discoveredDevices[i], discoveredStates[i]);

    Serial.printf("MESH_STATES_END|%u\n", discoveredCount);
}

void detectMesh() {
    if (discoveryRunning)
        return;

    discoveredCount = 0;
    discoveryRunning = true;
    Serial.println("MESH_BEGIN");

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
    while ((uint32_t)(millis() - start) < DISCOVERY_TIMEOUT) {
        serviceNetwork();
        delay(2);
    }

    serviceNetwork();
    discoveryRunning = false;
    Serial.printf("MESH_END|%u\n", discoveredCount);
}

void printStatus() {
    char mac[18];
    formatMAC(localMAC, mac, sizeof(mac));
    Serial.printf("STATUS|READY|%s|%u\n", mac, discoveredCount);
}

void parseCommand(String command) {
    command.remove(0, 5);
    String arguments[3] = {};
    int argIndex = 0;
    int separator = 0;

    while (separator != -1) {
        separator = command.indexOf('|');
        arguments[argIndex++] = command.substring(0, separator);
        command.remove(0, separator + 1);
    }

    if (argIndex < 2) {
        Serial.println("ERR|INVALID_SEND");
        return;
    }

    uint8_t target[6];
    if (arguments[0] == "*") {
        memcpy(target, BROADCAST_ID, 6);
    } else if (!parseMAC(arguments[0], target)) {
        Serial.println("ERR|INVALID_MAC");
        return;
    }

    bool success;
    if (argIndex == 2) {
        success = sendMessage(target, arguments[1]);
    } else {
        success = sendMessage(
            target,
            arguments[1],
            static_cast<uint8_t>(arguments[2].toInt())
        );
    }

    Serial.println(success ? "TX|OK" : "TX|FAILED");
}

void handleSerialCommand(String command) {
    command.trim();
    if (command.length() == 0)
        return;
    if( command == "STATE")
        // Grabs the stored state from the Base device and prints it to the serial console
        printDiscoveredStates();
    else if (command == "DISCOVER")
        detectMesh();
    else if (command == "STATUS")
        printStatus();
    else if (command.startsWith("STATE|"))
        queryDiscoveredState(command.substring(6));
    else if (command.startsWith("SEND|"))
        parseCommand(command);
    else
        Serial.println("ERR|UNKNOWN_COMMAND");
}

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

}

void initializeRoleBeforeNetwork() {}

void initializeRoleAfterNetwork() {
    Serial.println("ROLE|BASE");
    detectMesh();
}

void processApplicationMessage(const NetworkMessage& message) {
    char mac[18];
    formatMAC(message.sourceID, mac, sizeof(mac));

    String payload;
    for (int i = 0; i < message.length; i++)
        payload += static_cast<char>(message.payload[i]);

    if (payload == "STATE:TRUE")
        updateDiscoveredState(message.sourceID, true);
    else if (payload == "STATE:FALSE")
        updateDiscoveredState(message.sourceID, false);

    Serial.printf("RX|%s|%s\n", mac, payload.c_str());
}

void handleDiscoveryPing(const uint8_t*) {}

void handleDiscoveryResponse(const NetworkMessage& message) {
    if (!discoveryRunning)
        return;

    if (message.length != 1 || message.payload[0] > 1) {
        Serial.println("ERR|DISCOVERY_RESPONSE_STATE");
        return;
    }

    registerDiscoveredDevice(message.sourceID, message.payload[0] == 1);
}

void handleRoleButtonPress() {
    Serial.println("Handling Base BUTTON");
    detectMesh();
}

void handleExternalButtonPress() {}

void serviceRole() {
    serviceSerial();
}
