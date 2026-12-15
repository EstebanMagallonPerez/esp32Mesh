#pragma once

namespace {

uint8_t baseStationMAC[6];
char baseStationMACString[18];
bool baseStationKnown = false;
Preferences statePreferences;
bool stateStorageReady = false;
bool switchState = false;

void getState() {
    String payload = String("STATE:") + (switchState ? "TRUE" : "FALSE");
    bool sent = sendMessage(baseStationMAC, payload, MAX_DEPTH);
    Serial.println(sent ? "TX|OK" : "TX|FAILED");
}

void setState(bool newState) {
    bool changed = switchState != newState;
    switchState = newState;
    digitalWrite(LED_PIN, switchState ? HIGH : LOW);
#if RELAY_PIN >= 0
    digitalWrite(RELAY_PIN, switchState ? HIGH : LOW);
#endif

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

void toggle() {
    setState(!switchState);
}

}

void initializeRoleBeforeNetwork() {
    if (statePreferences.begin("mesh-state", false)) {
        stateStorageReady = true;
        switchState = statePreferences.getBool("switch", false);
        digitalWrite(LED_PIN, switchState ? HIGH : LOW);
#if RELAY_PIN >= 0
        digitalWrite(RELAY_PIN, switchState ? HIGH : LOW);
#endif
        Serial.printf("STATE|%s\n", switchState ? "TRUE" : "FALSE");
    } else {
        Serial.println("ERR|STATE_STORAGE_INIT");
    }
}

void initializeRoleAfterNetwork() {
    Serial.println("ROLE|NODE");
}

void processApplicationMessage(const NetworkMessage& message) {
    String payload;
    for (int i = 0; i < message.length; i++)
        payload += static_cast<char>(message.payload[i]);

    if (payload == "TOGGLE")
        toggle();
    else if (payload == "TRUE")
        setState(true);
    else if (payload == "FALSE")
        setState(false);
    else if (payload == "STATE")
        getState();

    Serial.printf("MESSAGE: %s\n", payload.c_str());
}

void handleDiscoveryPing(const uint8_t* sourceID) {
    memcpy(baseStationMAC, sourceID, sizeof(baseStationMAC));
    formatMAC(
        baseStationMAC,
        baseStationMACString,
        sizeof(baseStationMACString)
    );
    baseStationKnown = true;

    bool storedState = stateStorageReady
        ? statePreferences.getBool("switch", false)
        : switchState;
    uint8_t statePayload = storedState ? 1 : 0;
    if (!sendDiscoveryResponse(sourceID, &statePayload, sizeof(statePayload)))
        Serial.println("ERR|DISCOVERY_RESPONSE_TX");
}

void handleDiscoveryResponse(const NetworkMessage&) {}

void handleRoleButtonPress() {
    Serial.println("Handling Node BUTTON");
    toggle();
}

void handleExternalButtonPress() {
    toggle();
}

void serviceRole() {}
