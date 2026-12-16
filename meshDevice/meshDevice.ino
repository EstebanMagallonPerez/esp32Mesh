
#define LED_PIN 18
#define DUMMY 0

#if DUMMY
#define RELAY_PIN -1
#define EXTERNAL_BTN -1
#else
#define RELAY_PIN 26
#define EXTERNAL_BTN 27
#endif

#define DEVICE_ROLE_BASE
//#define DEVICE_ROLE_NODE

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#ifdef DEVICE_ROLE_NODE
#include <Preferences.h>
#endif

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include <string.h>

#include "MeshCrypto.h"
#include "MeshMessages.h"
#include "MeshProtocol.h"

const int BUTTON_PIN = 0;

static constexpr uint8_t RX_QUEUE_SIZE = 12;

// GLOBAL STATE

uint8_t localMAC[6];

struct ReceivedPacket {
  uint8_t senderMAC[6];
  uint16_t length;
  uint8_t data[ESP_NOW_MAX_DATA_LEN];
};

QueueHandle_t receiveQueue = nullptr;
int lastState = HIGH;
#if defined(DEVICE_ROLE_NODE) && EXTERNAL_BTN >= 0
int lastExternalButtonState = HIGH;
#endif

bool isBroadcast(const uint8_t* id) {
  return memcmp(id, BROADCAST_ID, 6) == 0;
}

bool isMe(const uint8_t* id) {
  return memcmp(id, localMAC, 6) == 0;
}

bool sameMAC(
  const uint8_t* a,
  const uint8_t* b) {

  return memcmp(a, b, 6) == 0;
}

void formatMAC(
  const uint8_t* mac,
  char* output,
  size_t outputSize) {

  snprintf(
    output,
    outputSize,
    "%02X:%02X:%02X:%02X:%02X:%02X",
    mac[0], mac[1], mac[2],
    mac[3], mac[4], mac[5]);
}

bool parseMAC(
  const String& input,
  uint8_t* mac) {
  unsigned int values[6];

  if (sscanf(
        input.c_str(),
        "%x:%x:%x:%x:%x:%x",
        &values[0],
        &values[1],
        &values[2],
        &values[3],
        &values[4],
        &values[5])
      != 6) {

    return false;
  }

  for (int i = 0; i < 6; i++)
    mac[i] = (uint8_t)values[i];

  return true;
}

void serviceNetwork();

#ifdef DEVICE_ROLE_BASE
#include "MeshBase.h"
#else
#include "MeshNode.h"
#endif

void buttonHandler() {
  if (digitalRead(BUTTON_PIN) == LOW && lastState != LOW) {
    Serial.println("Button 0 pressed");
    lastState = LOW;
    handleRoleButtonPress();
  }

  if (digitalRead(BUTTON_PIN) == HIGH && lastState == LOW) {
    Serial.println("Button 0 released");
    lastState = HIGH;
  }

#if defined(DEVICE_ROLE_NODE) && EXTERNAL_BTN >= 0
  if (digitalRead(EXTERNAL_BTN) == LOW && lastExternalButtonState != LOW) {
    Serial.println("External button pressed");
    lastExternalButtonState = LOW;
    handleExternalButtonPress();
  }

  if (digitalRead(EXTERNAL_BTN) == HIGH && lastExternalButtonState == LOW)
    lastExternalButtonState = HIGH;
#endif
}

// MESSAGE ROUTING

void handleNetworkMessage(
  NetworkMessage& message) {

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
        handleDiscoveryPing(message.sourceID);
        break;
      case MSG_DISCOVERY_RESPONSE:
        handleDiscoveryResponse(message);
        break;
    }
  }

  bool shouldRelay = (message.flags & FLAG_MESH) && message.ttl > 0 && (broadcast || !addressedToMe);

  if (shouldRelay) {
    relayMessage(message);
  }
}

void onDataReceived(
  const esp_now_recv_info_t* info,
  const uint8_t* data,
  int length) {
  if (length != sizeof(EncryptedPacket) || receiveQueue == nullptr)
    return;

  ReceivedPacket packet = {};

  memcpy(packet.senderMAC, info->src_addr, 6);
  packet.length = length;

  memcpy(packet.data, data, length);

  // If the queue is full, drop the packet.
  xQueueSend(receiveQueue, &packet, 0);
}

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

// NETWORK INITIALIZATION

void initializeNetwork() {

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);

  esp_wifi_get_mac(WIFI_IF_STA, localMAC);

  char mac[18];

  formatMAC(localMAC, mac, sizeof(mac));

  Serial.printf("DEVICE_MAC|%s\n", mac);

  receiveQueue = xQueueCreate(RX_QUEUE_SIZE, sizeof(ReceivedPacket));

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
  initializeMessages(localMAC);
  esp_now_register_recv_cb(onDataReceived);

  Serial.println("NETWORK_READY");
}

// ARDUINO SETUP

void setup() {
  pinMode(LED_PIN, OUTPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
#if defined(DEVICE_ROLE_NODE) && RELAY_PIN >= 0
  pinMode(RELAY_PIN, OUTPUT);
#endif
#if defined(DEVICE_ROLE_NODE) && EXTERNAL_BTN >= 0
  pinMode(EXTERNAL_BTN, INPUT_PULLUP);
#endif

  Serial.begin(115200);
  delay(500);

  Serial.println();
  Serial.println("ESP-NOW NETWORK");

  initializeRoleBeforeNetwork();
  initializeNetwork();
  initializeRoleAfterNetwork();
}

// ARDUINO LOOP
void loop() {

  buttonHandler();
  // Receive and route ESP-NOW packets.
  serviceNetwork();

  serviceRole();
  delay(1);
}
