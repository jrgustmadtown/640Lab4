/*1.1 15:54 Nov30*/

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#ifndef GROUP_NUMBER
#define GROUP_NUMBER 13
#endif

#ifndef ROLE
#define ROLE 1
#endif

#if ROLE != 1 && ROLE != 2
#error "ROLE must be 1 (AP) or 2 (client)."
#endif

#define STRINGIFY_IMPL(value) #value
#define STRINGIFY(value) STRINGIFY_IMPL(value)

static const char *WIFI_SSID = "CS640-A4-" STRINGIFY(GROUP_NUMBER);
static const char *WIFI_PASSWORD = "Password123";
static const IPAddress AP_IP(192, 168, 4, 1);
static const IPAddress AP_GATEWAY(192, 168, 4, 1);
static const IPAddress AP_SUBNET(255, 255, 255, 0);
static constexpr uint16_t AP_PORT = 4210;
static constexpr uint16_t CLIENT_PORT = 4211;

static WiFiUDP udp;

#if ROLE == 1

static void setupRole() {
  if (!WiFi.softAPConfig(AP_IP, AP_GATEWAY, AP_SUBNET)) {
    Serial.println("[AP] Failed to configure 192.168.4.1/24.");
    return;
  }
  if (!WiFi.softAP(WIFI_SSID, WIFI_PASSWORD)) {
    Serial.println("[AP] Failed to start access point.");
    return;
  }
  if (udp.begin(AP_PORT) != 1) {
    Serial.println("[AP] Failed to start UDP receiver.");
    return;
  }

  Serial.printf("[AP] SSID=%s IP=%s UDP port=%u ready\n",
                WIFI_SSID, WiFi.softAPIP().toString().c_str(), AP_PORT);
}

static void loopRole() {
  int packetSize = udp.parsePacket();
  if (packetSize <= 0) {
    return;
  }

  char message[256];
  int length = udp.read(message, sizeof(message) - 1);
  if (length < 0) {
    return;
  }
  message[length] = '\0';

  if (strcmp(message, "HELLO_READY") == 0) {
    if (udp.beginPacket(udp.remoteIP(), udp.remotePort()) != 1 ||
        udp.print("READY") != 5 || udp.endPacket() != 1) {
      Serial.println("[AP] Failed to send READY.");
    } else {
      Serial.printf("[AP] Receiver ready for client %s\n",
                    udp.remoteIP().toString().c_str());
    }
    return;
  }

  Serial.printf("[AP] Received from %s: %s\n",
                udp.remoteIP().toString().c_str(), message);
}

#else

static bool apReceiverReady = false;
static uint32_t lastHelloMs = 0;
static uint32_t lastSendMs = 0;
static uint32_t messageNumber = 0;
static bool clientConnected = false;
static bool udpStarted = false;
static uint32_t lastSocketAttemptMs = 0;

static void setupRole() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.printf("[Client] Connecting to %s", WIFI_SSID);

  while (WiFi.status() != WL_CONNECTED) {
    delay(250);
    Serial.print(".");
  }
  Serial.printf("\n[Client] IP=%s\n", WiFi.localIP().toString().c_str());
  clientConnected = true;

  udpStarted = udp.begin(CLIENT_PORT) == 1;
  if (!udpStarted) {
    Serial.println("[Client] Failed to start UDP socket.");
    lastSocketAttemptMs = millis();
  }
}

static void loopRole() {
  if (WiFi.status() != WL_CONNECTED) {
    if (clientConnected) {
      Serial.println("[Client] Disconnected; waiting to reconnect.");
      clientConnected = false;
      apReceiverReady = false;
      udp.stop();
      udpStarted = false;
    }
    return;
  }

  if (!clientConnected) {
    clientConnected = true;
    lastSocketAttemptMs = millis() - 500;
    Serial.printf("[Client] Reconnected; IP=%s\n", WiFi.localIP().toString().c_str());
  }

  if (!udpStarted) {
    if (millis() - lastSocketAttemptMs >= 500) {
      lastSocketAttemptMs = millis();
      udpStarted = udp.begin(CLIENT_PORT) == 1;
      if (!udpStarted) {
        Serial.println("[Client] Failed to start UDP socket; retrying.");
      }
    }
    return;
  }

  if (!apReceiverReady) {
    if (millis() - lastHelloMs >= 500) {
      if (udp.beginPacket(AP_IP, AP_PORT) != 1 ||
          udp.print("HELLO_READY") != 11 || udp.endPacket() != 1) {
        Serial.println("[Client] Failed to send HELLO_READY; retrying.");
      }
      lastHelloMs = millis();
    }

    int packetSize = udp.parsePacket();
    if (packetSize > 0) {
      char response[16];
      int length = udp.read(response, sizeof(response) - 1);
      if (length > 0) {
        response[length] = '\0';
        apReceiverReady = strcmp(response, "READY") == 0;
        if (apReceiverReady) {
          Serial.println("[Client] AP receiver ready; starting data.");
        }
      }
    }
    return;
  }

  if (millis() - lastSendMs >= 1000) {
    char message[48];
    snprintf(message, sizeof(message), "Application message %lu",
             static_cast<unsigned long>(messageNumber + 1));
    if (udp.beginPacket(AP_IP, AP_PORT) != 1 ||
        udp.print(message) != strlen(message) || udp.endPacket() != 1) {
      Serial.println("[Client] Failed to send; waiting for AP receiver.");
      apReceiverReady = false;
    } else {
      ++messageNumber;
      Serial.printf("[Client] Sent: %s\n", message);
    }
    lastSendMs = millis();
  }
}

#endif

void setup() {
  Serial.begin(115200);
  delay(500);
  setupRole();
}

void loop() {
  loopRole();
}
