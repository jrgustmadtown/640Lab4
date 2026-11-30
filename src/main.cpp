#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <errno.h>
#include <lwip/sockets.h>
#include <unistd.h>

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
static constexpr uint16_t DATA_SOURCE_PORT = 6400;
static constexpr uint16_t DATA_DESTINATION_PORT = 6401;
static constexpr size_t TRANSPORT_HEADER_SIZE = 20;
static constexpr size_t MAX_PAYLOAD_SIZE = 1460;
static constexpr int TRANSPORT_PROTOCOL = 253;

static WiFiUDP udp;
static int rawSocket = -1;

static void write16(uint8_t *buffer, uint16_t value) {
  buffer[0] = value >> 8;
  buffer[1] = value;
}

static void write32(uint8_t *buffer, uint32_t value) {
  buffer[0] = value >> 24;
  buffer[1] = value >> 16;
  buffer[2] = value >> 8;
  buffer[3] = value;
}

static uint16_t read16(const uint8_t *buffer) {
  return (static_cast<uint16_t>(buffer[0]) << 8) | buffer[1];
}

static bool startRawSocket() {
  rawSocket = socket(AF_INET, SOCK_RAW, TRANSPORT_PROTOCOL);
  if (rawSocket < 0) {
    Serial.printf("Failed to create raw socket: errno=%d\n", errno);
    return false;
  }
  return true;
}

#if ROLE == 1

struct ApplicationMessage {
  size_t length;
  uint8_t payload[MAX_PAYLOAD_SIZE];
};

static QueueHandle_t applicationQueue = nullptr;

static void setupRole() {
  if (!WiFi.softAPConfig(AP_IP, AP_GATEWAY, AP_SUBNET)) {
    Serial.println("[AP] Failed to configure 192.168.4.1/24.");
    return;
  }
  if (!WiFi.softAP(WIFI_SSID, WIFI_PASSWORD)) {
    Serial.println("[AP] Failed to start access point.");
    return;
  }
  if (!startRawSocket()) {
    return;
  }
  applicationQueue = xQueueCreate(8, sizeof(ApplicationMessage));
  if (applicationQueue == nullptr) {
    Serial.println("[AP] Failed to create application queue.");
    close(rawSocket);
    rawSocket = -1;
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
  if (rawSocket < 0 || applicationQueue == nullptr) {
    return;
  }

  int packetSize = udp.parsePacket();
  if (packetSize > 0) {
    char message[16];
    int length = udp.read(message, sizeof(message) - 1);
    if (length >= 0) {
      message[length] = '\0';
      if (strcmp(message, "HELLO_READY") == 0) {
        if (udp.beginPacket(udp.remoteIP(), udp.remotePort()) != 1 ||
            udp.print("READY") != 5 || udp.endPacket() != 1) {
          Serial.println("[AP] Failed to send READY.");
        } else {
          Serial.printf("[AP] Receiver ready for client %s\n",
                        udp.remoteIP().toString().c_str());
        }
      }
    }
  }

  uint8_t packet[60 + TRANSPORT_HEADER_SIZE + MAX_PAYLOAD_SIZE];
  int received = recvfrom(rawSocket, packet, sizeof(packet), MSG_DONTWAIT, nullptr, nullptr);
  if (received < 0) {
    if (errno != EAGAIN && errno != EWOULDBLOCK) {
      Serial.printf("[AP] Raw receive failed: errno=%d\n", errno);
      delay(500);
    }
    return;
  }

  if (received < 20 || (packet[0] >> 4) != 4) {
    return;
  }
  size_t ipHeaderLength = (packet[0] & 0x0F) * 4;
  if (ipHeaderLength < 20 ||
      static_cast<size_t>(received) < ipHeaderLength + TRANSPORT_HEADER_SIZE) {
    return;
  }

  uint8_t *header = packet + ipHeaderLength;
  size_t transportLength = static_cast<size_t>(received) - ipHeaderLength;
  uint16_t payloadLength = read16(header + 12);
  if (read16(header + 2) != DATA_DESTINATION_PORT ||
      payloadLength == 0 ||
      payloadLength > MAX_PAYLOAD_SIZE ||
      transportLength != TRANSPORT_HEADER_SIZE + payloadLength) {
    return;
  }

  ApplicationMessage message;
  message.length = payloadLength;
  memcpy(message.payload, header + TRANSPORT_HEADER_SIZE, payloadLength);
  if (xQueueSend(applicationQueue, &message, 0) != pdTRUE) {
    Serial.println("[AP] Application queue full; DATA discarded.");
    return;
  }
  if (xQueueReceive(applicationQueue, &message, 0) == pdTRUE) {
    Serial.print("[AP] Received: ");
    Serial.write(message.payload, message.length);
    Serial.println();
  } else {
    Serial.println("[AP] Failed to read application queue.");
  }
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
  startRawSocket();
}

static void loopRole() {
  if (WiFi.status() != WL_CONNECTED) {
    if (clientConnected) {
      Serial.println("[Client] Disconnected; waiting to reconnect.");
      clientConnected = false;
      apReceiverReady = false;
      udp.stop();
      udpStarted = false;
      if (rawSocket >= 0) {
        close(rawSocket);
        rawSocket = -1;
      }
    }
    return;
  }

  if (!clientConnected) {
    clientConnected = true;
    lastSocketAttemptMs = millis() - 500;
    Serial.printf("[Client] Reconnected; IP=%s\n", WiFi.localIP().toString().c_str());
  }

  if (!udpStarted || rawSocket < 0) {
    if (millis() - lastSocketAttemptMs >= 500) {
      lastSocketAttemptMs = millis();
      if (!udpStarted) {
        udpStarted = udp.begin(CLIENT_PORT) == 1;
        if (!udpStarted) {
          Serial.println("[Client] Failed to start UDP socket; retrying.");
        }
      }
      if (rawSocket < 0) {
        startRawSocket();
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
    size_t payloadLength = strlen(message);
    uint8_t packet[TRANSPORT_HEADER_SIZE + sizeof(message)] = {};
    write16(packet, DATA_SOURCE_PORT);
    write16(packet + 2, DATA_DESTINATION_PORT);
    write32(packet + 4, messageNumber + 1);
    write16(packet + 12, payloadLength);
    memcpy(packet + TRANSPORT_HEADER_SIZE, message, payloadLength);
    size_t packetLength = TRANSPORT_HEADER_SIZE + payloadLength;
    // CRC is left zero until section 1.4.

    sockaddr_in destination = {};
    destination.sin_family = AF_INET;
    destination.sin_addr.s_addr = htonl(
        (static_cast<uint32_t>(AP_IP[0]) << 24) |
        (static_cast<uint32_t>(AP_IP[1]) << 16) |
        (static_cast<uint32_t>(AP_IP[2]) << 8) | AP_IP[3]);
    int sent = sendto(rawSocket, packet, packetLength, 0,
                      reinterpret_cast<sockaddr *>(&destination), sizeof(destination));
    if (sent != static_cast<int>(packetLength)) {
      Serial.printf("[Client] Raw send failed: errno=%d\n", errno);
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
