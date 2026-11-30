#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <errno.h>
#include <lwip/sockets.h>
#include <unistd.h>

#include "step1_packet.h"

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

#ifndef LAB4_RUN_ID
#define LAB4_RUN_ID "G" STRINGIFY(GROUP_NUMBER) "-Q1-01"
#endif

static const char *WIFI_SSID = "CS640-A4-" STRINGIFY(GROUP_NUMBER);
static const char *WIFI_PASSWORD = "Password123";
static const IPAddress AP_IP(192, 168, 4, 1);
static constexpr uint16_t AP_PORT = 4210;
static constexpr uint16_t CLIENT_PORT = 4211;
static constexpr int TRANSPORT_PROTOCOL = 253;
static constexpr uint32_t INITIAL_SEND_DELAY_MS = 2000;
static constexpr uint32_t SEND_INTERVAL_MS = 100;
static constexpr uint32_t RECEIVE_QUEUE_SIZE = 8;
static constexpr uint32_t APPLICATION_STACK_SIZE = 4096;
static constexpr char READY_REQUEST[] = "Q1_HELLO " LAB4_RUN_ID;
static constexpr char READY_RESPONSE[] = "Q1_READY " LAB4_RUN_ID;

#if ROLE == 1
static constexpr char ROLE_NAME[] = "AP";
#else
static constexpr char ROLE_NAME[] = "Client";
#endif

struct ApplicationMessage {
  uint32_t sequence;
  uint16_t length;
  uint8_t payload[Step1::MAX_PAYLOAD_SIZE];
};

static QueueHandle_t applicationQueue = nullptr;
static WiFiUDP udp;
static int rawSocket = -1;
static bool configured = false;

template <typename... Args>
static void logEvent(const char *format, Args... args) {
  char message[240];
  snprintf(message, sizeof(message), format, args...);
  Serial.printf("[%lu ms] [%s] [%s] %s\n",
                static_cast<unsigned long>(millis()), LAB4_RUN_ID, ROLE_NAME, message);
}

static bool startRawSocket() {
  rawSocket = socket(AF_INET, SOCK_RAW, TRANSPORT_PROTOCOL);
  if (rawSocket < 0) {
    logEvent("SOCKET_ERROR errno=%d", errno);
    return false;
  }
  return true;
}

#if ROLE == 1

static void receiveApplication(void *) {
  ApplicationMessage message;
  uint32_t delivered = 0;
  uint32_t verified = 0;
  uint32_t deliveredBytes = 0;
  bool ordered = true;

  for (;;) {
    logEvent("APP_WAIT next=%lu", static_cast<unsigned long>(delivered + 1));
    if (xQueueReceive(applicationQueue, &message, portMAX_DELAY) != pdTRUE) {
      continue;
    }

    ++delivered;
    deliveredBytes += message.length;
    const bool inOrder = message.sequence == delivered;
    const bool payloadOk = Step1::verifyPayload(message.payload, message.sequence, message.length);
    ordered = ordered && inOrder;
    if (payloadOk && inOrder) {
      ++verified;
    }

    logEvent("APP_READ seq=%lu len=%u queue=%u order=%s payload=%s",
             static_cast<unsigned long>(message.sequence), static_cast<unsigned>(message.length),
             static_cast<unsigned>(uxQueueMessagesWaiting(applicationQueue)),
             inOrder ? "PASS" : "FAIL", payloadOk ? "PASS" : "FAIL");

    if (message.sequence == Step1::MESSAGE_COUNT || delivered == Step1::MESSAGE_COUNT) {
      const bool complete = delivered == Step1::MESSAGE_COUNT && verified == Step1::MESSAGE_COUNT;
      logEvent("APP_RESULT %s delivered=%lu verified=%lu bytes=%lu order=%s",
               complete ? "PASS" : "FAIL", static_cast<unsigned long>(delivered),
               static_cast<unsigned long>(verified), static_cast<unsigned long>(deliveredBytes),
               ordered ? "PASS" : "FAIL");
    }
  }
}

static bool setupRole() {
  const IPAddress subnet(255, 255, 255, 0);
  if (!WiFi.softAPConfig(AP_IP, AP_IP, subnet) || !WiFi.softAP(WIFI_SSID, WIFI_PASSWORD)) {
    logEvent("AP_START_ERROR");
    return false;
  }
  if (!startRawSocket()) {
    return false;
  }

  applicationQueue = xQueueCreate(RECEIVE_QUEUE_SIZE, sizeof(ApplicationMessage));
  if (applicationQueue == nullptr) {
    logEvent("QUEUE_CREATE_ERROR");
    return false;
  }
  if (udp.begin(AP_PORT) != 1) {
    logEvent("READY_SOCKET_ERROR");
    return false;
  }
  if (xTaskCreate(receiveApplication, "receiveApp", APPLICATION_STACK_SIZE, nullptr, 1, nullptr) != pdPASS) {
    logEvent("APP_TASK_CREATE_ERROR");
    return false;
  }

  logEvent("AP_READY ssid=%s ap_ip=%s", WIFI_SSID, WiFi.softAPIP().toString().c_str());
  return true;
}

static void handleReadyRequest() {
  const int packetSize = udp.parsePacket();
  if (packetSize <= 0) {
    return;
  }
  if (packetSize != sizeof(READY_REQUEST) - 1) {
    udp.flush();
    return;
  }

  char request[sizeof(READY_REQUEST) - 1];
  int length = udp.read(request, sizeof(request));
  if (length != packetSize || memcmp(request, READY_REQUEST, sizeof(request)) != 0) {
    return;
  }

  const IPAddress clientIP = udp.remoteIP();
  if (udp.beginPacket(clientIP, udp.remotePort()) != 1 ||
      udp.print(READY_RESPONSE) != sizeof(READY_RESPONSE) - 1 || udp.endPacket() != 1) {
    logEvent("READY_SEND_ERROR");
    return;
  }
  logEvent("READY_SENT client_ip=%s ap_ip=%s",
           clientIP.toString().c_str(), WiFi.softAPIP().toString().c_str());
}

static void receiveData() {
  uint8_t packet[60 + Step1::HEADER_SIZE + Step1::MAX_PAYLOAD_SIZE];
  int received = recvfrom(rawSocket, packet, sizeof(packet), MSG_DONTWAIT, nullptr, nullptr);
  if (received < 0) {
    if (errno != EAGAIN && errno != EWOULDBLOCK) {
      logEvent("DATA_RX socket_error=%d", errno);
      delay(500);
    }
    return;
  }

  if (received < 20 || (packet[0] >> 4) != 4) {
    logEvent("DATA_RX discard=invalid_ipv4_header");
    return;
  }

  const size_t ipHeaderLength = (packet[0] & 0x0F) * 4;
  if (ipHeaderLength < 20 || static_cast<size_t>(received) < ipHeaderLength + Step1::HEADER_SIZE) {
    logEvent("DATA_RX discard=truncated_header");
    return;
  }

  uint8_t *headerBytes = packet + ipHeaderLength;
  const size_t transportLength = static_cast<size_t>(received) - ipHeaderLength;
  const Step1::DataHeader header = Step1::decodeDataHeader(headerBytes);
  const unsigned long sequence = header.sequence;
  const unsigned length = header.length;
  if (!Step1::validDataHeader(header, transportLength)) {
    logEvent("DATA_RX seq=%lu len=%u discard=invalid_transport_header", sequence, length);
    return;
  }

  const uint32_t computedCrc = Step1::recalculateDataCrc(headerBytes, transportLength, header.crc);
  if (computedCrc != header.crc) {
    logEvent("DATA_RX seq=%lu len=%u discard=bad_crc received=%08lX computed=%08lX",
             sequence, length, static_cast<unsigned long>(header.crc), static_cast<unsigned long>(computedCrc));
    return;
  }

  if (header.sequence == 1) {
    char hex[Step1::HEADER_SIZE * 3] = {};
    for (size_t i = 0; i < Step1::HEADER_SIZE; ++i) {
      snprintf(hex + 3 * i, 3, "%02X", static_cast<unsigned>(headerBytes[i]));
      if (i + 1 < Step1::HEADER_SIZE) {
        hex[3 * i + 2] = ' ';
      }
    }
    logEvent("DATA_HEADER bytes=%s src=%u dst=%u seq=%lu ack=%lu len=%u window=%u "
             "received_crc=%08lX computed_crc=%08lX crc=PASS",
             hex, static_cast<unsigned>(header.sourcePort), static_cast<unsigned>(header.destinationPort),
             sequence, static_cast<unsigned long>(header.acknowledgment), length,
             static_cast<unsigned>(header.window), static_cast<unsigned long>(header.crc),
             static_cast<unsigned long>(computedCrc));
  }

  ApplicationMessage message{};
  message.sequence = header.sequence;
  message.length = header.length;
  memcpy(message.payload, headerBytes + Step1::HEADER_SIZE, header.length);
  if (xQueueSend(applicationQueue, &message, 0) != pdTRUE) {
    logEvent("DATA_RX seq=%lu len=%u crc=PASS discard=queue_full", sequence, length);
    return;
  }
  logEvent("DATA_RX seq=%lu len=%u crc=PASS accepted", sequence, length);
}

static void loopRole() {
  handleReadyRequest();
  receiveData();
}

#else

static bool clientConnected = false;
static bool udpStarted = false;
static bool apReceiverReady = false;
static bool runFinished = false;
static uint32_t lastHelloMs = 0;
static uint32_t lastSendMs = 0;
static uint32_t lastSocketAttemptMs = 0;
static uint32_t attemptedCount = 0;
static uint32_t sentCount = 0;

static void sendApplication(void *) {
  ApplicationMessage message{};
  for (uint32_t sequence = 1; sequence <= Step1::MESSAGE_COUNT; ++sequence) {
    message.sequence = sequence;
    message.length = Step1::payloadLength(sequence);
    Step1::fillPayload(message.payload, sequence, message.length);
    xQueueSend(applicationQueue, &message, portMAX_DELAY);
  }
  vTaskDelete(nullptr);
}

static bool setupRole() {
  applicationQueue = xQueueCreate(1, sizeof(ApplicationMessage));
  if (applicationQueue == nullptr) {
    logEvent("QUEUE_CREATE_ERROR");
    return false;
  }
  if (xTaskCreate(sendApplication, "sendApp", APPLICATION_STACK_SIZE, nullptr, 1, nullptr) != pdPASS) {
    logEvent("APP_TASK_CREATE_ERROR");
    return false;
  }

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  logEvent("WIFI_CONNECTING ssid=%s", WIFI_SSID);
  return true;
}

static bool socketsReady() {
  if (WiFi.status() != WL_CONNECTED) {
    if (clientConnected) {
      logEvent("WIFI_DISCONNECTED");
      clientConnected = false;
      apReceiverReady = false;
      udp.stop();
      udpStarted = false;
      if (rawSocket >= 0) {
        close(rawSocket);
        rawSocket = -1;
      }
      if (attemptedCount > 0) {
        runFinished = true;
        logEvent("TX_RESULT FAIL reason=wifi_disconnected sent=%lu",
                 static_cast<unsigned long>(sentCount));
      }
    }
    return false;
  }

  const uint32_t now = millis();
  if (!clientConnected) {
    clientConnected = true;
    lastHelloMs = now - 500;
    lastSocketAttemptMs = now - 500;
    logEvent("WIFI_CONNECTED client_ip=%s ap_ip=%s",
             WiFi.localIP().toString().c_str(), AP_IP.toString().c_str());
  }

  if ((!udpStarted || rawSocket < 0) && now - lastSocketAttemptMs >= 500) {
    lastSocketAttemptMs = now;
    if (!udpStarted) {
      udpStarted = udp.begin(CLIENT_PORT) == 1;
      if (!udpStarted) {
        logEvent("READY_SOCKET_ERROR");
      }
    }
    if (rawSocket < 0) {
      startRawSocket();
    }
  }
  return udpStarted && rawSocket >= 0;
}

static void waitForAp() {
  const uint32_t now = millis();
  if (now - lastHelloMs >= 500) {
    lastHelloMs = now;
    if (udp.beginPacket(AP_IP, AP_PORT) != 1 ||
        udp.print(READY_REQUEST) != sizeof(READY_REQUEST) - 1 || udp.endPacket() != 1) {
      logEvent("READY_REQUEST_ERROR");
    }
  }

  const int packetSize = udp.parsePacket();
  if (packetSize <= 0) {
    return;
  }
  if (packetSize != sizeof(READY_RESPONSE) - 1) {
    udp.flush();
    return;
  }

  char response[sizeof(READY_RESPONSE) - 1];
  int length = udp.read(response, sizeof(response));
  if (udp.remoteIP() == AP_IP && udp.remotePort() == AP_PORT &&
      length == packetSize && memcmp(response, READY_RESPONSE, sizeof(response)) == 0) {
    apReceiverReady = true;
    lastSendMs = millis();
    logEvent("READY_RECEIVED first_send_delay_ms=%lu", static_cast<unsigned long>(INITIAL_SEND_DELAY_MS));
  }
}

static void sendData(const ApplicationMessage &message) {
  uint8_t packet[Step1::HEADER_SIZE + Step1::MAX_PAYLOAD_SIZE];
  memcpy(packet + Step1::HEADER_SIZE, message.payload, message.length);
  Step1::encodeDataHeader(packet, message.sequence, message.length);

  sockaddr_in destination{};
  destination.sin_family = AF_INET;
  destination.sin_addr.s_addr = static_cast<uint32_t>(AP_IP);
  const size_t packetLength = Step1::HEADER_SIZE + message.length;
  int sent = sendto(rawSocket, packet, packetLength, 0,
                    reinterpret_cast<sockaddr *>(&destination), sizeof(destination));

  if (sent != static_cast<int>(packetLength)) {
    logEvent("DATA_TX seq=%lu len=%u attempt=first result=error errno=%d",
             static_cast<unsigned long>(message.sequence), static_cast<unsigned>(message.length), errno);
    return;
  }

  ++sentCount;
  logEvent("DATA_TX seq=%lu len=%u attempt=first result=sent crc=%08lX",
           static_cast<unsigned long>(message.sequence), static_cast<unsigned>(message.length),
           static_cast<unsigned long>(Step1::read32(packet + Step1::CRC_OFFSET)));
}

static void loopRole() {
  if (runFinished || !socketsReady()) {
    return;
  }
  if (!apReceiverReady) {
    waitForAp();
    return;
  }

  const uint32_t interval = attemptedCount == 0 ? INITIAL_SEND_DELAY_MS : SEND_INTERVAL_MS;
  if (millis() - lastSendMs < interval) {
    return;
  }

  ApplicationMessage message;
  if (xQueueReceive(applicationQueue, &message, 0) != pdTRUE) {
    return;
  }
  lastSendMs = millis();
  sendData(message);
  if (++attemptedCount == Step1::MESSAGE_COUNT) {
    runFinished = true;
    logEvent("TX_RESULT %s attempted=%lu sent=%lu",
             sentCount == attemptedCount ? "PASS" : "FAIL",
             static_cast<unsigned long>(attemptedCount), static_cast<unsigned long>(sentCount));
  }
}

#endif

void setup() {
  Serial.begin(115200);
  delay(500);

  logEvent("RUN version=lab4-step1-v1 messages=%lu receiver_queue=%lu app_delay_ms=0 "
           "send_interval_ms=%lu initial_send_delay_ms=%lu transport_timers=off faults=none",
           static_cast<unsigned long>(Step1::MESSAGE_COUNT), static_cast<unsigned long>(RECEIVE_QUEUE_SIZE),
           static_cast<unsigned long>(SEND_INTERVAL_MS), static_cast<unsigned long>(INITIAL_SEND_DELAY_MS));
  const uint8_t testVector[] = "123456789";
  const uint32_t crc = Step1::crc32(testVector, sizeof(testVector) - 1);
  logEvent("CRC_SELF_TEST result=%08lX expected=CBF43926 %s",
           static_cast<unsigned long>(crc), crc == 0xCBF43926u ? "PASS" : "FAIL");
  if (crc == 0xCBF43926u) {
    configured = setupRole();
  }
}

void loop() {
  if (configured) {
    loopRole();
  }
  delay(1);
}
