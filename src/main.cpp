#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <errno.h>
#include <lwip/sockets.h>
#include <unistd.h>

#include "step1_packet.h"

#ifndef LAB4_STEP
#define LAB4_STEP 1
#endif

#ifndef LAB4_FAULT
#define LAB4_FAULT 0
#endif

#ifndef LAB4_APP_DELAY_MS
#define LAB4_APP_DELAY_MS 0
#endif

#ifndef LAB4_START_PAUSED
#define LAB4_START_PAUSED 0
#endif

#if LAB4_STEP < 1 || LAB4_STEP > 5
#error "LAB4_STEP must be between 1 and 5."
#endif

#if LAB4_STEP != 3 && (LAB4_APP_DELAY_MS != 0 || LAB4_START_PAUSED)
#error "Application delay and initial pause are only available in Step 3."
#endif

#if LAB4_APP_DELAY_MS < 0 || (LAB4_START_PAUSED && LAB4_APP_DELAY_MS == 0)
#error "Initial pause requires a positive application delay."
#endif

#if LAB4_FAULT < 0 || LAB4_FAULT > 2 || (LAB4_STEP != 2 && LAB4_FAULT != 0)
#error "Fault injection is only available in Step 2."
#endif

#if LAB4_STEP >= 2
#include <freertos/semphr.h>
#include "go_back_n.h"
#endif

#if LAB4_STEP >= 4
#include "window_update.h"
#endif

#if LAB4_STEP == 5
#include "step5_measurement.h"
#endif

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

#if LAB4_FAULT == 1
#define LAB4_FAULT_NAME "drop-data3"
#elif LAB4_FAULT == 2
#define LAB4_FAULT_NAME "corrupt-ack20"
#else
#define LAB4_FAULT_NAME "none"
#endif

#ifndef LAB4_RUN_ID
#if LAB4_STEP == 1
#define LAB4_RUN_ID "G" STRINGIFY(GROUP_NUMBER) "-Q1-01"
#elif LAB4_STEP == 2
#define LAB4_RUN_ID "G" STRINGIFY(GROUP_NUMBER) "-Q2-" LAB4_FAULT_NAME
#elif LAB4_STEP == 4
#define LAB4_RUN_ID "G" STRINGIFY(GROUP_NUMBER) "-Q4-drop-window-update"
#elif LAB4_START_PAUSED
#define LAB4_RUN_ID "G" STRINGIFY(GROUP_NUMBER) "-Q3-slow-fill"
#elif LAB4_APP_DELAY_MS > 0
#define LAB4_RUN_ID "G" STRINGIFY(GROUP_NUMBER) "-Q3-slow"
#else
#define LAB4_RUN_ID "G" STRINGIFY(GROUP_NUMBER) "-Q3-fast"
#endif
#endif

static const char *WIFI_SSID = "CS640-A4-" STRINGIFY(GROUP_NUMBER);
static const char *WIFI_PASSWORD = "Password123";
static const IPAddress AP_IP(192, 168, 4, 1);
static constexpr uint16_t AP_PORT = 4210;
static constexpr uint16_t CLIENT_PORT = 4211;
static constexpr int TRANSPORT_PROTOCOL = 253;
static constexpr uint32_t INITIAL_SEND_DELAY_MS = LAB4_STEP == 1 ? 2000 : 0;
static constexpr uint32_t SEND_INTERVAL_MS = LAB4_STEP == 1 ? 100 : 0;
static constexpr uint32_t RECEIVE_QUEUE_SIZE = Step1::RECEIVE_QUEUE_SIZE;
#if LAB4_STEP == 5
static constexpr uint32_t MESSAGE_COUNT = Step5::MESSAGES;
#else
static constexpr uint32_t MESSAGE_COUNT = LAB4_STEP >= 3 ? 32 : Step1::MESSAGE_COUNT;
#endif
static constexpr uint32_t APPLICATION_STACK_SIZE = 4096;
#if LAB4_STEP == 5
static constexpr char READY_REQUEST[] = "Q5_HELLO G" STRINGIFY(GROUP_NUMBER);
static constexpr char READY_RESPONSE[] = "Q5_READY G" STRINGIFY(GROUP_NUMBER) "-";
static Step5::Trial trial;
static char runId[32] = "G" STRINGIFY(GROUP_NUMBER) "-Q5-setup";
#else
static constexpr char READY_REQUEST[] = "Q" STRINGIFY(LAB4_STEP) "_HELLO " LAB4_RUN_ID;
static constexpr char READY_RESPONSE[] = "Q" STRINGIFY(LAB4_STEP) "_READY " LAB4_RUN_ID;
static constexpr char runId[] = LAB4_RUN_ID;
#endif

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

#if LAB4_STEP == 2
static Step2::ReceiveFault receiveFault(static_cast<Step2::Fault>(LAB4_FAULT));
#endif

template <typename... Args>
static void logEventAt(uint32_t time, const char *format, Args... args) {
  char message[LAB4_STEP == 5 ? 320 : 240];
  snprintf(message, sizeof(message), format, args...);
  Serial.printf("[%lu ms] [%s] [%s] %s\n",
                static_cast<unsigned long>(time), runId, ROLE_NAME, message);
}

template <typename... Args>
static void logEvent(const char *format, Args... args) {
  logEventAt(millis(), format, args...);
}

// Compile the packet traces out of the timed Step 5 modes.
#define TRACE_EVENT(...) do { if (LAB4_STEP < 5) { logEvent(__VA_ARGS__); } } while (false)
#define TRACE_EVENT_AT(...) do { if (LAB4_STEP < 5) { logEventAt(__VA_ARGS__); } } while (false)

#if LAB4_STEP == 5
static void selectTrial(const Step5::Trial &selection) {
  trial = selection;
  snprintf(runId, sizeof(runId), "G" STRINGIFY(GROUP_NUMBER) "-Q5-%c%u",
           trial.condition, static_cast<unsigned>(trial.number));
}

static void logTrialConfig(const IPAddress &clientIP) {
  logEvent("RUN version=lab4-step5-v1 condition=%c trial=%u messages=%lu receiver_queue=%lu "
           "sender_slots=%lu app_delay_ms=%lu initial_pause=off retransmit_ms=%lu window_repeat_ms=%lu "
           "run_timeout_ms=%lu loss_pct=%u prng=%s seed=%lu",
           trial.condition, static_cast<unsigned>(trial.number), static_cast<unsigned long>(MESSAGE_COUNT),
           static_cast<unsigned long>(RECEIVE_QUEUE_SIZE), static_cast<unsigned long>(Step2::SENDER_SLOTS),
           static_cast<unsigned long>(trial.delayMs()), static_cast<unsigned long>(Step2::RETRANSMIT_MS),
           static_cast<unsigned long>(Step4::WINDOW_REPEAT_MS), static_cast<unsigned long>(Step2::RUN_TIMEOUT_MS),
           trial.condition == 'L' ? 5u : 0u, trial.condition == 'L' ? "xorshift32" : "none",
           static_cast<unsigned long>(trial.lossSeed()));
  logEvent("PEERS client_ip=%s ap_ip=%s", clientIP.toString().c_str(), AP_IP.toString().c_str());
}
#endif

static bool startRawSocket() {
  rawSocket = socket(AF_INET, SOCK_RAW, TRANSPORT_PROTOCOL);
  if (rawSocket < 0) {
    logEvent("SOCKET_ERROR errno=%d", errno);
    return false;
  }
  return true;
}

#if ROLE == 1 || LAB4_STEP >= 2
static uint8_t *readTransport(uint8_t *packet, size_t capacity, size_t &length, uint32_t &peer) {
  const int received = recvfrom(rawSocket, packet, capacity, MSG_DONTWAIT, nullptr, nullptr);
  if (received < 0) {
    if (errno != EAGAIN && errno != EWOULDBLOCK) {
      TRACE_EVENT("RAW_RX socket_error=%d", errno);
    }
    return nullptr;
  }
  if (received < 20 || (packet[0] >> 4) != 4) {
    TRACE_EVENT("RAW_RX discard=invalid_ipv4_header");
    return nullptr;
  }
  const size_t ipHeaderLength = (packet[0] & 0x0F) * 4;
  if (ipHeaderLength < 20 || static_cast<size_t>(received) < ipHeaderLength + Step1::HEADER_SIZE) {
    TRACE_EVENT("RAW_RX discard=truncated_header");
    return nullptr;
  }

  memcpy(&peer, packet + 12, sizeof(peer));
  length = static_cast<size_t>(received) - ipHeaderLength;
  return packet + ipHeaderLength;
}
#endif

#if ROLE == 2 || LAB4_STEP >= 2
static bool sendTransport(const uint8_t *packet, size_t length, uint32_t peer) {
  sockaddr_in destination{};
  destination.sin_family = AF_INET;
  destination.sin_addr.s_addr = peer;
  return sendto(rawSocket, packet, length, 0,
                reinterpret_cast<sockaddr *>(&destination), sizeof(destination)) == static_cast<int>(length);
}
#endif

#if ROLE == 1

#if LAB4_STEP >= 2
static Step2::Receiver receiver;

#if LAB4_STEP >= 3
static SemaphoreHandle_t receiveQueueMutex = nullptr;
static SemaphoreHandle_t queuedMessages = nullptr;
static TaskHandle_t transportTask = nullptr;
static TaskHandle_t applicationTask = nullptr;

static uint16_t queueOccupancy() {
  return static_cast<uint16_t>(uxQueueMessagesWaiting(applicationQueue));
}
#if LAB4_START_PAUSED
static bool initialPauseReleased = false;
#endif
#endif

#if LAB4_STEP >= 4
static Step4::WindowRepeater windowRepeater;
#endif

#if LAB4_STEP == 4
static constexpr uint32_t READ_ONE = 1;
static constexpr uint32_t READ_CONTINUOUSLY = 2;
static bool singleReadGranted = false;

static void handleReadCommand() {
  while (Serial.available() > 0) {
    const int command = Serial.read();
    if (command != 'r' && command != 'R') {
      continue;
    }
    if (singleReadGranted || receiver.accepted() != Step4::TEST_ZERO_ACK ||
        !windowRepeater.reportedFull()) {
      logEvent("APP_READ_COMMAND ignored reason=%s",
               singleReadGranted ? "single_read_already_granted" : "wait_for_ack_8_window_0");
      continue;
    }
    singleReadGranted = true;
    logEvent("APP_READ_COMMAND granted reads=1");
    xTaskNotify(applicationTask, READ_ONE, eSetBits);
  }
}
#endif

#if LAB4_STEP == 5
static Step5::ReceiverMetrics metrics;
static Step5::DataLoss dataLoss;
static bool trialAnnounced = false;
static bool automaticSummaryPrinted = false;
static char pendingCondition = '\0';

static Step5::ReceiverMetrics metricsSnapshot() {
  xSemaphoreTake(receiveQueueMutex, portMAX_DELAY);
  const Step5::ReceiverMetrics snapshot = metrics;
  xSemaphoreGive(receiveQueueMutex);
  return snapshot;
}

static void logReceiverSummary(const Step5::ReceiverMetrics &snapshot, bool final, uint32_t now) {
  const uint32_t elapsed = snapshot.elapsedMs(now);
  const bool timedOut = !snapshot.finished && elapsed >= Step2::RUN_TIMEOUT_MS;
  logEvent("Q5_AP status=%s snapshot=%s started=%u elapsed_ms=%lu accepted=%lu delivered=%lu verified=%lu "
           "bytes=%lu order_errors=%lu payload_errors=%lu deliberate_drops=%lu peak_queue=%u full_queue_discards=%lu",
           snapshot.passed() ? "PASS" : (snapshot.finished || timedOut ? "FAIL" : "INCOMPLETE"),
           final ? "final" : "auto", snapshot.started ? 1u : 0u,
           static_cast<unsigned long>(timedOut ? Step2::RUN_TIMEOUT_MS : elapsed),
           static_cast<unsigned long>(snapshot.accepted), static_cast<unsigned long>(snapshot.delivered),
           static_cast<unsigned long>(snapshot.verified), static_cast<unsigned long>(snapshot.bytes),
           static_cast<unsigned long>(snapshot.orderErrors), static_cast<unsigned long>(snapshot.payloadErrors),
           static_cast<unsigned long>(snapshot.deliberateDrops), static_cast<unsigned>(snapshot.peakQueue),
           static_cast<unsigned long>(snapshot.fullQueueDiscards));
}

static void handleTrialCommands() {
  while (Serial.available() > 0) {
    const int command = Serial.read();
    if (trial.valid()) {
      if (command == 's' || command == 'S') {
        logReceiverSummary(metricsSnapshot(), true, millis());
      }
      continue;
    }
    if (command == 'F' || command == 'f' || command == 'S' || command == 's' ||
        command == 'L' || command == 'l') {
      pendingCondition = static_cast<char>(command >= 'a' ? command - ('a' - 'A') : command);
    } else if (command >= '1' && command <= '3' && pendingCondition != '\0') {
      Step5::Trial selection;
      selection.condition = pendingCondition;
      selection.number = static_cast<uint8_t>(command - '0');
      selectTrial(selection);
      dataLoss.seed(trial.lossSeed());
      logEvent("TRIAL_SELECTED condition=%c trial=%u", trial.condition, static_cast<unsigned>(trial.number));
      xTaskNotifyGive(applicationTask);
    }
  }
}

static void pollReceiverSummary() {
  if (automaticSummaryPrinted || !trialAnnounced) {
    return;
  }
  const auto snapshot = metricsSnapshot();
  const uint32_t now = millis();
  if (snapshot.finished || (snapshot.started && snapshot.elapsedMs(now) >= Step2::RUN_TIMEOUT_MS)) {
    automaticSummaryPrinted = true;
    logReceiverSummary(snapshot, false, now);
  }
}
#endif

static void sendAck(uint32_t peer, const char *reason) {
#if LAB4_STEP >= 3
  // Protect the accepted sequence and occupancy as one advertised snapshot.
  xSemaphoreTake(receiveQueueMutex, portMAX_DELAY);
  const uint32_t acknowledged = receiver.accepted();
  const uint16_t occupancy = queueOccupancy();
  xSemaphoreGive(receiveQueueMutex);
  const uint16_t window = Step2::freeReceiveSlots(occupancy);
#else
  const uint32_t acknowledged = receiver.accepted();
  const uint16_t window = Step2::WINDOW;
#endif

#if LAB4_STEP >= 4
  if (window > 0 && windowRepeater.openWindow(millis())) {
    TRACE_EVENT("WINDOW_REOPEN z=%lu ack=%lu window=%u repeat_ms=%lu",
             static_cast<unsigned long>(windowRepeater.zeroAck()),
             static_cast<unsigned long>(acknowledged), static_cast<unsigned>(window),
             static_cast<unsigned long>(Step4::WINDOW_REPEAT_MS));
  }
#endif

  uint8_t header[Step1::HEADER_SIZE];
  Step1::encodeAckHeader(header, acknowledged, window);
  const bool sent = sendTransport(header, sizeof(header), peer);
  const int socketError = sent ? 0 : errno;
#if LAB4_STEP >= 3
  TRACE_EVENT("ACK_TX ack=%lu window=%u queue=%u reason=%s result=%s errno=%d",
           static_cast<unsigned long>(acknowledged), static_cast<unsigned>(window),
           static_cast<unsigned>(occupancy), reason, sent ? "sent" : "error", socketError);
#if LAB4_STEP >= 4
  if (sent && window == 0 && windowRepeater.advertiseZero(acknowledged)) {
    TRACE_EVENT("WINDOW_ZERO z=%lu", static_cast<unsigned long>(windowRepeater.zeroAck()));
#if LAB4_STEP == 4
    if (acknowledged == Step4::TEST_ZERO_ACK && !singleReadGranted) {
      logEvent("TEST_READY type_r_after_client_ack_8_window_0");
    }
#endif
  }
#endif
#if LAB4_START_PAUSED
  if (!initialPauseReleased && sent && window == 0) {
    initialPauseReleased = true;
    logEvent("APP_INITIAL_PAUSE end queue=%u", static_cast<unsigned>(occupancy));
    xTaskNotifyGive(applicationTask);
  }
#endif
#else
  TRACE_EVENT("ACK_TX ack=%lu window=%u reason=%s result=%s errno=%d",
           static_cast<unsigned long>(acknowledged), static_cast<unsigned>(window),
           reason, sent ? "sent" : "error", socketError);
#endif
}
#endif

static void receiveApplication(void *) {
  ApplicationMessage message;
#if LAB4_STEP == 5
  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
  const TickType_t readDelay = pdMS_TO_TICKS(trial.delayMs());
#else
  uint32_t delivered = 0;
  uint32_t verified = 0;
  uint32_t deliveredBytes = 0;
  bool ordered = true;
#endif
#if LAB4_STEP == 4
  bool readContinuously = false;
#endif

#if LAB4_START_PAUSED
  logEvent("APP_INITIAL_PAUSE start until_queue=%lu", static_cast<unsigned long>(RECEIVE_QUEUE_SIZE));
  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
#endif

  for (;;) {
#if LAB4_STEP == 4
    if (!readContinuously) {
      logEvent("APP_PAUSED read_count=%lu", static_cast<unsigned long>(delivered));
      uint32_t permission = 0;
      if (xTaskNotifyWait(0, UINT32_MAX, &permission, portMAX_DELAY) != pdTRUE) {
        continue;
      }
      readContinuously = (permission & READ_CONTINUOUSLY) != 0;
    }
#endif
#if LAB4_STEP == 5
    if (readDelay > 0) {
      vTaskDelay(readDelay);
    }
#else
#if LAB4_APP_DELAY_MS > 0
    vTaskDelay(pdMS_TO_TICKS(LAB4_APP_DELAY_MS));
#endif
    TRACE_EVENT("APP_WAIT next=%lu", static_cast<unsigned long>(delivered + 1));
#endif
#if LAB4_STEP >= 3
    // Wait for an item outside the mutex, then pop and sample the queue under the mutex.
    xSemaphoreTake(queuedMessages, portMAX_DELAY);
    xSemaphoreTake(receiveQueueMutex, portMAX_DELAY);
    const bool read = xQueueReceive(applicationQueue, &message, 0) == pdTRUE;
    const uint16_t occupancy = queueOccupancy();
#if LAB4_STEP == 5
    if (read) {
      metrics.updateQueue(occupancy);
    }
#else
    const uint32_t readAt = millis();
#endif
    xSemaphoreGive(receiveQueueMutex);
    if (!read) {
      logEvent("APP_QUEUE_ERROR expected_item");
      continue;
    }
    xTaskNotifyGive(transportTask);
#else
    if (xQueueReceive(applicationQueue, &message, portMAX_DELAY) != pdTRUE) {
      continue;
    }
#endif

    const bool payloadOk = Step1::verifyPayload(message.payload, message.sequence, message.length, MESSAGE_COUNT);
#if LAB4_STEP == 5
    const uint32_t verifiedAt = millis();
    xSemaphoreTake(receiveQueueMutex, portMAX_DELAY);
    metrics.read(message.sequence, message.length, payloadOk, verifiedAt);
    xSemaphoreGive(receiveQueueMutex);
#else
    ++delivered;
    deliveredBytes += message.length;
    const bool inOrder = message.sequence == delivered;
    ordered = ordered && inOrder;
    if (payloadOk && inOrder) {
      ++verified;
    }

#if LAB4_STEP >= 3
    TRACE_EVENT_AT(readAt, "APP_READ seq=%lu len=%u queue=%u window=%u order=%s payload=%s",
               static_cast<unsigned long>(message.sequence), static_cast<unsigned>(message.length),
               static_cast<unsigned>(occupancy), static_cast<unsigned>(Step2::freeReceiveSlots(occupancy)),
               inOrder ? "PASS" : "FAIL", payloadOk ? "PASS" : "FAIL");
#else
    TRACE_EVENT("APP_READ seq=%lu len=%u queue=%u order=%s payload=%s",
             static_cast<unsigned long>(message.sequence), static_cast<unsigned>(message.length),
             static_cast<unsigned>(uxQueueMessagesWaiting(applicationQueue)),
             inOrder ? "PASS" : "FAIL", payloadOk ? "PASS" : "FAIL");
#endif

    if (message.sequence == MESSAGE_COUNT || delivered == MESSAGE_COUNT) {
      const bool complete = delivered == MESSAGE_COUNT && verified == MESSAGE_COUNT;
      logEvent("APP_RESULT %s delivered=%lu verified=%lu bytes=%lu order=%s",
               complete ? "PASS" : "FAIL", static_cast<unsigned long>(delivered),
               static_cast<unsigned long>(verified), static_cast<unsigned long>(deliveredBytes),
               ordered ? "PASS" : "FAIL");
    }
#endif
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
  TaskHandle_t *appHandle = nullptr;
#if LAB4_STEP >= 3
  receiveQueueMutex = xSemaphoreCreateMutex();
  queuedMessages = xSemaphoreCreateCounting(RECEIVE_QUEUE_SIZE, 0);
  if (receiveQueueMutex == nullptr || queuedMessages == nullptr) {
    logEvent("APP_QUEUE_SYNC_CREATE_ERROR");
    return false;
  }
  transportTask = xTaskGetCurrentTaskHandle();
  appHandle = &applicationTask;
#endif
  if (xTaskCreate(receiveApplication, "receiveApp", APPLICATION_STACK_SIZE, nullptr, 1, appHandle) != pdPASS) {
    logEvent("APP_TASK_CREATE_ERROR");
    return false;
  }

  logEvent("AP_READY ssid=%s ap_ip=%s", WIFI_SSID, WiFi.softAPIP().toString().c_str());
#if LAB4_STEP == 5
  logEvent("TRIAL_READY type_F1_to_F3_S1_to_S3_or_L1_to_L3");
#endif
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
#if LAB4_STEP == 5
  if (!trial.valid()) {
    return;
  }
  char response[sizeof(READY_RESPONSE) + 2];
  const int lengthToSend = snprintf(response, sizeof(response), "%s%c%u",
                                    READY_RESPONSE, trial.condition, static_cast<unsigned>(trial.number));
#else
  const char *response = READY_RESPONSE;
  const size_t lengthToSend = sizeof(READY_RESPONSE) - 1;
#endif
  if (udp.beginPacket(clientIP, udp.remotePort()) != 1 ||
      udp.print(response) != static_cast<size_t>(lengthToSend) || udp.endPacket() != 1) {
    logEvent("READY_SEND_ERROR");
    return;
  }
#if LAB4_STEP == 5
  if (!trialAnnounced) {
    trialAnnounced = true;
    logTrialConfig(clientIP);
  }
#else
  logEvent("READY_SENT client_ip=%s ap_ip=%s",
           clientIP.toString().c_str(), WiFi.softAPIP().toString().c_str());
#endif
}

static void receiveData() {
  uint8_t packet[60 + Step1::HEADER_SIZE + Step1::MAX_PAYLOAD_SIZE];
  size_t transportLength;
  uint32_t peer;
  uint8_t *headerBytes = readTransport(packet, sizeof(packet), transportLength, peer);
  if (headerBytes == nullptr) {
    return;
  }
  const Step1::PacketHeader header = Step1::decodePacketHeader(headerBytes);
  const unsigned long sequence = header.sequence;
  const unsigned length = header.length;
  if (!Step1::validDataHeader(header, transportLength)) {
    TRACE_EVENT("DATA_RX seq=%lu len=%u discard=invalid_transport_header", sequence, length);
    return;
  }

#if LAB4_STEP >= 2
  const auto disposition = receiver.inspect(header.sequence, peer);
  if (disposition == Step2::DataResult::WrongPeer || disposition == Step2::DataResult::WaitingForFirst) {
    TRACE_EVENT("DATA_RX seq=%lu len=%u discard=%s", sequence, length,
             disposition == Step2::DataResult::WrongPeer ? "wrong_peer" : "waiting_for_data1");
    return;
  }
#if LAB4_STEP == 2
  if (receiveFault.dropData(header.sequence)) {
    logEvent("FAULT drop first DATA seq=%lu len=%u", sequence, length);
    return;
  }
#endif
#endif

  const uint32_t computedCrc = Step1::recalculateCrc(headerBytes, transportLength, header.crc);
  if (computedCrc != header.crc) {
    TRACE_EVENT("DATA_RX seq=%lu len=%u discard=bad_crc received=%08lX computed=%08lX",
             sequence, length, static_cast<unsigned long>(header.crc), static_cast<unsigned long>(computedCrc));
    return;
  }

#if LAB4_STEP == 5
  if (dataLoss.drop()) {
    ++metrics.deliberateDrops;
    return;
  }
#endif

#if LAB4_STEP >= 2
  if (disposition != Step2::DataResult::InOrder) {
    const char *reason = disposition == Step2::DataResult::Duplicate ? "duplicate" : "out_of_order";
    TRACE_EVENT("DATA_RX seq=%lu len=%u crc=PASS discard=%s", sequence, length, reason);
    sendAck(peer, reason);
    return;
  }
#endif

  if (LAB4_STEP == 1 && header.sequence == 1) {
    char hex[Step1::HEADER_SIZE * 3] = {};
    for (size_t i = 0; i < Step1::HEADER_SIZE; ++i) {
      snprintf(hex + 3 * i, 3, "%02X", static_cast<unsigned>(headerBytes[i]));
      if (i + 1 < Step1::HEADER_SIZE) {
        hex[3 * i + 2] = ' ';
      }
    }
    TRACE_EVENT("DATA_HEADER bytes=%s src=%u dst=%u seq=%lu ack=%lu len=%u window=%u "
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
#if LAB4_STEP >= 3
  xSemaphoreTake(receiveQueueMutex, portMAX_DELAY);
#endif
  const bool queued = xQueueSend(applicationQueue, &message, 0) == pdTRUE;
#if LAB4_STEP >= 3
  if (queued) {
    receiver.accept(header.sequence, peer);
  }
  const uint16_t occupancy = queueOccupancy();
  const uint32_t receivedAt = millis();
#if LAB4_STEP == 5
  if (queued) {
    metrics.accept(receivedAt);
    metrics.updateQueue(occupancy);
  } else {
    ++metrics.fullQueueDiscards;
  }
#endif
  xSemaphoreGive(receiveQueueMutex);
#endif
  if (!queued) {
    TRACE_EVENT("DATA_RX seq=%lu len=%u crc=PASS discard=queue_full", sequence, length);
#if LAB4_STEP >= 2
    sendAck(peer, "queue_full");
#endif
    return;
  }

#if LAB4_STEP >= 3
  TRACE_EVENT_AT(receivedAt, "DATA_RX seq=%lu len=%u crc=PASS accepted queue=%u window=%u",
             sequence, length, static_cast<unsigned>(occupancy),
             static_cast<unsigned>(Step2::freeReceiveSlots(occupancy)));
#if LAB4_STEP >= 4
  if (windowRepeater.accepted(header.sequence)) {
    TRACE_EVENT("WINDOW_RECOVERED z=%lu seq=%lu",
             static_cast<unsigned long>(windowRepeater.zeroAck()), sequence);
  }
#endif
  sendAck(peer, "accepted");
  xSemaphoreGive(queuedMessages);
#if LAB4_STEP == 4
  if (singleReadGranted && header.sequence == Step4::TEST_ZERO_ACK + 1) {
    logEvent("APP_RESUME after_data=%lu", sequence);
    xTaskNotify(applicationTask, READ_CONTINUOUSLY, eSetBits);
  }
#endif
#else
  TRACE_EVENT("DATA_RX seq=%lu len=%u crc=PASS accepted", sequence, length);
#if LAB4_STEP == 2
  receiver.accept(header.sequence, peer);
  sendAck(peer, "accepted");
#endif
#endif
}

static void loopRole() {
  handleReadyRequest();
#if LAB4_STEP == 4
  handleReadCommand();
#elif LAB4_STEP == 5
  handleTrialCommands();
  if (!trialAnnounced) {
    return;
  }
#endif
#if LAB4_STEP >= 3
  // The transport task owns the socket. Consume one notification for each queue read.
  while (ulTaskNotifyTake(pdFALSE, 0) != 0) {
    sendAck(receiver.senderAddress(), "app_read");
  }
#endif
  receiveData();
#if LAB4_STEP >= 4
  const uint32_t now = millis();
  if (windowRepeater.repeatDue(now)) {
    const uint32_t elapsed = windowRepeater.elapsed(now);
    windowRepeater.repeated(now);
    TRACE_EVENT("WINDOW_REPEAT z=%lu elapsed_ms=%lu",
             static_cast<unsigned long>(windowRepeater.zeroAck()), static_cast<unsigned long>(elapsed));
    sendAck(receiver.senderAddress(), "window_repeat");
  }
#endif
#if LAB4_STEP == 5
  pollReceiverSummary();
#endif
}

#else

static bool clientConnected = false;
static bool udpStarted = false;
static bool apReceiverReady = false;
static bool runFinished = false;
static uint32_t lastHelloMs = 0;
static uint32_t lastSendMs = 0;
static uint32_t lastSocketAttemptMs = 0;
static bool dataStarted = false;

#if LAB4_STEP >= 2
struct RetainedMessage {
  ApplicationMessage data;
  uint32_t attempts;
};

static RetainedMessage senderSlots[Step2::SENDER_SLOTS];
static SemaphoreHandle_t freeSlots = nullptr;
static Step2::Sender sender(LAB4_STEP >= 3);
static uint32_t runStartedMs = 0;
#if LAB4_STEP == 4
static Step4::DropFirstWindowUpdate windowUpdateFault;
#elif LAB4_STEP == 5
static uint32_t retransmissions = 0;
static uint32_t localSendErrors = 0;

static void logSenderSummary(bool passed, const char *reason) {
  const uint32_t elapsed = millis() - runStartedMs;
  if (passed && elapsed > Step2::RUN_TIMEOUT_MS) {
    passed = false;
    reason = "run_timeout";
  }
  logEvent("Q5_CLIENT status=%s reason=%s acked=%lu highest_sent=%lu "
           "retransmissions=%lu local_send_errors=%lu sender_elapsed_ms=%lu",
           passed ? "PASS" : "FAIL", reason, static_cast<unsigned long>(sender.acknowledged()),
           static_cast<unsigned long>(sender.highestSent()), static_cast<unsigned long>(retransmissions),
           static_cast<unsigned long>(localSendErrors), static_cast<unsigned long>(elapsed));
}
#endif

static RetainedMessage &slotFor(uint32_t sequence) {
  return senderSlots[(sequence - 1) % Step2::SENDER_SLOTS];
}

static void sendApplication(void *) {
  for (uint32_t sequence = 1; sequence <= MESSAGE_COUNT; ++sequence) {
    xSemaphoreTake(freeSlots, portMAX_DELAY);
    RetainedMessage &slot = slotFor(sequence);
    slot.data.sequence = sequence;
    slot.data.length = Step1::payloadLength(sequence, MESSAGE_COUNT);
    Step1::fillPayload(slot.data.payload, sequence, slot.data.length);
    slot.attempts = 0;
    xQueueSend(applicationQueue, &sequence, portMAX_DELAY);
  }
  vTaskDelete(nullptr);
}
#else
static uint32_t attemptedCount = 0;
static uint32_t sentCount = 0;

static void sendApplication(void *) {
  ApplicationMessage message{};
  for (uint32_t sequence = 1; sequence <= MESSAGE_COUNT; ++sequence) {
    message.sequence = sequence;
    message.length = Step1::payloadLength(sequence, MESSAGE_COUNT);
    Step1::fillPayload(message.payload, sequence, message.length);
    xQueueSend(applicationQueue, &message, portMAX_DELAY);
  }
  vTaskDelete(nullptr);
}
#endif

static bool setupRole() {
#if LAB4_STEP >= 2
  freeSlots = xSemaphoreCreateCounting(Step2::SENDER_SLOTS, Step2::SENDER_SLOTS);
  if (freeSlots == nullptr) {
    logEvent("SENDER_BUFFER_CREATE_ERROR");
    return false;
  }
  applicationQueue = xQueueCreate(Step2::SENDER_SLOTS, sizeof(uint32_t));
#else
  applicationQueue = xQueueCreate(1, sizeof(ApplicationMessage));
#endif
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
      if (dataStarted) {
        runFinished = true;
#if LAB4_STEP == 5
        logSenderSummary(false, "wifi_disconnected");
#elif LAB4_STEP >= 2
        logEvent("TX_RESULT FAIL reason=wifi_disconnected acked=%lu highest_sent=%lu",
                 static_cast<unsigned long>(sender.acknowledged()),
                 static_cast<unsigned long>(sender.highestSent()));
#else
        logEvent("TX_RESULT FAIL reason=wifi_disconnected sent=%lu",
                 static_cast<unsigned long>(sentCount));
#endif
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
  constexpr size_t readyPrefixLength = sizeof(READY_RESPONSE) - 1;
  constexpr size_t responseLength = readyPrefixLength + (LAB4_STEP == 5 ? 2 : 0);
  if (packetSize != responseLength) {
    udp.flush();
    return;
  }

  char response[responseLength];
  const int length = udp.read(response, sizeof(response));
  if (udp.remoteIP() != AP_IP || udp.remotePort() != AP_PORT || length != packetSize ||
      memcmp(response, READY_RESPONSE, readyPrefixLength) != 0) {
    return;
  }
#if LAB4_STEP == 5
  Step5::Trial selection;
  selection.condition = response[readyPrefixLength];
  selection.number = static_cast<uint8_t>(response[readyPrefixLength + 1] - '0');
  if (!selection.valid()) {
    return;
  }
  selectTrial(selection);
  logTrialConfig(WiFi.localIP());
#endif
  apReceiverReady = true;
  lastSendMs = millis();
  logEvent("READY_RECEIVED first_send_delay_ms=%lu", static_cast<unsigned long>(INITIAL_SEND_DELAY_MS));
}

static bool sendData(const ApplicationMessage &message, bool retry) {
#if LAB4_STEP == 5
  retransmissions += retry;
#endif
  uint8_t packet[Step1::HEADER_SIZE + Step1::MAX_PAYLOAD_SIZE];
  memcpy(packet + Step1::HEADER_SIZE, message.payload, message.length);
  Step1::encodeDataHeader(packet, message.sequence, message.length);

  const char *attempt = retry ? "retry" : "first";
  const size_t packetLength = Step1::HEADER_SIZE + message.length;
  if (!sendTransport(packet, packetLength, static_cast<uint32_t>(AP_IP))) {
#if LAB4_STEP == 5
    ++localSendErrors;
#endif
    TRACE_EVENT("DATA_TX seq=%lu len=%u attempt=%s result=error errno=%d",
             static_cast<unsigned long>(message.sequence), static_cast<unsigned>(message.length), attempt, errno);
    return false;
  }

  TRACE_EVENT("DATA_TX seq=%lu len=%u attempt=%s result=sent crc=%08lX",
           static_cast<unsigned long>(message.sequence), static_cast<unsigned>(message.length), attempt,
           static_cast<unsigned long>(Step1::read32(packet + Step1::CRC_OFFSET)));
  return true;
}

#if LAB4_STEP >= 2
static void receiveAck() {
  uint8_t packet[60 + Step1::HEADER_SIZE + Step1::MAX_PAYLOAD_SIZE];
  size_t length;
  uint32_t peer;
  uint8_t *headerBytes = readTransport(packet, sizeof(packet), length, peer);
  if (headerBytes == nullptr) {
    return;
  }
  if (peer != static_cast<uint32_t>(AP_IP)) {
    TRACE_EVENT("ACK_RX discard=wrong_peer");
    return;
  }

  const auto header = Step1::decodePacketHeader(headerBytes);
  const unsigned long acknowledgment = header.acknowledgment;
  if (!Step1::validAckHeader(header, length)) {
    TRACE_EVENT("ACK_RX ack=%lu discard=invalid_transport_header", acknowledgment);
    return;
  }
#if LAB4_STEP == 2
  if (receiveFault.corruptAck(headerBytes, header.acknowledgment)) {
    logEvent("FAULT corrupt first ACK ack=%lu byte=15 xor=01", acknowledgment);
  }
#elif LAB4_STEP == 4
  if (windowUpdateFault.drop(header.acknowledgment, header.window)) {
    logEvent("FAULT drop first window update ack=%lu window=%u As=%lu R=%lu outstanding=%lu",
             acknowledgment, static_cast<unsigned>(header.window),
             static_cast<unsigned long>(sender.acknowledged()), static_cast<unsigned long>(sender.sendLimit()),
             static_cast<unsigned long>(sender.outstanding()));
    return;
  }
#endif

  const uint32_t computedCrc = Step1::recalculateCrc(headerBytes, length, header.crc);
  const unsigned window = Step1::read16(headerBytes + 14);
  if (computedCrc != header.crc) {
    TRACE_EVENT("ACK_RX ack=%lu window=%u discard=bad_crc received=%08lX computed=%08lX As=%lu",
             acknowledgment, window, static_cast<unsigned long>(header.crc),
             static_cast<unsigned long>(computedCrc), static_cast<unsigned long>(sender.acknowledged()));
    return;
  }
#if LAB4_STEP >= 3
  if (window > RECEIVE_QUEUE_SIZE) {
#else
  if (window != Step2::WINDOW) {
#endif
    TRACE_EVENT("ACK_RX ack=%lu window=%u discard=invalid_window", acknowledgment, window);
    return;
  }

  const uint32_t previous = sender.acknowledged();
#if LAB4_STEP >= 3
  const uint32_t previousLimit = sender.sendLimit();
#endif
  const auto result = sender.acknowledge(header.acknowledgment, millis(), window);
  if (result == Step2::AckResult::Invalid) {
    TRACE_EVENT("ACK_RX ack=%lu discard=beyond_highest_sent highest_sent=%lu",
             acknowledgment, static_cast<unsigned long>(sender.highestSent()));
    return;
  }
  const uint32_t acknowledged = sender.acknowledged();
  for (uint32_t freed = previous; freed < acknowledged; ++freed) {
    xSemaphoreGive(freeSlots);
  }
  TRACE_EVENT("ACK_RX ack=%lu window=%u crc=PASS result=%s As=%lu outstanding=%lu",
           acknowledgment, window,
           result == Step2::AckResult::Advanced ? "advanced" : "repeated",
           static_cast<unsigned long>(acknowledged), static_cast<unsigned long>(sender.outstanding()));

#if LAB4_STEP >= 3
  if (sender.sendLimit() > previousLimit) {
    TRACE_EVENT("TX_LIMIT a=%lu w=%u previous_R=%lu R=%lu allowed_first=%lu allowed_last=%lu",
             acknowledgment, window, static_cast<unsigned long>(previousLimit),
             static_cast<unsigned long>(sender.sendLimit()), static_cast<unsigned long>(previousLimit + 1),
             static_cast<unsigned long>(sender.sendLimit()));
  }
#endif

  if (acknowledged == MESSAGE_COUNT) {
    runFinished = true;
#if LAB4_STEP == 5
    logSenderSummary(true, "complete");
#else
    logEvent("TX_RESULT PASS acked=%lu", static_cast<unsigned long>(acknowledged));
#endif
  }
}

static void transmitPending() {
  const uint32_t now = millis();
  const uint32_t elapsed = sender.timerElapsed(now);
  if (sender.startRetryIfExpired(now)) {
    TRACE_EVENT("TIMEOUT elapsed_ms=%lu first=%lu last=%lu As=%lu",
             static_cast<unsigned long>(elapsed), static_cast<unsigned long>(sender.nextRetry()),
             static_cast<unsigned long>(sender.lastRetry()), static_cast<unsigned long>(sender.acknowledged()));
  }
  if (sender.nextRetry() != 0) {
    RetainedMessage &slot = slotFor(sender.nextRetry());
    ++slot.attempts;
    if (sendData(slot.data, true)) {
      sender.sentRetry();
    }
    return;  // Process another incoming ACK before the next retry attempt.
  }

  uint32_t sequence;
  while (sender.canSendNext() && xQueuePeek(applicationQueue, &sequence, 0) == pdTRUE) {
    RetainedMessage &slot = slotFor(sequence);
    const uint32_t sendAt = millis();
    if (!dataStarted) {
      dataStarted = true;
      runStartedMs = sendAt;
    }
    if (!sendData(slot.data, slot.attempts++ != 0)) {
      return;  // Leave the new sequence queued until the socket accepts it.
    }
    xQueueReceive(applicationQueue, &sequence, 0);
    sender.sentNew(sendAt);
    TRACE_EVENT("FLIGHT As=%lu highest_sent=%lu outstanding=%lu",
             static_cast<unsigned long>(sender.acknowledged()), static_cast<unsigned long>(sender.highestSent()),
             static_cast<unsigned long>(sender.outstanding()));
  }
}
#endif

static void loopRole() {
#if LAB4_STEP >= 2
  if (!runFinished && dataStarted && millis() - runStartedMs >= Step2::RUN_TIMEOUT_MS) {
    runFinished = true;
#if LAB4_STEP == 5
    logSenderSummary(false, "run_timeout");
#else
    logEvent("TX_RESULT FAIL reason=run_timeout acked=%lu highest_sent=%lu",
             static_cast<unsigned long>(sender.acknowledged()),
             static_cast<unsigned long>(sender.highestSent()));
#endif
  }
#endif
  if (runFinished || !socketsReady()) {
    return;
  }
  if (!apReceiverReady) {
    waitForAp();
    return;
  }

#if LAB4_STEP >= 2
  receiveAck();
  if (!runFinished) {
    transmitPending();
  }
#else
  const uint32_t interval = attemptedCount == 0 ? INITIAL_SEND_DELAY_MS : SEND_INTERVAL_MS;
  if (millis() - lastSendMs < interval) {
    return;
  }

  ApplicationMessage message;
  if (xQueueReceive(applicationQueue, &message, 0) != pdTRUE) {
    return;
  }
  lastSendMs = millis();
  dataStarted = true;
  if (sendData(message, false)) {
    ++sentCount;
  }
  if (++attemptedCount == MESSAGE_COUNT) {
    runFinished = true;
    logEvent("TX_RESULT %s attempted=%lu sent=%lu",
             sentCount == attemptedCount ? "PASS" : "FAIL",
             static_cast<unsigned long>(attemptedCount), static_cast<unsigned long>(sentCount));
  }
#endif
}

#endif

void setup() {
  Serial.begin(115200);
  delay(500);

#if LAB4_STEP == 5
  logEvent("BOOT version=lab4-step5-v1 waiting_for_trial");
#elif LAB4_STEP == 4
  logEvent("RUN version=lab4-step4-v1 messages=%lu receiver_queue=%lu sender_slots=%lu app_delay_ms=0 "
           "initial_pause=on retransmit_ms=%lu window_repeat_ms=%lu run_timeout_ms=%lu faults=drop-ack-8-1",
           static_cast<unsigned long>(MESSAGE_COUNT), static_cast<unsigned long>(RECEIVE_QUEUE_SIZE),
           static_cast<unsigned long>(Step2::SENDER_SLOTS), static_cast<unsigned long>(Step2::RETRANSMIT_MS),
           static_cast<unsigned long>(Step4::WINDOW_REPEAT_MS), static_cast<unsigned long>(Step2::RUN_TIMEOUT_MS));
#elif LAB4_STEP == 3
  logEvent("RUN version=lab4-step3-v1 messages=%lu receiver_queue=%lu sender_slots=%lu app_delay_ms=%u "
           "initial_pause=%s ack_window=available_slots retransmit_ms=%lu run_timeout_ms=%lu faults=none",
           static_cast<unsigned long>(MESSAGE_COUNT), static_cast<unsigned long>(RECEIVE_QUEUE_SIZE),
           static_cast<unsigned long>(Step2::SENDER_SLOTS), static_cast<unsigned>(LAB4_APP_DELAY_MS),
           LAB4_START_PAUSED ? "on" : "off",
           static_cast<unsigned long>(Step2::RETRANSMIT_MS), static_cast<unsigned long>(Step2::RUN_TIMEOUT_MS));
#elif LAB4_STEP == 2
  logEvent("RUN version=lab4-step2-v1 messages=%lu receiver_queue=%lu sender_slots=%lu app_delay_ms=0 "
           "send_interval_ms=0 ack_window=%u retransmit_ms=%lu run_timeout_ms=%lu faults=%s",
           static_cast<unsigned long>(MESSAGE_COUNT), static_cast<unsigned long>(RECEIVE_QUEUE_SIZE),
           static_cast<unsigned long>(Step2::SENDER_SLOTS), static_cast<unsigned>(Step2::WINDOW),
           static_cast<unsigned long>(Step2::RETRANSMIT_MS), static_cast<unsigned long>(Step2::RUN_TIMEOUT_MS),
           LAB4_FAULT_NAME);
#else
  logEvent("RUN version=lab4-step1-v1 messages=%lu receiver_queue=%lu app_delay_ms=0 "
           "send_interval_ms=%lu initial_send_delay_ms=%lu transport_timers=off faults=none",
           static_cast<unsigned long>(MESSAGE_COUNT), static_cast<unsigned long>(RECEIVE_QUEUE_SIZE),
           static_cast<unsigned long>(SEND_INTERVAL_MS), static_cast<unsigned long>(INITIAL_SEND_DELAY_MS));
#endif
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
