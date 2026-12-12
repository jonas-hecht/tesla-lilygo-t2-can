// CAN sniffer and garage-door trigger for the LilyGO T-2CAN on the Tesla's Vehicle CAN.
//
// The car is read through the ESP32-S3's built-in TWAI controller, which runs in
// listen-only mode: it never transmits, not even ACK bits, so it cannot disturb
// the bus. The board's MCP2515 port is left unused.
//
// Tilting the right scroll wheel left/right pulses the impulse output of the
// left/right door's Shelly Plus Uni over Wi-Fi (Shelly Gen2 HTTP RPC). The pulse
// length comes from the Shelly's own auto-off setting.
//
// Output and commands go over the USB serial port (see README.md for the workflow).

#include <Arduino.h>
#include <HTTPClient.h>
#include <WiFi.h>
#include "driver/twai.h"
#include "secrets.h"

static constexpr gpio_num_t CAN_TX_PIN = GPIO_NUM_7;
static constexpr gpio_num_t CAN_RX_PIN = GPIO_NUM_6;
static constexpr uint32_t DEFAULT_KBPS = 500;
static constexpr uint32_t STATS_INTERVAL_MS = 2000;
static constexpr uint32_t SILENCE_WARN_MS = 5000;
static constexpr uint32_t DEFAULT_LEARN_S = 10;
static constexpr size_t STD_ID_COUNT = 0x800;

// Steering-wheel switches: 0x3C2 frames with mux byte 0x29 carry the right wheel's
// tilts in byte 1 as 2-bit fields (01 released, 10 pressed), left tilt in bits 0-1,
// right tilt in bits 2-3. Field index n triggers DOORS[n].
static constexpr uint32_t SWC_ID = 0x3C2;
static constexpr uint8_t SWC_MUX = 0x29;
static constexpr uint8_t TILT_PRESSED = 0b10;

struct Door {
  const char *name;
  const char *shellyHost;
};
static constexpr Door DOORS[] = {{"left", "192.168.50.6"}, {"right", "192.168.50.5"}};
static constexpr size_t DOOR_COUNT = sizeof(DOORS) / sizeof(DOORS[0]);
static constexpr int SHELLY_IMPULSE_SWITCH = 1;
static constexpr uint32_t HTTP_TIMEOUT_MS = 1000;
// Retries must end before the Shelly's auto-off (3 s): a repeated "on" while the
// output is still on is a no-op, a later one would start a second pulse.
static constexpr uint32_t DOOR_RETRY_WINDOW_MS = 2500;
static constexpr uint32_t WIFI_RETRY_MS = 30000;

enum class Mode { Stats, Dump, Changes };

// Per standard-ID state used to spot which bytes react to a button press.
struct IdSlot {
  uint8_t data[8];
  uint8_t noise[8];  // bits that changed while learning; ignored in Changes mode
  uint8_t dlc;
  bool seen;
  uint32_t count;
};

static IdSlot slots[STD_ID_COUNT];
static bool filter[STD_ID_COUNT];
static bool filterActive = false;

static Mode mode = Mode::Stats;
static uint32_t bitrateKbps = DEFAULT_KBPS;
static bool learning = false;
static uint32_t learnUntilMs = 0;

static uint32_t totalFrames = 0;
static uint32_t extFrames = 0;
static uint32_t framesSinceStats = 0;
static uint32_t lastStatsMs = 0;
static uint32_t lastFrameMs = 0;
static bool silenceWarned = false;

// HTTP requests block for up to a few hundred ms, so they run in their own task
// and the CAN loop only queues the door index.
static QueueHandle_t doorQueue;
static uint32_t lastWifiRetryMs = 0;

static bool timingFor(uint32_t kbps, twai_timing_config_t &t) {
  switch (kbps) {
    case 125:  t = TWAI_TIMING_CONFIG_125KBITS(); return true;
    case 250:  t = TWAI_TIMING_CONFIG_250KBITS(); return true;
    case 500:  t = TWAI_TIMING_CONFIG_500KBITS(); return true;
    case 1000: t = TWAI_TIMING_CONFIG_1MBITS();   return true;
    default:   return false;
  }
}

static bool startCan(uint32_t kbps) {
  twai_timing_config_t timing;
  if (!timingFor(kbps, timing)) {
    Serial.printf("! unsupported bitrate %u kbps (use 125/250/500/1000)\n", kbps);
    return false;
  }
  twai_general_config_t general =
      TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_LISTEN_ONLY);
  general.rx_queue_len = 512;
  twai_filter_config_t accept = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&general, &timing, &accept) != ESP_OK || twai_start() != ESP_OK) {
    Serial.println("! TWAI driver start failed");
    return false;
  }
  bitrateKbps = kbps;
  Serial.printf("# CAN listen-only @ %u kbps\n", kbps);
  return true;
}

static void stopCan() {
  twai_stop();
  twai_driver_uninstall();
}

static const char *stateName(twai_state_t s) {
  switch (s) {
    case TWAI_STATE_STOPPED:    return "stopped";
    case TWAI_STATE_RUNNING:    return "running";
    case TWAI_STATE_BUS_OFF:    return "bus-off";
    case TWAI_STATE_RECOVERING: return "recovering";
    default:                    return "?";
  }
}

static void triggerDoor(uint8_t door) {
  Serial.printf("# %s door: trigger\n", DOORS[door].name);
  if (xQueueSend(doorQueue, &door, 0) != pdTRUE) Serial.println("! door queue full");
}

static void doorTask(void *) {
  uint8_t door;
  for (;;) {
    if (xQueueReceive(doorQueue, &door, portMAX_DELAY) != pdTRUE) continue;
    const Door &d = DOORS[door];
    char url[96];
    snprintf(url, sizeof(url), "http://%s/rpc/Switch.Set?id=%d&on=true", d.shellyHost,
             SHELLY_IMPULSE_SWITCH);

    uint32_t start = millis();
    int code = 0, tries = 0;
    while (code != 200 && millis() - start < DOOR_RETRY_WINDOW_MS) {
      if (WiFi.status() != WL_CONNECTED) {
        code = -100;  // no Wi-Fi
        delay(100);
        continue;
      }
      tries++;
      HTTPClient http;
      http.setConnectTimeout(HTTP_TIMEOUT_MS);
      http.setTimeout(HTTP_TIMEOUT_MS);
      http.begin(url);
      code = http.GET();
      http.end();
    }
    Serial.printf("%c %s door: HTTP %d after %u ms, %d tries, rssi %d\n", code == 200 ? '#' : '!',
                  d.name, code, millis() - start, tries, WiFi.RSSI());
  }
}

// Fires once per press, on the released -> pressed edge of each tilt field.
static void checkSteeringWheel(const twai_message_t &m) {
  if (m.extd || m.identifier != SWC_ID || m.data_length_code < 2 || m.data[0] != SWC_MUX) return;
  static bool haveLast = false;
  static uint8_t last;
  for (uint8_t door = 0; door < DOOR_COUNT; door++) {
    uint8_t now = (m.data[1] >> (2 * door)) & 0b11;
    uint8_t before = (last >> (2 * door)) & 0b11;
    if (haveLast && now == TILT_PRESSED && before != TILT_PRESSED) triggerDoor(door);
  }
  last = m.data[1];
  haveLast = true;
}

static void printStats() {
  uint32_t now = millis();
  float secs = (now - lastStatsMs) / 1000.0f;
  uint32_t ids = 0;
  for (auto &s : slots) ids += s.seen;

  twai_status_info_t st{};
  twai_get_status_info(&st);
  Serial.printf("# %.0f fr/s | total %u | std IDs %u | ext %u | %s | rx_err %u bus_err %u missed %u overrun %u | %u kbps | wifi %s rssi %d%s\n",
                secs > 0 ? framesSinceStats / secs : 0.0f, totalFrames, ids, extFrames,
                stateName(st.state), st.rx_error_counter, st.bus_error_count,
                st.rx_missed_count, st.rx_overrun_count, bitrateKbps,
                WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str() : "down", WiFi.RSSI(),
                learning ? " | learning" : "");
  framesSinceStats = 0;
  lastStatsMs = now;
}

static void printHelp() {
  Serial.println(
      "# commands:\n"
      "#   s            stats every 2 s (default)\n"
      "#   d            dump every frame, candump log format\n"
      "#   l [sec]      learn background noise (default 10 s), then show changes\n"
      "#   c            show only frames whose non-noise bits changed, and new IDs\n"
      "#   r            forget learned noise and seen IDs\n"
      "#   i            list all seen IDs with last data and noise mask\n"
      "#   f [id ...]   only show these hex IDs (no args: clear filter)\n"
      "#   b <kbps>     change bitrate (125/250/500/1000)\n"
      "#   t <l|r>      trigger the left/right garage door (moves the door!)\n"
      "#   h            this help");
}

static void printDumpLine(const twai_message_t &m, int64_t tUs) {
  char line[64];
  int n = snprintf(line, sizeof(line), "(%lld.%06lld) can0 ", tUs / 1000000, tUs % 1000000);
  n += snprintf(line + n, sizeof(line) - n, m.extd ? "%08X#" : "%03X#", m.identifier);
  for (int i = 0; i < m.data_length_code && i < 8; i++)
    n += snprintf(line + n, sizeof(line) - n, "%02X", m.data[i]);
  line[n++] = '\n';
  Serial.write(line, n);
}

static void printChange(const twai_message_t &m, const IdSlot &s, bool isNew, int64_t tUs) {
  Serial.printf("%10.3f  %03X [%u] ", tUs / 1e6, m.identifier, m.data_length_code);
  for (int i = 0; i < 8; i++) {
    if (i < m.data_length_code) {
      bool changed = !isNew && ((m.data[i] ^ s.data[i]) & ~s.noise[i]);
      Serial.printf("%02X%c", m.data[i], changed ? '*' : ' ');
    } else {
      Serial.print("   ");
    }
  }
  if (isNew) {
    Serial.print(" NEW");
  } else {
    for (int i = 0; i < m.data_length_code; i++) {
      uint8_t bits = (m.data[i] ^ s.data[i]) & ~s.noise[i];
      if (bits) Serial.printf(" b%d:%02X->%02X", i, s.data[i], m.data[i]);
    }
  }
  Serial.println();
}

static void handleFrame(const twai_message_t &m) {
  int64_t tUs = esp_timer_get_time();
  totalFrames++;
  framesSinceStats++;
  lastFrameMs = millis();

  if (m.rtr) return;
  if (m.extd) extFrames++;
  checkSteeringWheel(m);

  bool tracked = !m.extd && m.identifier < STD_ID_COUNT;
  if (filterActive && !(tracked && filter[m.identifier])) return;

  if (mode == Mode::Dump) printDumpLine(m, tUs);
  if (!tracked) return;

  IdSlot &s = slots[m.identifier];
  uint8_t len = min<uint8_t>(m.data_length_code, 8);
  bool isNew = !s.seen;
  bool changed = isNew || len != s.dlc;
  for (int i = 0; i < len; i++) {
    uint8_t diff = m.data[i] ^ s.data[i];
    if (learning && !isNew) s.noise[i] |= diff;
    if (diff & ~s.noise[i]) changed = true;
  }

  if (mode == Mode::Changes && !learning && changed) printChange(m, s, isNew, tUs);

  memcpy(s.data, m.data, len);
  s.dlc = len;
  s.seen = true;
  s.count++;
}

static void listIds() {
  for (size_t id = 0; id < STD_ID_COUNT; id++) {
    const IdSlot &s = slots[id];
    if (!s.seen || (filterActive && !filter[id])) continue;
    Serial.printf("%03X [%u] cnt %7u  data", id, s.dlc, s.count);
    for (int i = 0; i < s.dlc; i++) Serial.printf(" %02X", s.data[i]);
    Serial.print("  noise");
    for (int i = 0; i < s.dlc; i++) Serial.printf(" %02X", s.noise[i]);
    Serial.println();
  }
}

static void startLearning(uint32_t secs) {
  learning = true;
  learnUntilMs = millis() + secs * 1000;
  mode = Mode::Changes;
  Serial.printf("# learning noise for %u s - don't touch anything\n", secs);
}

static void finishLearning() {
  learning = false;
  uint32_t ids = 0, bits = 0;
  for (auto &s : slots) {
    if (!s.seen) continue;
    ids++;
    for (uint8_t b : s.noise) bits += __builtin_popcount(b);
  }
  Serial.printf("# learned: %u IDs, %u noisy bits masked. Press the button now.\n", ids, bits);
}

static void handleCommand(char *line) {
  char *cmd = strtok(line, " \t");
  if (!cmd) return;
  char *arg = strtok(nullptr, " \t");

  switch (cmd[0]) {
    case 's': mode = Mode::Stats; printStats(); break;
    case 'd': mode = Mode::Dump; break;
    case 'c': mode = Mode::Changes; Serial.println("# showing changes"); break;
    case 'l': startLearning(arg ? strtoul(arg, nullptr, 10) : DEFAULT_LEARN_S); break;
    case 'r':
      memset(slots, 0, sizeof(slots));
      Serial.println("# noise and seen IDs reset");
      break;
    case 'i': listIds(); break;
    case 'f':
      memset(filter, 0, sizeof(filter));
      filterActive = false;
      for (; arg; arg = strtok(nullptr, " \t")) {
        uint32_t id = strtoul(arg, nullptr, 16);
        if (id < STD_ID_COUNT) filter[id] = filterActive = true;
      }
      Serial.println(filterActive ? "# filter set" : "# filter cleared");
      break;
    case 'b':
      if (arg) {
        uint32_t kbps = strtoul(arg, nullptr, 10);
        twai_timing_config_t unused;
        if (timingFor(kbps, unused)) {
          stopCan();
          startCan(kbps);
        } else {
          Serial.printf("! unsupported bitrate %u kbps (use 125/250/500/1000)\n", kbps);
        }
      }
      break;
    case 't':
      if (arg && (arg[0] == 'l' || arg[0] == 'r')) triggerDoor(arg[0] == 'l' ? 0 : 1);
      else Serial.println("! usage: t l | t r");
      break;
    case 'h': printHelp(); break;
    default: Serial.printf("! unknown command '%s' (h for help)\n", cmd);
  }
}

static void pollSerial() {
  static char buf[96];
  static size_t len = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r' || c == '\n') {
      buf[len] = '\0';
      if (len) handleCommand(buf);
      len = 0;
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(1500);  // give the host a moment to open the USB serial port
  Serial.println("\n# Tesla CAN sniffer (LilyGO T-2CAN, TWAI listen-only)");
  printHelp();
  startCan(DEFAULT_KBPS);

  doorQueue = xQueueCreate(4, sizeof(uint8_t));
  xTaskCreate(doorTask, "door", 8192, nullptr, 1, nullptr);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // modem sleep delays replies by up to ~200 ms
  WiFi.setAutoReconnect(true);
  WiFi.onEvent([](arduino_event_id_t, arduino_event_info_t info) {
    Serial.printf("! wifi disconnected, reason %u\n", info.wifi_sta_disconnected.reason);
  }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  lastWifiRetryMs = millis();

  lastStatsMs = lastFrameMs = millis();
}

void loop() {
  twai_message_t msg;
  while (twai_receive(&msg, pdMS_TO_TICKS(1)) == ESP_OK) handleFrame(msg);

  pollSerial();

  uint32_t now = millis();
  if (learning && (int32_t)(now - learnUntilMs) >= 0) finishLearning();
  if (mode == Mode::Stats && now - lastStatsMs >= STATS_INTERVAL_MS) printStats();

  // Auto-reconnect only covers a lost connection; this also covers arriving home
  // after the network was out of range since boot.
  if (WiFi.status() != WL_CONNECTED && now - lastWifiRetryMs >= WIFI_RETRY_MS) {
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    lastWifiRetryMs = now;
  }

  if (now - lastFrameMs >= SILENCE_WARN_MS) {
    if (!silenceWarned) {
      Serial.println("# no CAN traffic for 5 s (car asleep, wiring, or wrong bitrate?)");
      silenceWarned = true;
    }
  } else {
    silenceWarned = false;
  }
}
