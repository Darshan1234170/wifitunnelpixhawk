// ===========================================================================
// hexa4g_bridge.ino -- HEXA4G main sketch (builder B1)
//
// Transparent MAVLink bridge:
//   Pixhawk TELEM2 (Serial1, 115200) <-> ESP32 <-> SIM7600G-H (Serial2, AT
//   transparent TCP) <-> relay server.
//
// Targets BOTH ESP32-S3 (N16R8) and classic ESP32 -- board selection and all
// pin/tuning macros come from config.h (owner B3). Modem AT state machine is
// in sim7600.h/.cpp (owner B2); this sketch only consumes its public API.
//
// Design: single fast non-blocking loop(), no FreeRTOS tasks. modem.service()
// is called every iteration and is guaranteed by contract to return in <2 ms
// while connected (it may block up to ~100 ms during connect phases, which is
// acceptable because there is no telemetry flowing then anyway -- the FC ring
// buffer keeps absorbing bytes between service() calls regardless).
//
// ASCII ONLY in this file.
// ===========================================================================

#include <stdarg.h>
#include <string.h>

#include <Preferences.h>
#include "esp_task_wdt.h"

#include "config.h"
#include "sim7600.h"

// ---------------------------------------------------------------------------
// Globals
// ---------------------------------------------------------------------------

static Sim7600     modem;
static ModemConfig cfg;          // runtime config (Preferences-backed)
static Preferences prefs;

// FC -> modem byte ring buffer. Sized by config.h. Static allocation keeps it
// out of the heap (no fragmentation) -- 8 KB in BSS is fine on both targets.
static uint8_t fcRing[FC_RING_SIZE];
static size_t  ringHead  = 0;    // next write index
static size_t  ringTail  = 0;    // next read index
static size_t  ringCount = 0;    // bytes currently buffered

// Scratch buffers for chunked moves. Static (not stack) on purpose: 1460 B on
// the loop task stack every iteration is avoidable cost.
static uint8_t upChunk[MAX_WRITE_CHUNK];   // ring -> modem
static uint8_t downChunk[1024];            // modem -> FC

// Statistics
static uint32_t statBytesUp    = 0;  // FC -> modem (uplink to relay)
static uint32_t statBytesDown  = 0;  // modem -> FC (downlink from relay)
static uint32_t statDropEvents = 0;  // ring overflow events
static uint32_t statDropBytes  = 0;  // bytes discarded by overflow policy

// Timers
static uint32_t lastFlushMs = 0;     // uplink pacing
static uint32_t lastStatsMs = 0;     // 10 s periodic stats line
static uint32_t bootMs      = 0;

// State-change tracking for logging / LED
static ModemState lastLoggedState = M_POWERUP;
static bool       lastConnected   = false;

// CLI line buffer (USB serial)
static char   cliBuf[128];
static size_t cliLen = 0;

// ---------------------------------------------------------------------------
// Logging helper -- every console line gets a millis() timestamp so the USB
// log can be correlated with relay-side logs.
// ---------------------------------------------------------------------------
static void logLine(const char* msg) {
  Serial.printf("[%10lu] %s\r\n", (unsigned long)millis(), msg);
}

static void logf(const char* fmt, ...) {
  char buf[192];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  logLine(buf);
}

// ---------------------------------------------------------------------------
// Persistent config (Preferences namespace "hexa4g")
// ---------------------------------------------------------------------------

static void configDefaults() {
  cfg.apn   = DEFAULT_APN;
  cfg.host  = DEFAULT_SERVER_HOST;
  cfg.port  = DEFAULT_SERVER_PORT;
  cfg.token = DEFAULT_TOKEN;
}

static void configLoad() {
  configDefaults();
  // Read-only open; if the namespace does not exist yet this simply leaves
  // the compiled-in defaults in place.
  if (prefs.begin("hexa4g", true)) {
    cfg.host  = prefs.getString("host",  cfg.host);
    cfg.port  = (uint16_t)prefs.getUShort("port", cfg.port);
    cfg.apn   = prefs.getString("apn",   cfg.apn);
    cfg.token = prefs.getString("token", cfg.token);
    prefs.end();
  }
}

static void configSave() {
  if (!prefs.begin("hexa4g", false)) {
    logLine("ERROR: Preferences open failed, not saved");
    return;
  }
  prefs.putString("host",  cfg.host);
  prefs.putUShort("port",  cfg.port);
  prefs.putString("apn",   cfg.apn);
  prefs.putString("token", cfg.token);
  prefs.end();
  logLine("config saved to flash (namespace hexa4g)");
}

static void configClearStored() {
  if (prefs.begin("hexa4g", false)) {
    prefs.clear();
    prefs.end();
  }
}

// ---------------------------------------------------------------------------
// FC ring buffer
// Overflow policy per spec: drop the OLDEST 25% of the ring so the freshest
// telemetry survives a long modem outage and reconnects show current state.
// ---------------------------------------------------------------------------

static void ringDropOldest() {
  size_t dropN = FC_RING_SIZE / 4;
  if (dropN > ringCount) dropN = ringCount;
  ringTail   = (ringTail + dropN) % FC_RING_SIZE;
  ringCount -= dropN;
  statDropEvents++;
  statDropBytes += dropN;
}

static void ringPush(const uint8_t* data, size_t n) {
  for (size_t i = 0; i < n; i++) {
    if (ringCount >= FC_RING_SIZE) {
      ringDropOldest();
    }
    fcRing[ringHead] = data[i];
    ringHead = (ringHead + 1) % FC_RING_SIZE;
    ringCount++;
  }
}

// Copy up to maxn buffered bytes into dst WITHOUT consuming them. Returns the
// number copied. Consumption is separate (ringConsume) because writeData may
// accept fewer bytes than offered -- we only consume what the modem took.
static size_t ringPeek(uint8_t* dst, size_t maxn) {
  size_t n = (ringCount < maxn) ? ringCount : maxn;
  size_t t = ringTail;
  for (size_t i = 0; i < n; i++) {
    dst[i] = fcRing[t];
    t = (t + 1) % FC_RING_SIZE;
  }
  return n;
}

static void ringConsume(size_t n) {
  if (n > ringCount) n = ringCount;
  ringTail   = (ringTail + n) % FC_RING_SIZE;
  ringCount -= n;
}

// ---------------------------------------------------------------------------
// Status LED
// RGB path (S3 devkit WS2812 on RGB_BUILTIN): color per modem phase.
// Plain LED fallback: solid=connected, fast 5 Hz=connecting, slow 1 Hz=error.
// ---------------------------------------------------------------------------

static void ledUpdate() {
  ModemState st = modem.state();

#ifdef RGB_BUILTIN
  // Modest brightness so the LED is readable, not blinding, on the bench.
  switch (st) {
    case M_POWERUP:
    case M_WAIT_BOOT:
    case M_CHECK_SIM:
    case M_HARD_RESET:
      rgbLedWrite(RGB_BUILTIN, 48, 0, 0);    // red: modem init / no SIM
      break;
    case M_WAIT_NET:
    case M_PDP_CONFIG:
      rgbLedWrite(RGB_BUILTIN, 48, 32, 0);   // yellow: registering
      break;
    case M_NETOPEN:
    case M_CONNECTING:
      rgbLedWrite(RGB_BUILTIN, 0, 0, 48);    // blue: connecting
      break;
    case M_CONNECTED:
      rgbLedWrite(RGB_BUILTIN, 0, 48, 0);    // green: connected
      break;
    case M_BACKOFF:
    default:
      rgbLedWrite(RGB_BUILTIN, 40, 0, 40);   // purple: backoff
      break;
  }
#else
  if (PIN_STATUS_LED < 0) return;
  uint32_t now = millis();
  bool on;
  if (st == M_CONNECTED) {
    on = true;                               // solid
  } else if (st == M_WAIT_NET || st == M_PDP_CONFIG ||
             st == M_NETOPEN  || st == M_CONNECTING) {
    on = ((now / 100) % 2) == 0;             // fast 5 Hz: connecting
  } else {
    on = ((now / 500) % 2) == 0;             // slow 1 Hz: error / backoff
  }
  digitalWrite(PIN_STATUS_LED, on ? HIGH : LOW);
#endif
}

// ---------------------------------------------------------------------------
// Config CLI on USB serial. Line-based, space-separated. Commands:
//   show | status | set host <h> | set port <n> | set apn <a> | set token <t>
//   save | defaults | reboot
// ---------------------------------------------------------------------------

static void cliShow() {
  Serial.println("---- config ----");
  Serial.printf("  host  : %s\r\n", cfg.host.c_str());
  Serial.printf("  port  : %u\r\n", (unsigned)cfg.port);
  Serial.printf("  apn   : %s\r\n", cfg.apn.c_str());
  Serial.printf("  token : %s\r\n", cfg.token.c_str());
  Serial.println("  (changes take effect after 'save' + 'reboot')");
}

static void cliStatus() {
  uint32_t up = (millis() - bootMs) / 1000;
  Serial.println("---- status ----");
  Serial.printf("  state     : %s%s\r\n", modem.stateName(),
                modem.connected() ? " (link up)" : "");
  Serial.printf("  rssi      : %d (AT+CSQ raw 0-31, -1 unknown)\r\n", modem.rssi());
  Serial.printf("  uptime    : %lu s\r\n", (unsigned long)up);
  Serial.printf("  bytes up  : %lu (FC -> relay)\r\n", (unsigned long)statBytesUp);
  Serial.printf("  bytes down: %lu (relay -> FC)\r\n", (unsigned long)statBytesDown);
  Serial.printf("  ring      : %u/%u buffered, drops %lu events / %lu bytes\r\n",
                (unsigned)ringCount, (unsigned)FC_RING_SIZE,
                (unsigned long)statDropEvents, (unsigned long)statDropBytes);
  Serial.printf("  reconnects: %lu\r\n", (unsigned long)modem.reconnectCount());
}

static void cliHelp() {
  Serial.println("commands: show | status | set host <h> | set port <n> |");
  Serial.println("          set apn <a> | set token <t> | save | defaults | reboot");
}

static void cliHandleLine(char* line) {
  // Trim leading spaces and trailing CR/whitespace.
  while (*line == ' ') line++;
  size_t len = strlen(line);
  while (len > 0 && (line[len - 1] == '\r' || line[len - 1] == ' ')) {
    line[--len] = '\0';
  }
  if (len == 0) return;

  if (strcmp(line, "show") == 0) {
    cliShow();
  } else if (strcmp(line, "status") == 0) {
    cliStatus();
  } else if (strcmp(line, "save") == 0) {
    configSave();
  } else if (strcmp(line, "defaults") == 0) {
    configClearStored();
    configDefaults();
    logLine("config reset to compiled defaults (stored copy cleared); 'reboot' to apply");
  } else if (strcmp(line, "reboot") == 0) {
    logLine("rebooting...");
    Serial.flush();
    delay(100);
    ESP.restart();
  } else if (strncmp(line, "set ", 4) == 0) {
    char* rest = line + 4;
    while (*rest == ' ') rest++;
    if (strncmp(rest, "host ", 5) == 0 && strlen(rest + 5) > 0) {
      cfg.host = String(rest + 5);
      logf("host = %s ('save' + 'reboot' to apply)", cfg.host.c_str());
    } else if (strncmp(rest, "port ", 5) == 0) {
      long p = atol(rest + 5);
      if (p >= 1 && p <= 65535) {
        cfg.port = (uint16_t)p;
        logf("port = %u ('save' + 'reboot' to apply)", (unsigned)cfg.port);
      } else {
        logLine("ERROR: port must be 1..65535");
      }
    } else if (strncmp(rest, "apn ", 4) == 0 && strlen(rest + 4) > 0) {
      cfg.apn = String(rest + 4);
      logf("apn = %s ('save' + 'reboot' to apply)", cfg.apn.c_str());
    } else if (strncmp(rest, "token ", 6) == 0 && strlen(rest + 6) > 0) {
      cfg.token = String(rest + 6);
      logLine("token updated ('save' + 'reboot' to apply)");
    } else {
      cliHelp();
    }
  } else {
    cliHelp();
  }
}

static void cliService() {
  while (Serial.available() > 0) {
    int c = Serial.read();
    if (c < 0) break;
    if (c == '\n') {
      cliBuf[cliLen] = '\0';
      cliHandleLine(cliBuf);
      cliLen = 0;
    } else if (c == '\b' || c == 0x7F) {           // backspace friendliness
      if (cliLen > 0) cliLen--;
    } else if (cliLen < sizeof(cliBuf) - 1) {
      cliBuf[cliLen++] = (char)c;
    }
    // Overlong lines silently truncate; the '\n' still terminates them.
  }
}

// ---------------------------------------------------------------------------
// Bridge data movers
// ---------------------------------------------------------------------------

// FC -> ring. Runs unconditionally: while the modem is down the ring keeps
// filling and the drop-oldest policy retains the freshest telemetry, so the
// first bytes after a reconnect are current vehicle state, not stale history.
static void pumpFcToRing() {
  int avail = Serial1.available();
  while (avail > 0) {
    uint8_t tmp[256];
    size_t n = (size_t)avail;
    if (n > sizeof(tmp)) n = sizeof(tmp);
    size_t got = Serial1.read(tmp, n);
    if (got == 0) break;
    ringPush(tmp, got);
    avail -= (int)got;
  }
}

// Ring -> modem, paced. Flush when FLUSH_INTERVAL_MS elapsed with anything
// pending, or immediately once FLUSH_THRESHOLD bytes accumulate. Chunks are
// capped at MAX_WRITE_CHUNK (one TCP MSS) to work around undocumented modem
// coalescing behavior; a few chunks per loop keeps loop latency bounded.
static void pumpRingToModem() {
  if (!modem.connected() || ringCount == 0) return;

  uint32_t now = millis();
  bool timeDue      = (now - lastFlushMs) >= FLUSH_INTERVAL_MS;
  bool thresholdDue = ringCount >= FLUSH_THRESHOLD;
  if (!timeDue && !thresholdDue) return;

  for (int i = 0; i < 4 && ringCount > 0; i++) {
    size_t n = ringPeek(upChunk, MAX_WRITE_CHUNK);
    size_t written = modem.writeData(upChunk, n);
    ringConsume(written);
    statBytesUp += written;
    if (written < n) break;   // modem path saturated -- retry next loop
  }
  lastFlushMs = now;
}

// Modem -> FC, guarded by the FC UART TX buffer so a stalled/unwired FC line
// can never block the loop. Bytes we cannot take now stay queued inside the
// driver/UART buffer and are drained next iteration.
static void pumpModemToFc() {
  if (!modem.connected()) return;

  for (int i = 0; i < 4; i++) {
    int room = Serial1.availableForWrite();
    if (room <= 0) break;
    size_t want = (size_t)room;
    if (want > sizeof(downChunk)) want = sizeof(downChunk);
    size_t got = modem.readData(downChunk, want);
    if (got == 0) break;
    Serial1.write(downChunk, got);
    statBytesDown += got;
  }
}

// ---------------------------------------------------------------------------
// Periodic logging
// ---------------------------------------------------------------------------

static void serviceLogging() {
  // Modem state transitions
  ModemState st = modem.state();
  if (st != lastLoggedState) {
    logf("modem state: %s", modem.stateName());
    lastLoggedState = st;
  }

  // Link up/down edges
  bool conn = modem.connected();
  if (conn != lastConnected) {
    if (conn) {
      logf("LINK UP: %s:%u (reconnects=%lu)", cfg.host.c_str(),
           (unsigned)cfg.port, (unsigned long)modem.reconnectCount());
    } else {
      logLine("LINK DOWN");
    }
    lastConnected = conn;
  }

  // 10 s stats line
  uint32_t now = millis();
  if (now - lastStatsMs >= 10000) {
    lastStatsMs = now;
    logf("stats: state=%s rssi=%d up=%lu down=%lu ring=%u drops=%lu reconn=%lu",
         modem.stateName(), modem.rssi(),
         (unsigned long)statBytesUp, (unsigned long)statBytesDown,
         (unsigned)ringCount, (unsigned long)statDropBytes,
         (unsigned long)modem.reconnectCount());
  }
}

// ---------------------------------------------------------------------------
// setup / loop
// ---------------------------------------------------------------------------

void setup() {
  bootMs = millis();

  // --- USB console ---
  Serial.begin(115200);
  // Do not block waiting for a host: in flight there is no USB attached.
  delay(50);

  Serial.println();
  Serial.println("===========================================");
  Serial.println(" HEXA4G bridge  (Pixhawk <-> SIM7600 <-> 4G)");
#if defined(CONFIG_IDF_TARGET_ESP32S3)
  Serial.println(" board: ESP32-S3");
#else
  Serial.println(" board: ESP32 (classic)");
#endif
  Serial.println(" type 'show' / 'status' for CLI");
  Serial.println("===========================================");

  // --- persistent config ---
  configLoad();
  cliShow();

  // --- status LED ---
#ifndef RGB_BUILTIN
  if (PIN_STATUS_LED >= 0) {
    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, LOW);
  }
#endif

  // --- FC UART (Serial1) ---
  // setRxBufferSize MUST precede begin() or it is ignored by the driver.
  Serial1.setRxBufferSize(UART_RX_BUF);
  Serial1.begin(FC_BAUD, SERIAL_8N1, PIN_FC_RX, PIN_FC_TX);

  // --- modem UART (Serial2) ---
  Serial2.setRxBufferSize(UART_RX_BUF);
  Serial2.begin(MODEM_BAUD, SERIAL_8N1, PIN_MODEM_RX, PIN_MODEM_TX);

  // --- modem driver ---
  modem.begin(&Serial2, cfg, PIN_MODEM_DTR, PIN_MODEM_PWRKEY);
  logf("modem driver started, target %s:%u apn=%s",
       cfg.host.c_str(), (unsigned)cfg.port, cfg.apn.c_str());

  // --- task watchdog (esp_task_wdt v3 API) ---
  // The Arduino core may have already initialized the TWDT; in that case
  // esp_task_wdt_init returns ESP_ERR_INVALID_STATE and we reconfigure
  // instead. trigger_panic=true so a wedged loop reboots the bridge -- in the
  // air a reboot + auto-reconnect beats a silent hang.
  esp_task_wdt_config_t wdtCfg;
  memset(&wdtCfg, 0, sizeof(wdtCfg));
  wdtCfg.timeout_ms    = (uint32_t)WDT_TIMEOUT_S * 1000U;
  wdtCfg.idle_core_mask = 0;    // do not watch idle tasks, only ours
  wdtCfg.trigger_panic = true;
  esp_err_t werr = esp_task_wdt_init(&wdtCfg);
  if (werr == ESP_ERR_INVALID_STATE) {
    werr = esp_task_wdt_reconfigure(&wdtCfg);
  }
  if (werr == ESP_OK) {
    esp_task_wdt_add(NULL);     // watch the current (loop) task
    logf("watchdog armed: %d s", (int)WDT_TIMEOUT_S);
  } else {
    logf("WARNING: watchdog init failed (err %d)", (int)werr);
  }

  lastFlushMs = millis();
  lastStatsMs = millis();
  lastLoggedState = modem.state();
  lastConnected   = modem.connected();
}

void loop() {
  esp_task_wdt_reset();

  // 1. Drive the modem AT/connection state machine.
  modem.service();

  // 2. Always absorb FC telemetry into the ring (even while disconnected).
  pumpFcToRing();

  // 3. Uplink: paced ring flush toward the relay.
  pumpRingToModem();

  // 4. Downlink: relay/GCS bytes back to the FC.
  pumpModemToFc();

  // 5. Operator console.
  cliService();

  // 6. Housekeeping.
  ledUpdate();
  serviceLogging();
}
