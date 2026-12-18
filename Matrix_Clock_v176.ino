#include <WiFiManager.h>
#include <time.h>
#include <Wire.h>
#include <RTClib.h>
#include <MD_Parola.h>
#include <MD_MAX72xx.h>
#include "DHT.h"
#include <WiFiUdp.h>
#include <LittleFS.h>
#include <ESP8266WebServer.h>
#include <ESP8266mDNS.h>
#include <Updater.h>
#include <FS.h>
#include <flash_hal.h>
#include <StreamString.h>
#include <osapi.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <pgmspace.h>  // PROGMEM stores the complete IANA timezone catalog in flash


#define FIRMWARE_VERSION "1.76"
#define MATRIXCLOCK_TZDB_RELEASE "2026f"

// Timezone data policy: current/future POSIX rules are stored in PROGMEM.
// The full geographic location catalog (418 IANA zone.tab identifiers, plus
// Etc/UTC) is searchable without placing hundreds of options in the HTML page.
// Historical TZif transitions and backward-link aliases are intentionally omitted.

// Matrix
#define HARDWARE_TYPE MD_MAX72XX::PAROLA_HW
#define MAX_DEVICES 4
#define CS_PIN 15

const int I2C_SDA = 5;
const int I2C_SCL = 4;

// DS3231
#define DS3231_ADDRESS 0x68

const uint8_t NTP_SERVER_PORT = 123;
uint32_t configNtpSyncMinutes = 1;  // Default NTP sync interval
bool ntpSetupComplete = false;

const uint16_t WEBSERVER_PORT = 8080;

// Web-interface security. Set WEB_AUTH_ENABLED to 0 to disable password prompts.
// CSRF protection remains enabled in either mode. When enabled, replace the
// placeholder password before flashing; the firmware fails closed until changed.
#define WEB_AUTH_ENABLED 1
#define WEB_AUTH_USERNAME "admin"
#define WEB_AUTH_PASSWORD "CHANGE_ME_TO_A_UNIQUE_PASSWORD"

// WiFiManager setup access point password is generated once per device and
// persisted in LittleFS. The 32-character alphabet excludes I, O, 0, and 1.
const char* WIFI_PORTAL_PASSWORD_FILE = "/wifi_ap_password.txt";
const char* WIFI_PORTAL_PASSWORD_TEMP_FILE = "/wifi_ap_password.tmp";
const char WIFI_PORTAL_PASSWORD_CHARSET[] = "ABCDEFGHJKLMNPQRSTUVWXYZ23456789";
String wifiPortalPassword;
String wifiPortalSsid;

unsigned long NTP_SYNC_INTERVAL = 60000UL;

// Timing Constants
const unsigned long HEAP_CHECK_INTERVAL = 10000UL;      // Every 10 seconds
const unsigned long WIFI_RECONNECT_INTERVAL = 30000UL;  // Every 30 seconds
const unsigned long WIFI_PORTAL_TIMEOUT = 300000UL;     // Timeout before activating the AP portal after losing Wi-Fi
const unsigned long NTP_REQUEST_TIMEOUT = 2500UL;       // Calibration13 timeout; per server
// RTC
const unsigned long RTC_PROBE_INTERVAL = 30000UL;   // recovery attempts
const unsigned long RTC_READ_INTERVAL = 500UL;      // test for 1000 and decide
const unsigned long RTC_HEALTH_INTERVAL = 30000UL;  
// Sensors/Serial
const unsigned long SERIAL_TIME_INTERVAL = 1000UL;
const unsigned long DHT_READ_INTERVAL = 2000UL;
// NTP/RTC measurements
const unsigned long NTP_MEASUREMENT_INTERVAL = 60000UL;
// Mark cumulative RTC oscillator measurement stale after 3 hours without an accepted phase pair.
const unsigned long CUMULATIVE_RTC_STALE_TIMEOUT_MS = 10800000UL;
const unsigned long DS3231_MEASUREMENT_INTERVAL = 60000UL;
const unsigned long STATS_SAVE_INTERVAL = 21600000UL;  // Every 6 hours
// DHT statistics
const unsigned long DHT_ROLLING_INTERVAL = 900000UL;          // 15 minutes. Not recommended to set to something else (15*96=1440 mins)
const unsigned long DHT_ROLLING_SAVE_INTERVAL = 21600000UL;   // Every 6 hours, save the current 96-sample rolling history to LittleFS
const unsigned long DHT_LIFETIME_CHECK_INTERVAL = 3600000UL;  // 1 hour check for information flag, 0 = no save, 1 = save
const unsigned long STATISTICS_INTERVAL = 63000UL;
// Matrix Display Mode Durations
const unsigned long TIME_DURATION = 12000UL;
const unsigned long DAY_DURATION = 3000UL;
const unsigned long DATE_DURATION = 3000UL;
const unsigned long TEMP_DURATION = 3000UL;
const unsigned long HUM_DURATION = 3000UL;

uint8_t configRtcCorrectionThresholdSeconds = 2;  // RTC/NTP correction threshold, seconds (0..10; 0 = every NTP sync)
#define DHT_ROLLING_SAMPLES 96  // Spaces in RAM for ring buffer that reads 24-hour temp/hum extremes

const uint32_t DHT_ROLLING_MAGIC = 0x44544848UL;
#define DHT_ROLLING_VERSION 1

const char* DHT_ROLLING_FILE = "/dht_rolling.dat";
const char* DHT_ROLLING_TEMP_FILE = "/dht_rolling.tmp";

const char* DHT_LIFETIME_FILE = "/dht_lifetime.dat";
const char* DHT_LIFETIME_TEMP_FILE = "/dht_lifetime.tmp";
const uint32_t DHT_LIFETIME_MAGIC = 0x44485453UL;  // 0x44485441UL Change to this when fully done 0x44485441UL
const uint16_t DHT_LIFETIME_VERSION = 1;

const char* STATS_FILE = "/stats.dat";
const char* STATS_TEMP_FILE = "/stats.tmp";
const uint32_t STATS_MAGIC = 0x4E545053UL;
const uint16_t STATS_VERSION = 2;

const char* WRITE_STATS_FILE = "/write_stats.dat";
const uint32_t WRITE_STATS_MAGIC = 0x57535453UL;
const uint16_t WRITE_STATS_VERSION = 1;

enum ManualNightState {
  MANUAL_NIGHT_NORMAL,
  MANUAL_NIGHT_DIM,
  MANUAL_NIGHT_DARK
};

struct DhtRollingSample {
  uint32_t timestamp;
  float tempF;
  float humidity;
};

struct PersistentDhtRolling {
  uint32_t magic;
  uint16_t version;
  uint16_t reserved;

  uint8_t index;
  uint8_t count;
  uint16_t padding;

  DhtRollingSample samples[DHT_ROLLING_SAMPLES];
};

struct PersistentDhtLifetime {
  uint32_t magic;
  uint16_t version;
  uint16_t reserved;

  float minHumid;
  float maxHumid;
  float minTempF;
  float maxTempF;

  uint32_t minHumidTime;
  uint32_t maxHumidTime;
  uint32_t minTempFTime;
  uint32_t maxTempFTime;
};

struct PersistentWriteStats {
  uint32_t magic;
  uint16_t version;
  uint16_t reserved;

  uint32_t dhtLifetimeWrites;
  uint32_t StatsWrites;
  uint32_t dhtRollingWrites;
  uint32_t totalWrites;
};

struct PersistentStats {
  uint32_t magic;
  uint16_t version;
  uint16_t reserved;

  uint32_t ntpMeasurementCount;

  uint32_t ntpRttMin;
  uint32_t ntpRttMax;
  double ntpRttAverage;

  double ntpDelayMin;
  double ntpDelayMax;
  double ntpDelayAverage;

  double ntpOffsetMin;
  double ntpOffsetMax;
  double ntpOffsetAverage;
  uint32_t ntpOffsetSamples;

  // Reserved legacy Version 145 RTC drift storage; kept to preserve stats.dat layout.
  double reservedLegacyRtcDriftMin;
  double reservedLegacyRtcDriftMax;
  double reservedLegacyRtcDriftAverage;
  uint32_t reservedLegacyRtcDriftSamples;
};

MD_Parola P = MD_Parola(HARDWARE_TYPE, CS_PIN, MAX_DEVICES);

WiFiManager wifimanager;

ESP8266WebServer server(WEBSERVER_PORT);
bool mdnsStarted = false;
bool mdnsAttempted = false;
bool webServerStarted = false;
unsigned long lastMdnsAttempt = 0;

bool otaUpdateInProgress = false;

// One unpredictable CSRF token is generated at boot and embedded in protected forms.
static char csrfTokenHex[33] = { 0 };
static bool csrfTokenReady = false;

// State for the custom, CSRF-protected firmware/filesystem upload handler.
static bool otaUploadStarted = false;
static bool otaUploadAuthOk = false;
static bool otaUploadCsrfOk = false;
static bool otaUploadSucceeded = false;
static String otaUploadError;

RTC_DS3231 rtc;
bool rtcAvailable = false;
bool rtcDetected = false;

WiFiUDP ntpUdp;
uint8_t ntpPacketBuffer[48];
unsigned long ntpRequestStart = 0;
DateTime ntpReceivedTime;
unsigned long ntpClockStart = 0;

#define DHT11_PIN 2
DHT dht11(DHT11_PIN, DHT11);

// DS3231M 1 Hz SQW capture for the RTC/NTP calibration methods.
#define DS3231_SQW_PIN 12
static const double AGING_PPM_PER_STEP = 0.12;
// Current DS3231M aging-register value, shown with the Method A/B recommendations and used by the manual adjustment control.
int8_t ds3231MAgingOffsetValue = 0;
bool ds3231MAgingOffsetValid = false;
static const uint32_t MIN_REGRESSION_SAMPLES = 3;
static const double MAX_ESP_TIMER_DRIFT_PPM = 100.0;
static const double MIN_ESP_TIMER_SPAN_SECONDS = 1800.0;
static const double ESP_TIMER_STABILITY_TOLERANCE_PPM = 2.0;
static const double ESP_TIMER_STABILITY_CHECK_SECONDS = 600.0;
static const uint32_t RTC_PHASE_OUTLIER_MIN_SAMPLES = 30;
static const double RTC_PHASE_OUTLIER_MIN_SPAN_SECONDS = 600.0;
static const uint32_t MIN_RTC_RECOMMENDATION_SAMPLES = 30;
static const double MIN_RTC_RECOMMENDATION_SPAN_SECONDS = 1800.0;
static const uint32_t MAX_RTC_PHASE_RTT_US = 750000UL;
static const double RTC_PHASE_OUTLIER_FLOOR_SEC = 0.050;
static const double RTC_PHASE_OUTLIER_SIGMA_MULTIPLIER = 6.0;
static const uint32_t SQW_DIAG_MIN_ELAPSED_US = 9900000UL;
static const uint32_t SQW_DIAG_MAX_ELAPSED_US = 10100000UL;
static const uint32_t SQW_RECORDING_TIMEOUT_MS = 30000UL;
static const uint32_t SQW_DIAGNOSTIC_INTERVAL = 10000UL;
static const uint32_t MIN_SQW_CROSSCHECK_WINDOWS = 30;
static const double MAX_SQW_DIAG_PPM = 100.0;

volatile uint32_t sqwEdgeCount = 0;
volatile uint32_t sqwLastEdgeMicros = 0;
volatile uint32_t sqwPeriodEstimateMicros = 1000000UL;
volatile bool sqwHaveEdge = false;
volatile uint32_t sqwDiagStartMicros = 0;
volatile uint32_t sqwDiagIntervals = 0;
volatile bool sqwDiagStarted = false;
volatile uint32_t sqwReadyElapsedMicros = 0;
volatile bool sqwWindowReady = false;

double ntpRequestSqwPhase = NAN;
bool ntpRequestSqwPhaseValid = false;
uint32_t ntpRequestStartedMicros = 0;

uint32_t ntpSamplesAccepted = 0;
double regressionMeanLocal = 0.0;
double regressionMeanNtp = 0.0;
double regressionSxx = 0.0;
double regressionSxy = 0.0;
double firstNtpLocalSeconds = NAN;
double lastNtpLocalSeconds = NAN;
uint32_t lastPairMicros = 0;
double extendedLocalMicros = 0.0;
bool localMicrosInitialized = false;
double espTimerDriftPPM = NAN;
bool espEstimateValid = false;
double espDriftStabilityReferencePPM = NAN;
double espDriftStabilityReferenceLocalSeconds = NAN;
double espDriftLastCheckpointPPM = NAN;
double espDriftLastCheckpointLocalSeconds = NAN;
bool espDriftStable = false;

double sqwIntervalErrorMeanPPM = NAN;
uint32_t sqwIntervalWindowCount = 0;
uint32_t sqwIntervalRejectedWindowCount = 0;
uint32_t sqwIntervalRejectedNonFiniteCount = 0;
uint32_t sqwIntervalRejectedPlausibilityCount = 0;
double sqwIntervalPpmSum = 0.0;
double sqwIntervalMinPPM = INFINITY;
double sqwIntervalMaxPPM = -INFINITY;
double sqwIntervalLatestPPM = NAN;
double sqwIntervalCurrentServerPpmSum = 0.0;
uint32_t sqwIntervalCurrentServerWindowCount = 0;
uint32_t sqwIntervalCurrentServerFirstWindowMs = 0;
bool sqwIntervalCurrentServerHaveFirstWindow = false;
double sqwIntervalSpanStartPpmSum = 0.0;
uint32_t sqwIntervalSpanStartWindowCount = 0;
double sqwIntervalSpanEndPpmSum = 0.0;
uint32_t sqwIntervalSpanEndWindowCount = 0;
bool sqwIntervalSpanStartValid = false;
uint32_t sqwLastAcceptedWindowMs = 0;
bool sqwHasAcceptedWindow = false;

uint32_t rtcPhaseSamplesAccepted = 0;
uint32_t rtcPhaseRejectedHighRtt = 0;
uint32_t rtcPhaseRejectedNoSqw = 0;
uint32_t rtcPhaseRejectedBadTimestamp = 0;
uint32_t rtcPhaseRejectedNonFinite = 0;
uint32_t rtcPhaseRejectedResidual = 0;
double rtcPhaseBaseRaw = NAN;
double rtcPhaseBaseNtp = NAN;
double rtcPhaseFirstRaw = NAN;
double rtcPhaseLastRaw = NAN;
double rtcPhaseMeanX = 0.0;
double rtcPhaseMeanY = 0.0;
double rtcPhaseSxx = 0.0;
double rtcPhaseSxy = 0.0;
double rtcPhaseSyy = 0.0;
double rtcPhaseSlopeNtpPerSqw = NAN;
double rtcDriftVsNtpPPM = NAN;
double rtcPhaseResidualSigmaUs = NAN;
double rtcMaxPriorFitResidualUs = 0.0;
// Version 1.71: diagnostics for Method B residual-gate behavior.
double rtcMaxObservedResidualUs = 0.0;
double rtcMaxRejectedResidualUs = 0.0;
uint32_t rtcMaxRejectedResidualSample = 0;
bool ntpResumeCheckPending = false;

// Version 1.50: lifetime cumulative RTC oscillator drift estimate.
// This state is deliberately separate from the per-NTP-server phase regression,
// so server calibration resets/switches do not erase the accumulated result.
// It is RAM-only and therefore starts a new measurement after a reboot.
bool cumulativeRtcDriftStarted = false;
double cumulativeRtcStartRaw = NAN;
double cumulativeRtcLatestRaw = NAN;
double cumulativeRtcLastIntegratedRaw = NAN;
double cumulativeRtcStartNtpEpoch = NAN;
// Independent ESP uptime anchors: elapsed time must not depend on NTP/SQW samples.
uint32_t cumulativeRtcLastElapsedUpdateMillis = 0;
double cumulativeRtcElapsedSeconds = 0.0;
uint32_t cumulativeRtcLastAcceptedMillis = 0;
bool cumulativeRtcHasAcceptedPhase = false;
double cumulativeRtcDriftSeconds = 0.0;
// Total SQW-phase duration for which a valid Method B slope was actually
// integrated. This excludes gaps while Method B reacquires after a register
// write, so averages/projections are not diluted by unmeasured time.
double cumulativeRtcIntegratedElapsedSeconds = 0.0;
double cumulativeRtcLastGoodSlope = NAN;
// After an RTC time-register write or aging-register change, do not reuse a
// possibly discontinuous/pre-change Method B fit. Wait for a fresh regression.
bool cumulativeRtcAwaitingFreshSlope = false;
uint32_t cumulativeRtcIntegratedIntervals = 0;

// Version 1.50 retains exactly three configurable NTP slots and skips blank entries.
const uint8_t NTP_SERVER_COUNT = 3;

enum NtpProviderPolicy : uint8_t {
  NTP_PROVIDER_LOCAL = 0,
  NTP_PROVIDER_NIST,
  NTP_PROVIDER_CLOUDFLARE,
  NTP_PROVIDER_POOL,
  NTP_PROVIDER_UNKNOWN_PUBLIC
};

// Polling policies follow the configured hostname, not the slot number.
// NIST and Cloudflare use conservative 64-second intervals. NIST's published
// refusal threshold is 4 seconds; this firmware stays well below that rate.
// NTP Pool's SNTP terms require at least 30 minutes between requests; retain
// Calibration13's longer 34m08s base plus 0-120 seconds of random jitter.
// Unrecognized public hosts default to at least 30 minutes plus jitter. This
// is a conservative fallback, not a guarantee that every unknown provider's
// own policy is satisfied; verify provider terms before using an unknown host.
static const uint32_t NTP_LOCAL_MIN_INTERVAL_MS = 16000UL;
static const uint32_t NTP_NIST_MIN_INTERVAL_MS = 64000UL;
static const uint32_t NTP_CLOUDFLARE_MIN_INTERVAL_MS = 64000UL;
static const uint32_t NTP_POOL_MIN_INTERVAL_MS = 2048000UL;
static const uint32_t NTP_UNKNOWN_PUBLIC_MIN_INTERVAL_MS = 1800000UL;
static const uint32_t NTP_UNKNOWN_JITTER_MAX_SECONDS = 120UL;
static const uint32_t NTP_FAILOVER_RESCAN_MS = 1000UL;
static const uint32_t NTP_PRIMARY_PROBE_INTERVAL_MS = 16000UL;
static const uint32_t NTP_RATE_BACKOFF_INITIAL_MS = 64000UL;
static const uint32_t NTP_RATE_BACKOFF_MAX_MS = 7200000UL;
static const double SERVER_RESUME_MAX_CONTINUITY_RESIDUAL_SECONDS = 2.0;

uint32_t ntpServerLastRequestMs[NTP_SERVER_COUNT] = {0, 0, 0};
uint32_t ntpServerLastIntervalMs[NTP_SERVER_COUNT] = {0, 0, 0};
bool ntpServerEverRequested[NTP_SERVER_COUNT] = {false, false, false};
uint32_t ntpServerRateBackoffMs[NTP_SERVER_COUNT] = {0, 0, 0};
uint32_t ntpServerRateKodCount[NTP_SERVER_COUNT] = {0, 0, 0};
bool ntpFailoverPending = false;
bool ntpNoEligibleServerReported = false;
bool ntpNoConfiguredServersReported = false;
uint32_t lastFailoverScanMs = 0;
uint32_t lastPrimaryProbeAttemptMs = 0;
bool ntpPrimaryProbePending = false;
uint8_t ntpProbeReturnServerIndex = 0;
bool ntpRequestTransmitTimestampValid = false;
uint32_t ntpTimeoutCount = 0;
uint32_t ntpInvalidResponseCount = 0;
uint32_t ntpServerFailures[NTP_SERVER_COUNT] = {0, 0, 0};
uint32_t ntpServerSwitchCount = 0;

IRAM_ATTR void ds3231SqwISR() {
  uint32_t now = micros();
  uint32_t edgeIncrements = 1;
  if (sqwHaveEdge) {
    uint32_t periodUs = (uint32_t)(now - sqwLastEdgeMicros);
    if (periodUs < 900000UL) return;
    uint32_t estimate = sqwPeriodEstimateMicros;
    if (periodUs <= 1100000UL) {
      sqwPeriodEstimateMicros = estimate - estimate / 32UL + periodUs / 32UL;
    } else if (periodUs > 1500000UL && estimate > 0) {
      uint32_t inferredCycles = periodUs / estimate;
      uint32_t remainderUs = periodUs % estimate;
      if (remainderUs >= (estimate / 2UL)) inferredCycles++;
      if (inferredCycles > 1) edgeIncrements = inferredCycles;
    }
  }
  sqwEdgeCount += edgeIncrements;
  sqwLastEdgeMicros = now;
  sqwHaveEdge = true;

  if (!sqwDiagStarted) {
    sqwDiagStartMicros = now;
    sqwDiagIntervals = 0;
    sqwDiagStarted = true;
    return;
  }
  sqwDiagIntervals++;
  if (sqwDiagIntervals >= 10) {
    if (!sqwWindowReady) {
      sqwReadyElapsedMicros = now - sqwDiagStartMicros;
      sqwWindowReady = true;
    }
    sqwDiagStartMicros = now;
    sqwDiagIntervals = 0;
  }
}

bool configModeEnabled[5] = {
  true,  // Time
  true,  // Day
  true,  // Date
  true,  // Temperature
  true   // Humidity
};

// Display mode duration settings (seconds) default
uint16_t configTimeDuration = 10;
uint16_t configDayDuration = 3;
uint16_t configDateDuration = 3;
uint16_t configTempDuration = 3;
uint16_t configHumDuration = 3;

// bool displayInverted = false; FOR FUTURE USE IN TILT SWITCH FEATURE
char newText[32] = "";
bool skipDisplayEngine = false;

uint8_t configBrightness = 0;  // Default

// Mode System
// 0 = time, 1 = day, 2 = date, 3 = temperature, 4 = humidity
uint8_t mode = 0;

unsigned long lastModeSwitch = 0;


const char* dayNameEnglish[] = {
  "SUN", "MON", "TUE", "WED", "THU", "FRI", "SAT"
};

const char* dayNameSpanish[] = {
  "DOM", "LUN", "MAR", "MIE", "JUE", "VIE", "SAB"
};


const char** dayName = dayNameEnglish;

static char lastText[32] = "";
static uint8_t lastMode = 255;

// Web configuration
// The selected IANA identifier is converted to its ESP8266-core POSIX rule.
// America/Phoenix preserves the firmware's original -07:00/no-DST default.
String configTimezoneIana = "America/Phoenix";

// Legacy fields are retained only to migrate existing version 1.71 config.json
// files without changing the user's existing effective UTC offset.
int8_t configTimezone = -7;
int8_t configTimezoneMinutes = 0;
bool configDST = false;
String configHostname = "";  // MAC-derived default unless overridden in web configuration
bool configSpanishDays = false; // Default: English day names

// Default NTP servers (need this for http)
String configNtpServer1 = "time.nist.gov";
String configNtpServer2 = "time.cloudflare.com";
String configNtpServer3 = "pool.ntp.org";

// Clock display format
String configClockFormat = "12";
String configLeadingZero = "OFF";
bool configShowAmPm = true;

bool configNMBGpio0 = false;
uint8_t configNMBBrightness = 0;

uint8_t autoNightBrightness = 0;
uint8_t manualNightBrightness = 0;

// Night mode (Auto)
String configNMA = "OFF";
String configNMABehavior = "OFF";
String configNMAStart = "22:00";
String configNMAEnd = "07:00";

uint8_t configNMABrightness = 0;  // Default

// Manual Night Mode notification
bool manualNightMessageActive = false;
String manualNightMessage = "";
unsigned long manualNightMessageStart = 0;
const unsigned long MANUAL_NIGHT_MESSAGE_TIME = 2000;
uint16_t configNMBTimeout = 24;   // Default (hours) 

const char* CONFIG_FILE = "/config.json";
#define HEAP_STATS_FILE "/heap.json"

ManualNightState configNMBBehavior = MANUAL_NIGHT_NORMAL;

bool NMB_Active = false;
bool nightModeOverride = false;
bool NMA_Active = false;
bool nightDisplayApplied = false;

bool nightDotState = false;
unsigned long lastNightDotBlink = 0;

const unsigned long NIGHT_DOT_INTERVAL = 3000;

unsigned long NMBStartTimer = 0;

unsigned long manualNightTimeoutMillis = 0;

bool gpio0LastState = HIGH;
bool gpio0ButtonActive = false;

unsigned long gpio0PressStart = 0;
unsigned long gpio0LastRelease = 0;

uint8_t gpio0ClickCount = 0;

const unsigned long GPIO0_HOLD_TIME = 4000;
const unsigned long GPIO0_CLICK_WINDOW = 800;
bool pendingManualDark = false;
bool pendingManualDim = false;

bool manualNightMessageShown = false;

// Heap memory
uint32_t lowestFreeHeap = 0xFFFFFFFF;
unsigned long lastHeapCheck = 0;
uint32_t savedLowestFreeHeap = 0;

// Wi-Fi RSSI statistics
int wifiRssiCurrent = 0;
int wifiRssiMin = 0;
int wifiRssiMax = 0;
int64_t wifiRssiTotal = 0;
uint32_t wifiRssiSamples = 0;
float wifiRssiAverage = 0.0;

const unsigned long WIFI_RSSI_INTERVAL = 10000UL;
unsigned long lastWifiRssiUpdate = 0;
uint32_t wifiReconnectCount = 0;

// WiFi Notification
bool showWifiNotification = false;
bool wifiMessageStarted = false;
bool wifiWasDisconnected = false;
bool portalStarted = false;
bool wifiPortalDisplayActive = false;
bool wifiPortalDisplayStarted = false;

// RTC OSF State
bool rtcOSFWarned = false;

// RTC Failure Detection
uint8_t rtcFailCount = 0;
const uint8_t RTC_FAIL_LIMIT = 6;
int64_t totalRtcCorrectionSeconds = 0;
uint32_t rtcDriftCorrectionCount = 0;
bool rtcRecoveryOccurred = false;

// NTP RTC correction tracking
uint32_t ntpRtcCorrectionCount = 0;
time_t lastNtpRtcCorrectionTime = 0;
uint32_t previousNtpRtcCorrectionTime = 0;

// Rolling history of the six most recent NTP-to-RTC calendar corrections.
// Positive values mean the RTC was moved forward; negative values mean it
// was moved backward. These counters are RAM-only and restart with the device.
const uint8_t NTP_RTC_CORRECTION_HISTORY_SIZE = 6;
struct NtpRtcCorrectionRecord {
  uint32_t correctionEpoch;
  int32_t adjustmentSeconds;
};
NtpRtcCorrectionRecord ntpRtcCorrectionHistory[NTP_RTC_CORRECTION_HISTORY_SIZE] = {};
uint8_t ntpRtcCorrectionHistoryCount = 0;
int64_t ntpRtcLifetimeNetAdjustmentSeconds = 0;

// Most recent whole-second NTP - RTC offset, sampled before any correction.
double ntpRtcLatestMeasuredOffsetSeconds = 0.0;
uint32_t ntpRtcLatestMeasuredAt = 0;
bool ntpRtcLatestMeasuredOffsetValid = false;

// Forward declarations for correction diagnostics and formatting.
String formatLocalEpochTime(uint32_t epoch);
String formatSignedInt64(int64_t value);
void printNtpRtcCorrectionSummary();

// RTC Adaptive Discipline
double rtcLearnedPPM = 0.0;
double rtcObservedPPM = 0.0;

uint32_t rtcDisciplineSamples = 0;

bool rtcDisciplineReady = false;

// RTC Discipline Validation
time_t lastDisciplineNtpEpoch = 0;
double lastDisciplineRtcError = 0.0;

// Learning factor:
// 0.10 = slow, stable learning
const double RTC_DISCIPLINE_ALPHA = 0.10;

unsigned long lastSerialTime = 0;
unsigned long lastRtcRead = 0;
unsigned long lastNtpSync = 0;
unsigned long lastRtcReconnectAttempt = 0;
unsigned long lastDhtRead = 0;
unsigned long lastWifiCheck = 0;
unsigned long wifiFailStart = 0;
unsigned long lastRtcHealthCheck = 0;
unsigned long bootMillis = 0;

// Last successful OTA update timestamp
String lastOtaUpdate = "N/A";

const int64_t RTC_RECOVERY_MAX_DIFFERENCE = 300; // 5 minutes, RTC recovery safety limit

unsigned long lastDhtRollingSample = 0;


bool ntpSyncPending = false;

// One-shot request from the Advanced Status page. The selected server slot
// is captured when the button is pressed and remains pinned until a fully
// validated response corrects the RTC, regardless of the normal threshold.
// This is RAM-only and does not change the saved threshold setting.
bool forceRtcCorrectionPending = false;
uint8_t forceRtcCorrectionServerIndex = 0;
bool forceRtcCorrectionWaitingReported = false;
uint32_t lastForceRtcCorrectionScanMs = 0;

// NTP Precise Time
double ntpPreciseEpoch = 0.0;
unsigned long ntpPreciseStartMicros = 0;


double ntpLocalEpochAtSend = 0.0;
bool ntpTimeValid = false;



// NTP Four-Timestamp State
unsigned long ntpSendMicros = 0;


// Current NTP four-timestamp measurement.
double ntpT1 = 0.0;
double ntpT2 = 0.0;
double ntpT3 = 0.0;
double ntpT4 = 0.0;

uint32_t ntpFractionRaw = 0;
double ntpCorrectionSeconds = 0.0;
double ntpDelaySeconds = 0.0;

bool initialSetupComplete = false;  // Flag to produce it only once
bool skipFirstNtpMeasurement = true;

// NTP Statistics (accumulate while powered)
unsigned long ntpMeasurementCount = 0;

uint32_t ntpRttMin = UINT32_MAX;
uint32_t ntpRttMax = 0;
uint32_t ntpRttCurrent = 0;
double ntpRttAverage = 0.0;
double lastNtpRttMs = NAN;  // Most recent NTP response round-trip time in milliseconds.

double ntpDelayMin = 999999.0;
double ntpDelayMax = -999999.0;
double ntpDelayAverage = 0.0;

// NTP delay jitter (RFC-style smoothed delay variation)
double ntpDelayJitter = 0.0;
double previousNtpDelay = 0.0;
bool ntpDelayJitterValid = false;

// NTP offset statistics (clock error before correction)
double totalNtpOffsetSeconds = 0.0;
double ntpOffsetMin = 0.0;
double ntpOffsetMax = 0.0;
double ntpOffsetAverage = 0.0;

unsigned long ntpOffsetSamples = 0;


// Initial NTP State
bool startupNtpRequested = false;
bool startupNtpPending = false;

// NTP runtime pointers
const char* ntpServer1 = nullptr;  // 0
const char* ntpServer2 = nullptr;  // 1
const char* ntpServer3 = nullptr;  // 2
uint8_t ntpServerIndex = 0;
uint8_t ntpLastSuccessfulServerIndex = 0xFF;  // 0xFF means no accepted response yet

// Calibration functions are defined later with the RTC statistics helpers.
void updateExtendedLocalMicros();
void updateExtendedLocalMicrosAt(uint32_t nowMicros);
bool getSqwPhaseCoordinate(double &phaseOut);
void addNtpPair(double localSeconds, double ntpSeconds);
void addRtcNtpPhasePair(double rawSqwPhase, double ntpMidpointEpoch);
void handleRtcCalendarTimeCorrection();
void handleRtcAgingRegisterChange();
void clearActiveServerCalibrationState();
void saveServerCalibrationState(uint8_t index);
void switchActiveNtpServer(uint8_t newIndex, bool validateResume);
void resetEspTimerStabilityForResume();
uint32_t methodASqwSpanWindowCount();
double methodASqwSpanMeanPPM();
double timerCorrectedSqwIntervalDriftPPM();

// DHT11 Min / Max data
float minHumid = NAN;
float maxHumid = NAN;
float minTempF = NAN;
float maxTempF = NAN;
uint32_t minHumidTime = 0;
uint32_t maxHumidTime = 0;
uint32_t minTempFTime = 0;
uint32_t maxTempFTime = 0;

DhtRollingSample dhtRolling[DHT_ROLLING_SAMPLES];

uint8_t dhtRollingIndex = 0;
uint8_t dhtRollingCount = 0;

unsigned long lastDhtRollingSave = 0;

// DHT11 24-hour calculated data
float dht24HourMinTempF = NAN;
float dht24HourMaxTempF = NAN;
float dht24HourMinHumid = NAN;
float dht24HourMaxHumid = NAN;

bool dhtLifetimeDirty = false;
unsigned long lastDhtLifetimeSave = 0;

bool littleFSAvailable = false;
unsigned long lastStatsSave = 0;

PersistentWriteStats writeStats = { 0 };
unsigned long lastNtpMeasurementPresentation = 0;
unsigned long lastDs3231MeasurementPresentation = 0;
unsigned long lastStatisticsPresentation = 0;

bool ntpStatisticsStatusPending = false;
bool dhtStatisticsStatusPending = false;
bool StatisticsRestored = false;
bool dhtStatisticsRestored = false;

DateTime now;

bool initializeCsrfToken() {
  uint8_t randomBytes[16];
  if (os_get_random(randomBytes, sizeof(randomBytes)) != 0) {
    memset(csrfTokenHex, 0, sizeof(csrfTokenHex));
    csrfTokenReady = false;
    return false;
  }

  static const char hexDigits[] = "0123456789abcdef";
  for (size_t i = 0; i < sizeof(randomBytes); ++i) {
    csrfTokenHex[i * 2] = hexDigits[(randomBytes[i] >> 4) & 0x0F];
    csrfTokenHex[i * 2 + 1] = hexDigits[randomBytes[i] & 0x0F];
  }
  csrfTokenHex[32] = '\0';
  csrfTokenReady = true;
  return true;
}

bool csrfTokenMatches(const String& candidate) {
  if (!csrfTokenReady || candidate.length() != 32) return false;

  uint8_t difference = 0;
  for (size_t i = 0; i < 32; ++i) {
    difference |= (uint8_t)candidate[i] ^ (uint8_t)csrfTokenHex[i];
  }
  return difference == 0;
}

bool isWebRequestAuthenticated() {
#if WEB_AUTH_ENABLED
  if (strlen(WEB_AUTH_USERNAME) == 0 || strlen(WEB_AUTH_PASSWORD) == 0 ||
      strcmp(WEB_AUTH_PASSWORD, "CHANGE_ME_TO_A_UNIQUE_PASSWORD") == 0) return false;
  return server.authenticate(WEB_AUTH_USERNAME, WEB_AUTH_PASSWORD);
#else
  return true;
#endif
}

bool requireWebAuthentication() {
#if WEB_AUTH_ENABLED
  if (strlen(WEB_AUTH_USERNAME) == 0 || strlen(WEB_AUTH_PASSWORD) == 0 ||
      strcmp(WEB_AUTH_PASSWORD, "CHANGE_ME_TO_A_UNIQUE_PASSWORD") == 0) {
    server.send(503, "text/plain", "Set a unique WEB_AUTH_PASSWORD in the security settings before using the web interface, or set WEB_AUTH_ENABLED to 0 to disable password prompts.");
    return false;
  }
  if (!server.authenticate(WEB_AUTH_USERNAME, WEB_AUTH_PASSWORD)) {
    server.requestAuthentication(BASIC_AUTH, "Matrix Clock");
    return false;
  }
#endif
  return true;
}

bool requirePostCsrfToken() {
  if (!csrfTokenReady) {
    server.send(503, "text/plain", "CSRF protection is unavailable because a secure token could not be generated.");
    return false;
  }
  if (!server.hasArg("csrf_token") || !csrfTokenMatches(server.arg("csrf_token"))) {
    server.send(403, "text/plain", "Request rejected: missing or invalid CSRF token. Reload the page and try again.");
    return false;
  }
  return true;
}

void appendCsrfTokenField(String& page) {
  page += F("<input type='hidden' name='csrf_token' value='");
  if (csrfTokenReady) page += csrfTokenHex;
  page += F("'>");
}

void addWebSecurityResponseHeaders() {
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  server.sendHeader("Pragma", "no-cache");
  server.sendHeader("Expires", "0");
  server.sendHeader("X-Frame-Options", "DENY");
  server.sendHeader("X-Content-Type-Options", "nosniff");
  server.sendHeader("Referrer-Policy", "no-referrer");
}

bool validateFirmwareCsrfHeaders() {
  if (!csrfTokenReady || !csrfTokenMatches(server.header("X-CSRF-Token"))) return false;

  // The updater uses fetch() with a custom header, which prevents a cross-origin
  // HTML form from submitting an upload. Also require an exact same-origin value.
  String origin = server.header("Origin");
  String host = server.header("Host");
  if (origin.length() == 0 || host.length() == 0) return false;

  String expectedOrigin = "http://" + host;
  return origin.equalsIgnoreCase(expectedOrigin);
}

void captureOtaUpdateError() {
  StreamString errorText;
  Update.printError(errorText);
  otaUploadError = errorText.c_str();
  otaUploadError.trim();
  if (otaUploadError.length() == 0) otaUploadError = F("Firmware updater reported an unspecified error.");
}

// DHT11 data
float humid = NAN;
float tempF = NAN;
float tempC = NAN;

String getDefaultHostname();
bool isValidHostname(const String& hostname);
void startMdnsService();
bool loadConfig();
bool saveConfig();
bool isValidWifiPortalPassword(const String& candidate);
bool loadWifiPortalPassword();
bool saveWifiPortalPassword();
void generateWifiPortalPassword();
void initializeWifiPortalPassword();
void updateWifiPortalDisplayState();
void displayWifiPortalPassword();
void initializeWifiConnection();
void handleConfigPage();
void handleConfigSave();
void handleTimezoneSearch();
void handleTimezoneSearchScript();
void handleRtcCorrectionThresholdSave();
void handleAgingRegisterSave();
bool setDS3231MAgingOffset(int8_t value);
void handleForceRtcCorrection();

void handleStatusPage();

// Forward declaration
void processDS3231SQWDrift();

// Search-only timezone selection: all selectable locations come from the PROGMEM IANA catalog below.
// Geographic IANA timezone catalog for MatrixClock.
// 418 identifiers from IANA zone.tab plus Etc/UTC; records and POSIX rules are stored in PROGMEM.
// POSIX tails were generated from IANA tzdata 2026b TZif footers, then
// updated for applicable IANA 2026c-2026f changes (Alberta, Morocco,
// Northwest Territories, Manitoba, and Cuba). Current/future rules only;
// historical transition tables and backward compatibility aliases are not included.
struct IanaTimezoneRecord {
  char id[31];
  uint8_t ruleIndex;
};

static const char IANA_POSIX_RULES[][48] PROGMEM = {
  "<+00>0",
  "<+00>0<+02>-2,M3.5.0/1,M10.5.0/3",
  "<+0330>-3:30",
  "<+03>-3",
  "<+0430>-4:30",
  "<+04>-4",
  "<+0530>-5:30",
  "<+0545>-5:45",
  "<+05>-5",
  "<+0630>-6:30",
  "<+06>-6",
  "<+07>-7",
  "<+0845>-8:45",
  "<+08>-8",
  "<+09>-9",
  "<+1030>-10:30<+11>-11,M10.1.0,M4.1.0",
  "<+10>-10",
  "<+11>-11",
  "<+11>-11<+12>,M10.1.0,M4.1.0/3",
  "<+1245>-12:45<+1345>,M9.5.0/2:45,M4.1.0/3:45",
  "<+12>-12",
  "<+13>-13",
  "<+14>-14",
  "<-01>1",
  "<-01>1<+00>,M3.5.0/0,M10.5.0/1",
  "<-02>2",
  "<-02>2<-01>,M3.5.0/-1,M10.5.0/0",
  "<-03>3",
  "<-03>3<-02>,M3.2.0,M11.1.0",
  "<-04>4",
  "<-04>4<-03>,M9.1.6/24,M4.1.6/24",
  "<-05>5",
  "<-06>6",
  "<-06>6<-05>,M9.1.6/22,M4.1.6/22",
  "<-08>8",
  "<-0930>9:30",
  "<-09>9",
  "<-10>10",
  "<-11>11",
  "ACST-9:30",
  "ACST-9:30ACDT,M10.1.0,M4.1.0/3",
  "AEST-10",
  "AEST-10AEDT,M10.1.0,M4.1.0/3",
  "AKST9AKDT,M3.2.0,M11.1.0",
  "AST4",
  "AST4ADT,M3.2.0,M11.1.0",
  "AWST-8",
  "CAT-2",
  "CET-1",
  "CET-1CEST,M3.5.0,M10.5.0/3",
  "CST-8",
  "CST5CDT,M3.2.0/0,M11.1.0/1",
  "CST6",
  "CST6CDT,M3.2.0,M11.1.0",
  "ChST-10",
  "EAT-3",
  "EET-2",
  "EET-2EEST,M3.4.4/50,M10.4.4/50",
  "EET-2EEST,M3.5.0/0,M10.5.0/0",
  "EET-2EEST,M3.5.0/3,M10.5.0/4",
  "EET-2EEST,M4.5.5/0,M10.5.4/24",
  "EST5",
  "EST5EDT,M3.2.0,M11.1.0",
  "GMT0",
  "GMT0BST,M3.5.0/1,M10.5.0",
  "HKT-8",
  "HST10",
  "HST10HDT,M3.2.0,M11.1.0",
  "IST-1GMT0,M10.5.0,M3.5.0/1",
  "IST-2IDT,M3.4.4/26,M10.5.0",
  "IST-5:30",
  "JST-9",
  "KST-9",
  "MSK-3",
  "MST7",
  "MST7MDT,M3.2.0,M11.1.0",
  "NST3:30NDT,M3.2.0,M11.1.0",
  "NZST-12NZDT,M9.5.0,M4.1.0/3",
  "PKT-5",
  "PST-8",
  "PST8PDT,M3.2.0,M11.1.0",
  "SAST-2",
  "SST11",
  "UTC0",
  "WAT-1",
  "WET0WEST,M3.5.0/1,M10.5.0",
  "WIB-7",
  "WIT-9",
  "WITA-8"
};
#define IANA_POSIX_RULE_COUNT (sizeof(IANA_POSIX_RULES) / sizeof(IANA_POSIX_RULES[0]))

static const IanaTimezoneRecord IANA_TIMEZONES[] PROGMEM = {
  {"Africa/Abidjan", 63},
  {"Africa/Accra", 63},
  {"Africa/Addis_Ababa", 55},
  {"Africa/Algiers", 48},
  {"Africa/Asmara", 55},
  {"Africa/Bamako", 63},
  {"Africa/Bangui", 84},
  {"Africa/Banjul", 63},
  {"Africa/Bissau", 63},
  {"Africa/Blantyre", 47},
  {"Africa/Brazzaville", 84},
  {"Africa/Bujumbura", 47},
  {"Africa/Cairo", 60},
  {"Africa/Casablanca", 0},
  {"Africa/Ceuta", 49},
  {"Africa/Conakry", 63},
  {"Africa/Dakar", 63},
  {"Africa/Dar_es_Salaam", 55},
  {"Africa/Djibouti", 55},
  {"Africa/Douala", 84},
  {"Africa/El_Aaiun", 0},
  {"Africa/Freetown", 63},
  {"Africa/Gaborone", 47},
  {"Africa/Harare", 47},
  {"Africa/Johannesburg", 81},
  {"Africa/Juba", 47},
  {"Africa/Kampala", 55},
  {"Africa/Khartoum", 47},
  {"Africa/Kigali", 47},
  {"Africa/Kinshasa", 84},
  {"Africa/Lagos", 84},
  {"Africa/Libreville", 84},
  {"Africa/Lome", 63},
  {"Africa/Luanda", 84},
  {"Africa/Lubumbashi", 47},
  {"Africa/Lusaka", 47},
  {"Africa/Malabo", 84},
  {"Africa/Maputo", 47},
  {"Africa/Maseru", 81},
  {"Africa/Mbabane", 81},
  {"Africa/Mogadishu", 55},
  {"Africa/Monrovia", 63},
  {"Africa/Nairobi", 55},
  {"Africa/Ndjamena", 84},
  {"Africa/Niamey", 84},
  {"Africa/Nouakchott", 63},
  {"Africa/Ouagadougou", 63},
  {"Africa/Porto-Novo", 84},
  {"Africa/Sao_Tome", 63},
  {"Africa/Tripoli", 56},
  {"Africa/Tunis", 48},
  {"Africa/Windhoek", 47},
  {"America/Adak", 67},
  {"America/Anchorage", 43},
  {"America/Anguilla", 44},
  {"America/Antigua", 44},
  {"America/Araguaina", 27},
  {"America/Argentina/Buenos_Aires", 27},
  {"America/Argentina/Catamarca", 27},
  {"America/Argentina/Cordoba", 27},
  {"America/Argentina/Jujuy", 27},
  {"America/Argentina/La_Rioja", 27},
  {"America/Argentina/Mendoza", 27},
  {"America/Argentina/Rio_Gallegos", 27},
  {"America/Argentina/Salta", 27},
  {"America/Argentina/San_Juan", 27},
  {"America/Argentina/San_Luis", 27},
  {"America/Argentina/Tucuman", 27},
  {"America/Argentina/Ushuaia", 27},
  {"America/Aruba", 44},
  {"America/Asuncion", 27},
  {"America/Atikokan", 61},
  {"America/Bahia", 27},
  {"America/Bahia_Banderas", 52},
  {"America/Barbados", 44},
  {"America/Belem", 27},
  {"America/Belize", 52},
  {"America/Blanc-Sablon", 44},
  {"America/Boa_Vista", 29},
  {"America/Bogota", 31},
  {"America/Boise", 75},
  {"America/Cambridge_Bay", 75},
  {"America/Campo_Grande", 29},
  {"America/Cancun", 61},
  {"America/Caracas", 29},
  {"America/Cayenne", 27},
  {"America/Cayman", 61},
  {"America/Chicago", 53},
  {"America/Chihuahua", 52},
  {"America/Ciudad_Juarez", 75},
  {"America/Costa_Rica", 52},
  {"America/Coyhaique", 27},
  {"America/Creston", 74},
  {"America/Cuiaba", 29},
  {"America/Curacao", 44},
  {"America/Danmarkshavn", 63},
  {"America/Dawson", 74},
  {"America/Dawson_Creek", 74},
  {"America/Denver", 75},
  {"America/Detroit", 62},
  {"America/Dominica", 44},
  {"America/Edmonton", 52},
  {"America/Eirunepe", 31},
  {"America/El_Salvador", 52},
  {"America/Fort_Nelson", 74},
  {"America/Fortaleza", 27},
  {"America/Glace_Bay", 45},
  {"America/Goose_Bay", 45},
  {"America/Grand_Turk", 62},
  {"America/Grenada", 44},
  {"America/Guadeloupe", 44},
  {"America/Guatemala", 52},
  {"America/Guayaquil", 31},
  {"America/Guyana", 29},
  {"America/Halifax", 45},
  {"America/Havana", 51},
  {"America/Hermosillo", 74},
  {"America/Indiana/Indianapolis", 62},
  {"America/Indiana/Knox", 53},
  {"America/Indiana/Marengo", 62},
  {"America/Indiana/Petersburg", 62},
  {"America/Indiana/Tell_City", 53},
  {"America/Indiana/Vevay", 62},
  {"America/Indiana/Vincennes", 62},
  {"America/Indiana/Winamac", 62},
  {"America/Inuvik", 52},
  {"America/Iqaluit", 62},
  {"America/Jamaica", 61},
  {"America/Juneau", 43},
  {"America/Kentucky/Louisville", 62},
  {"America/Kentucky/Monticello", 62},
  {"America/Kralendijk", 44},
  {"America/La_Paz", 29},
  {"America/Lima", 31},
  {"America/Los_Angeles", 80},
  {"America/Lower_Princes", 44},
  {"America/Maceio", 27},
  {"America/Managua", 52},
  {"America/Manaus", 29},
  {"America/Marigot", 44},
  {"America/Martinique", 44},
  {"America/Matamoros", 53},
  {"America/Mazatlan", 74},
  {"America/Menominee", 53},
  {"America/Merida", 52},
  {"America/Metlakatla", 43},
  {"America/Mexico_City", 52},
  {"America/Miquelon", 28},
  {"America/Moncton", 45},
  {"America/Monterrey", 52},
  {"America/Montevideo", 27},
  {"America/Montserrat", 44},
  {"America/Nassau", 62},
  {"America/New_York", 62},
  {"America/Nome", 43},
  {"America/Noronha", 25},
  {"America/North_Dakota/Beulah", 53},
  {"America/North_Dakota/Center", 53},
  {"America/North_Dakota/New_Salem", 53},
  {"America/Nuuk", 26},
  {"America/Ojinaga", 53},
  {"America/Panama", 61},
  {"America/Paramaribo", 27},
  {"America/Phoenix", 74},
  {"America/Port-au-Prince", 62},
  {"America/Port_of_Spain", 44},
  {"America/Porto_Velho", 29},
  {"America/Puerto_Rico", 44},
  {"America/Punta_Arenas", 27},
  {"America/Rankin_Inlet", 53},
  {"America/Recife", 27},
  {"America/Regina", 52},
  {"America/Resolute", 53},
  {"America/Rio_Branco", 31},
  {"America/Santarem", 27},
  {"America/Santiago", 30},
  {"America/Santo_Domingo", 44},
  {"America/Sao_Paulo", 27},
  {"America/Scoresbysund", 26},
  {"America/Sitka", 43},
  {"America/St_Barthelemy", 44},
  {"America/St_Johns", 76},
  {"America/St_Kitts", 44},
  {"America/St_Lucia", 44},
  {"America/St_Thomas", 44},
  {"America/St_Vincent", 44},
  {"America/Swift_Current", 52},
  {"America/Tegucigalpa", 52},
  {"America/Thule", 45},
  {"America/Tijuana", 80},
  {"America/Toronto", 62},
  {"America/Tortola", 44},
  {"America/Vancouver", 74},
  {"America/Whitehorse", 74},
  {"America/Winnipeg", 61},
  {"America/Yakutat", 43},
  {"Antarctica/Casey", 13},
  {"Antarctica/Davis", 11},
  {"Antarctica/DumontDUrville", 16},
  {"Antarctica/Macquarie", 42},
  {"Antarctica/Mawson", 8},
  {"Antarctica/McMurdo", 77},
  {"Antarctica/Palmer", 27},
  {"Antarctica/Rothera", 27},
  {"Antarctica/Syowa", 3},
  {"Antarctica/Troll", 1},
  {"Antarctica/Vostok", 8},
  {"Arctic/Longyearbyen", 49},
  {"Asia/Aden", 3},
  {"Asia/Almaty", 8},
  {"Asia/Amman", 3},
  {"Asia/Anadyr", 20},
  {"Asia/Aqtau", 8},
  {"Asia/Aqtobe", 8},
  {"Asia/Ashgabat", 8},
  {"Asia/Atyrau", 8},
  {"Asia/Baghdad", 3},
  {"Asia/Bahrain", 3},
  {"Asia/Baku", 5},
  {"Asia/Bangkok", 11},
  {"Asia/Barnaul", 11},
  {"Asia/Beirut", 58},
  {"Asia/Bishkek", 10},
  {"Asia/Brunei", 13},
  {"Asia/Chita", 14},
  {"Asia/Colombo", 6},
  {"Asia/Damascus", 3},
  {"Asia/Dhaka", 10},
  {"Asia/Dili", 14},
  {"Asia/Dubai", 5},
  {"Asia/Dushanbe", 8},
  {"Asia/Famagusta", 59},
  {"Asia/Gaza", 57},
  {"Asia/Hebron", 57},
  {"Asia/Ho_Chi_Minh", 11},
  {"Asia/Hong_Kong", 65},
  {"Asia/Hovd", 11},
  {"Asia/Irkutsk", 13},
  {"Asia/Jakarta", 86},
  {"Asia/Jayapura", 87},
  {"Asia/Jerusalem", 69},
  {"Asia/Kabul", 4},
  {"Asia/Kamchatka", 20},
  {"Asia/Karachi", 78},
  {"Asia/Kathmandu", 7},
  {"Asia/Khandyga", 14},
  {"Asia/Kolkata", 70},
  {"Asia/Krasnoyarsk", 11},
  {"Asia/Kuala_Lumpur", 13},
  {"Asia/Kuching", 13},
  {"Asia/Kuwait", 3},
  {"Asia/Macau", 50},
  {"Asia/Magadan", 17},
  {"Asia/Makassar", 88},
  {"Asia/Manila", 79},
  {"Asia/Muscat", 5},
  {"Asia/Nicosia", 59},
  {"Asia/Novokuznetsk", 11},
  {"Asia/Novosibirsk", 11},
  {"Asia/Omsk", 10},
  {"Asia/Oral", 8},
  {"Asia/Phnom_Penh", 11},
  {"Asia/Pontianak", 86},
  {"Asia/Pyongyang", 72},
  {"Asia/Qatar", 3},
  {"Asia/Qostanay", 8},
  {"Asia/Qyzylorda", 8},
  {"Asia/Riyadh", 3},
  {"Asia/Sakhalin", 17},
  {"Asia/Samarkand", 8},
  {"Asia/Seoul", 72},
  {"Asia/Shanghai", 50},
  {"Asia/Singapore", 13},
  {"Asia/Srednekolymsk", 17},
  {"Asia/Taipei", 50},
  {"Asia/Tashkent", 8},
  {"Asia/Tbilisi", 5},
  {"Asia/Tehran", 2},
  {"Asia/Thimphu", 10},
  {"Asia/Tokyo", 71},
  {"Asia/Tomsk", 11},
  {"Asia/Ulaanbaatar", 13},
  {"Asia/Urumqi", 10},
  {"Asia/Ust-Nera", 16},
  {"Asia/Vientiane", 11},
  {"Asia/Vladivostok", 16},
  {"Asia/Yakutsk", 14},
  {"Asia/Yangon", 9},
  {"Asia/Yekaterinburg", 8},
  {"Asia/Yerevan", 5},
  {"Atlantic/Azores", 24},
  {"Atlantic/Bermuda", 45},
  {"Atlantic/Canary", 85},
  {"Atlantic/Cape_Verde", 23},
  {"Atlantic/Faroe", 85},
  {"Atlantic/Madeira", 85},
  {"Atlantic/Reykjavik", 63},
  {"Atlantic/South_Georgia", 25},
  {"Atlantic/St_Helena", 63},
  {"Atlantic/Stanley", 27},
  {"Australia/Adelaide", 40},
  {"Australia/Brisbane", 41},
  {"Australia/Broken_Hill", 40},
  {"Australia/Darwin", 39},
  {"Australia/Eucla", 12},
  {"Australia/Hobart", 42},
  {"Australia/Lindeman", 41},
  {"Australia/Lord_Howe", 15},
  {"Australia/Melbourne", 42},
  {"Australia/Perth", 46},
  {"Australia/Sydney", 42},
  {"Etc/UTC", 83},
  {"Europe/Amsterdam", 49},
  {"Europe/Andorra", 49},
  {"Europe/Astrakhan", 5},
  {"Europe/Athens", 59},
  {"Europe/Belgrade", 49},
  {"Europe/Berlin", 49},
  {"Europe/Bratislava", 49},
  {"Europe/Brussels", 49},
  {"Europe/Bucharest", 59},
  {"Europe/Budapest", 49},
  {"Europe/Busingen", 49},
  {"Europe/Chisinau", 59},
  {"Europe/Copenhagen", 49},
  {"Europe/Dublin", 68},
  {"Europe/Gibraltar", 49},
  {"Europe/Guernsey", 64},
  {"Europe/Helsinki", 59},
  {"Europe/Isle_of_Man", 64},
  {"Europe/Istanbul", 3},
  {"Europe/Jersey", 64},
  {"Europe/Kaliningrad", 56},
  {"Europe/Kirov", 73},
  {"Europe/Kyiv", 59},
  {"Europe/Lisbon", 85},
  {"Europe/Ljubljana", 49},
  {"Europe/London", 64},
  {"Europe/Luxembourg", 49},
  {"Europe/Madrid", 49},
  {"Europe/Malta", 49},
  {"Europe/Mariehamn", 59},
  {"Europe/Minsk", 3},
  {"Europe/Monaco", 49},
  {"Europe/Moscow", 73},
  {"Europe/Oslo", 49},
  {"Europe/Paris", 49},
  {"Europe/Podgorica", 49},
  {"Europe/Prague", 49},
  {"Europe/Riga", 59},
  {"Europe/Rome", 49},
  {"Europe/Samara", 5},
  {"Europe/San_Marino", 49},
  {"Europe/Sarajevo", 49},
  {"Europe/Saratov", 5},
  {"Europe/Simferopol", 73},
  {"Europe/Skopje", 49},
  {"Europe/Sofia", 59},
  {"Europe/Stockholm", 49},
  {"Europe/Tallinn", 59},
  {"Europe/Tirane", 49},
  {"Europe/Ulyanovsk", 5},
  {"Europe/Vaduz", 49},
  {"Europe/Vatican", 49},
  {"Europe/Vienna", 49},
  {"Europe/Vilnius", 59},
  {"Europe/Volgograd", 73},
  {"Europe/Warsaw", 49},
  {"Europe/Zagreb", 49},
  {"Europe/Zurich", 49},
  {"Indian/Antananarivo", 55},
  {"Indian/Chagos", 10},
  {"Indian/Christmas", 11},
  {"Indian/Cocos", 9},
  {"Indian/Comoro", 55},
  {"Indian/Kerguelen", 8},
  {"Indian/Mahe", 5},
  {"Indian/Maldives", 8},
  {"Indian/Mauritius", 5},
  {"Indian/Mayotte", 55},
  {"Indian/Reunion", 5},
  {"Pacific/Apia", 21},
  {"Pacific/Auckland", 77},
  {"Pacific/Bougainville", 17},
  {"Pacific/Chatham", 19},
  {"Pacific/Chuuk", 16},
  {"Pacific/Easter", 33},
  {"Pacific/Efate", 17},
  {"Pacific/Fakaofo", 21},
  {"Pacific/Fiji", 20},
  {"Pacific/Funafuti", 20},
  {"Pacific/Galapagos", 32},
  {"Pacific/Gambier", 36},
  {"Pacific/Guadalcanal", 17},
  {"Pacific/Guam", 54},
  {"Pacific/Honolulu", 66},
  {"Pacific/Kanton", 21},
  {"Pacific/Kiritimati", 22},
  {"Pacific/Kosrae", 17},
  {"Pacific/Kwajalein", 20},
  {"Pacific/Majuro", 20},
  {"Pacific/Marquesas", 35},
  {"Pacific/Midway", 82},
  {"Pacific/Nauru", 20},
  {"Pacific/Niue", 38},
  {"Pacific/Norfolk", 18},
  {"Pacific/Noumea", 17},
  {"Pacific/Pago_Pago", 82},
  {"Pacific/Palau", 14},
  {"Pacific/Pitcairn", 34},
  {"Pacific/Pohnpei", 17},
  {"Pacific/Port_Moresby", 16},
  {"Pacific/Rarotonga", 37},
  {"Pacific/Saipan", 54},
  {"Pacific/Tahiti", 37},
  {"Pacific/Tarawa", 20},
  {"Pacific/Tongatapu", 21},
  {"Pacific/Wake", 20},
  {"Pacific/Wallis", 20}
};
#define IANA_TIMEZONE_COUNT (sizeof(IANA_TIMEZONES) / sizeof(IANA_TIMEZONES[0]))

static bool readIanaTimezoneRecord(size_t index, void* recordOut) {
  if (index >= IANA_TIMEZONE_COUNT || recordOut == nullptr) return false;
  memcpy_P(recordOut, &IANA_TIMEZONES[index], sizeof(IanaTimezoneRecord));
  return true;
}

static int16_t findIanaTimezoneIndex(const char* requestedId) {
  if (requestedId == nullptr || requestedId[0] == '\0') return -1;
  IanaTimezoneRecord record;
  for (size_t i = 0; i < IANA_TIMEZONE_COUNT; ++i) {
    if (!readIanaTimezoneRecord(i, &record)) continue;
    if (strcmp(requestedId, record.id) == 0) return (int16_t)i;
  }
  return -1;
}

bool isValidTimezoneIana(const String& timezoneId) {
  return findIanaTimezoneIndex(timezoneId.c_str()) >= 0;
}

static char activeTimezonePosixRule[48];

static bool copyTimezonePosixRule(const char* timezoneId, char* destination, size_t destinationSize) {
  if (destination == nullptr || destinationSize < sizeof(IANA_POSIX_RULES[0])) return false;
  int16_t index = findIanaTimezoneIndex(timezoneId);
  if (index < 0) return false;
  IanaTimezoneRecord record;
  if (!readIanaTimezoneRecord((size_t)index, &record)) return false;
  if (record.ruleIndex >= IANA_POSIX_RULE_COUNT) return false;
  memcpy_P(destination, IANA_POSIX_RULES[record.ruleIndex], sizeof(IANA_POSIX_RULES[0]));
  destination[destinationSize - 1] = '\0';
  return true;
}

static char timezoneSearchLower(char c) {
  return (c >= 'A' && c <= 'Z') ? (char)(c + ('a' - 'A')) : c;
}

static bool timezoneIdContainsQuery(const char* id, const char* query) {
  if (id == nullptr || query == nullptr || query[0] == '\0') return false;
  const size_t qlen = strlen(query);
  for (size_t i = 0; id[i] != '\0'; ++i) {
    size_t j = 0;
    while (j < qlen && id[i + j] != '\0' && timezoneSearchLower(id[i + j]) == timezoneSearchLower(query[j])) ++j;
    if (j == qlen) return true;
  }
  return false;
}

// IANA 2026f: Cuba remains at UTC-04 until 2027-11-07 05:00 UTC.
// POSIX TZ rules cannot encode a one-time skipped autumn transition, so this
// narrow exception switches from fixed CDT to Cuba's recurring rule at that instant.
static uint8_t havanaTimezoneRuleState = 0;  // 0=not initialized, 1=fixed UTC-04, 2=recurring rule
static const uint32_t HAVANA_2026F_EXCEPTION_END_UTC = 1825563600UL;

void refreshSpecialTimezoneRule(uint32_t utcEpoch) {
  if (configTimezoneIana != "America/Havana") {
    havanaTimezoneRuleState = 0;
    return;
  }

  const uint8_t wantedState =
      (utcEpoch < HAVANA_2026F_EXCEPTION_END_UTC) ? 1 : 2;
  if (wantedState == havanaTimezoneRuleState) return;

  if (wantedState == 1) {
    strncpy(activeTimezonePosixRule, "<CDT>4", sizeof(activeTimezonePosixRule) - 1);
    activeTimezonePosixRule[sizeof(activeTimezonePosixRule) - 1] = '\0';
    Serial.println(F("Timezone rule: applying IANA 2026f Cuba UTC-04 exception"));
  } else {
    if (!copyTimezonePosixRule("America/Havana", activeTimezonePosixRule, sizeof(activeTimezonePosixRule))) return;
    Serial.println(F("Timezone rule: returning Cuba to recurring DST rules"));
  }
  setenv("TZ", activeTimezonePosixRule, 1);
  tzset();
  havanaTimezoneRuleState = wantedState;
}

// Preserve unusual offsets saved by pre-1.72 firmware until the user chooses
// a named IANA zone. POSIX offsets have the opposite sign from UTC offsets.
static char legacyTimezonePosixRule[24] = "<UTC>7";

void applyConfiguredTimezone() {
  havanaTimezoneRuleState = 0;
  if (configTimezoneIana == "Legacy") {
    int32_t localOffsetSeconds =
      ((int32_t)configTimezone * 3600L) +
      ((int32_t)configTimezoneMinutes * 60L) +
      (configDST ? 3600L : 0L);
    int32_t posixOffsetSeconds = -localOffsetSeconds;
    uint32_t absoluteOffset = (uint32_t)labs((long)posixOffsetSeconds);
    uint32_t hours = absoluteOffset / 3600UL;
    uint32_t minutes = (absoluteOffset % 3600UL) / 60UL;
    const char* sign = (posixOffsetSeconds < 0) ? "-" : "";

    if (minutes == 0) {
      snprintf(legacyTimezonePosixRule, sizeof(legacyTimezonePosixRule), "<UTC>%s%lu", sign, (unsigned long)hours);
    } else {
      snprintf(legacyTimezonePosixRule, sizeof(legacyTimezonePosixRule), "<UTC>%s%lu:%02lu", sign,
               (unsigned long)hours, (unsigned long)minutes);
    }

    setenv("TZ", legacyTimezonePosixRule, 1);
    tzset();
    Serial.print(F("Timezone: preserving legacy fixed offset with POSIX rule "));
    Serial.println(legacyTimezonePosixRule);
    return;
  }

  if (!copyTimezonePosixRule(configTimezoneIana.c_str(), activeTimezonePosixRule, sizeof(activeTimezonePosixRule))) {
    configTimezoneIana = "America/Phoenix";
    if (!copyTimezonePosixRule(configTimezoneIana.c_str(), activeTimezonePosixRule, sizeof(activeTimezonePosixRule))) {
      strncpy(activeTimezonePosixRule, "MST7", sizeof(activeTimezonePosixRule) - 1);
      activeTimezonePosixRule[sizeof(activeTimezonePosixRule) - 1] = '\0';
    }
  }

  // The selected POSIX rule is now in a small RAM buffer; setenv() copies it
  // into the C library environment before the buffer is reused.
  setenv("TZ", activeTimezonePosixRule, 1);
  tzset();
  Serial.print(F("IANA timezone: "));
  Serial.println(configTimezoneIana);
}

// Convert a UTC RTClib DateTime to local wall-clock fields using the ESP8266
// core's active POSIX timezone rule (including automatic DST transitions).
DateTime getLocalDateTime(const DateTime& utcDateTime) {
  time_t epoch = (time_t)utcDateTime.unixtime();
  refreshSpecialTimezoneRule((uint32_t)epoch);
  struct tm localTimeInfo;
  if (localtime_r(&epoch, &localTimeInfo) == nullptr) return utcDateTime;

  return DateTime((uint16_t)(localTimeInfo.tm_year + 1900),
                  (uint8_t)(localTimeInfo.tm_mon + 1),
                  (uint8_t)localTimeInfo.tm_mday,
                  (uint8_t)localTimeInfo.tm_hour,
                  (uint8_t)localTimeInfo.tm_min,
                  (uint8_t)localTimeInfo.tm_sec);
}


String readJsonString(const String& json, const char* key, const String& defaultValue) {
  String token = "\"";
  token += key;
  token += "\"";

  int keyPos = json.indexOf(token);
  if (keyPos < 0)
    return defaultValue;

  int colonPos = json.indexOf(':', keyPos + token.length());
  if (colonPos < 0)
    return defaultValue;

  int quoteStart = json.indexOf('"', colonPos + 1);
  if (quoteStart < 0)
    return defaultValue;

  int quoteEnd = json.indexOf('"', quoteStart + 1);
  if (quoteEnd < 0)
    return defaultValue;

  return json.substring(quoteStart + 1, quoteEnd);
}

// Create a per-device default hostname using the final three bytes of the
// ESP8266 station MAC address (six hexadecimal characters).
String getDefaultHostname() {
  String mac = WiFi.macAddress();
  String macHex;
  macHex.reserve(12);

  for (size_t i = 0; i < mac.length(); i++) {
    char c = mac[i];
    if ((c >= '0' && c <= '9') ||
        (c >= 'A' && c <= 'F') ||
        (c >= 'a' && c <= 'f')) {
      if (c >= 'a' && c <= 'f') c = c - 'a' + 'A';
      macHex += c;
    }
  }

  String suffix;
  if (macHex.length() >= 6 && macHex.substring(macHex.length() - 6) != "000000") {
    suffix = macHex.substring(macHex.length() - 6);
  } else {
    // Fallback for an unavailable MAC read; the ESP8266 chip ID is 24-bit.
    char chipSuffix[7];
    snprintf(chipSuffix, sizeof(chipSuffix), "%06X", (unsigned int)(ESP.getChipId() & 0xFFFFFFUL));
    suffix = chipSuffix;
  }

  return String("MatrixClock-") + suffix;
}

// Hostname validation: 1-32 alphanumeric/hyphen characters, with an
// alphanumeric character at each end. This is safe for DHCP and mDNS labels.
bool isValidHostname(const String& hostname) {
  if (hostname.length() < 1 || hostname.length() > 32) return false;
  if (hostname[0] == '-' || hostname[hostname.length() - 1] == '-') return false;

  for (size_t i = 0; i < hostname.length(); i++) {
    char c = hostname[i];
    bool valid = (c >= 'A' && c <= 'Z') ||
                 (c >= 'a' && c <= 'z') ||
                 (c >= '0' && c <= '9') || c == '-';
    if (!valid) return false;
  }
  return true;
}

void startMdnsService() {
  if (!WiFi.isConnected() || mdnsStarted || !webServerStarted) return;
  if (mdnsAttempted && millis() - lastMdnsAttempt < WIFI_RECONNECT_INTERVAL) return;
  mdnsAttempted = true;
  lastMdnsAttempt = millis();

  if (MDNS.begin(configHostname.c_str())) {
    MDNS.addService("http", "tcp", WEBSERVER_PORT);
    mdnsStarted = true;
    Serial.print(F("mDNS hostname : http://"));
    Serial.print(configHostname);
    Serial.print(F(".local:"));
    Serial.print(WEBSERVER_PORT);
    Serial.println(F("/"));
  } else {
    Serial.println(F("mDNS: failed to start responder"));
  }
}

int32_t readJsonInt(const String& json, const char* key, int32_t defaultValue) {
  String token = "\"";
  token += key;
  token += "\"";

  int keyPos = json.indexOf(token);
  if (keyPos < 0)
    return defaultValue;

  int colonPos = json.indexOf(':', keyPos + token.length());
  if (colonPos < 0)
    return defaultValue;

  int valueStart = colonPos + 1;
  while (valueStart < (int)json.length() && (json[valueStart] == ' ' || json[valueStart] == '\t' || json[valueStart] == '\r' || json[valueStart] == '\n'))
    valueStart++;

  int valueEnd = valueStart;
  while (valueEnd < (int)json.length() && ((json[valueEnd] >= '0' && json[valueEnd] <= '9') || json[valueEnd] == '-'))
    valueEnd++;

  if (valueEnd == valueStart)
    return defaultValue;

  return json.substring(valueStart, valueEnd).toInt();
}

uint32_t readJsonUInt(const String& json, const char* key, uint32_t defaultValue) {
  String token = "\"";
  token += key;
  token += "\"";

  int keyPos = json.indexOf(token);
  if (keyPos < 0)
    return defaultValue;

  int colonPos = json.indexOf(':', keyPos + token.length());
  if (colonPos < 0)
    return defaultValue;

  int valueStart = colonPos + 1;
  while (valueStart < (int)json.length() && (json[valueStart] == ' ' || json[valueStart] == '\t' || json[valueStart] == '\r' || json[valueStart] == '\n')) {
    valueStart++;
  }

  int valueEnd = valueStart;
  while (valueEnd < (int)json.length() && json[valueEnd] >= '0' && json[valueEnd] <= '9') {
    valueEnd++;
  }

  if (valueEnd == valueStart)
    return defaultValue;
  return (uint32_t)json.substring(valueStart, valueEnd).toInt();
}

bool isValidWifiPortalPassword(const String& candidate) {
  if (candidate.length() != 8) return false;

  for (uint8_t i = 0; i < candidate.length(); i++) {
    if (strchr(WIFI_PORTAL_PASSWORD_CHARSET, candidate[i]) == nullptr) {
      return false;
    }
  }

  return true;
}

bool loadWifiPortalPassword() {
  if (!LittleFS.exists(WIFI_PORTAL_PASSWORD_FILE)) return false;

  File file = LittleFS.open(WIFI_PORTAL_PASSWORD_FILE, "r");
  if (!file) return false;

  String savedPassword = file.readString();
  file.close();
  savedPassword.trim();

  if (!isValidWifiPortalPassword(savedPassword)) {
    Serial.println(F("WiFi AP password file is invalid; generating a replacement"));
    return false;
  }

  wifiPortalPassword = savedPassword;
  return true;
}

bool saveWifiPortalPassword() {
  if (!isValidWifiPortalPassword(wifiPortalPassword)) return false;

  File file = LittleFS.open(WIFI_PORTAL_PASSWORD_TEMP_FILE, "w");
  if (!file) return false;

  size_t bytesWritten = file.print(wifiPortalPassword);
  file.flush();
  file.close();

  if (bytesWritten != 8) {
    LittleFS.remove(WIFI_PORTAL_PASSWORD_TEMP_FILE);
    return false;
  }

  LittleFS.remove(WIFI_PORTAL_PASSWORD_FILE);
  if (!LittleFS.rename(WIFI_PORTAL_PASSWORD_TEMP_FILE, WIFI_PORTAL_PASSWORD_FILE)) {
    LittleFS.remove(WIFI_PORTAL_PASSWORD_TEMP_FILE);
    return false;
  }

  return true;
}

void generateWifiPortalPassword() {
  wifiPortalPassword = "";
  wifiPortalPassword.reserve(8);

  // Wi-Fi is enabled before this runs, allowing ESP.random() to use the
  // ESP8266 hardware random source rather than its Wi-Fi-off fallback.
  for (uint8_t i = 0; i < 8; i++) {
    uint8_t index = (uint8_t)(ESP.random() & 0x1F);  // 32 choices; no modulo bias.
    wifiPortalPassword += WIFI_PORTAL_PASSWORD_CHARSET[index];
  }
}

void initializeWifiPortalPassword() {
  if (!loadWifiPortalPassword()) {
    generateWifiPortalPassword();

    if (saveWifiPortalPassword()) {
      Serial.println(F("WiFi AP password generated and saved in LittleFS"));
    } else {
      Serial.println(F("WARNING: WiFi AP password could not be saved; it will change after reboot"));
    }
  } else {
    Serial.println(F("WiFi AP password restored from LittleFS"));
  }

  Serial.print(F("WiFi setup AP password: "));
  Serial.println(wifiPortalPassword);
}

void updateWifiPortalDisplayState() {
  bool apActive = (WiFi.softAPIP() != IPAddress(0, 0, 0, 0));

  if (apActive != wifiPortalDisplayActive) {
    wifiPortalDisplayActive = apActive;
    wifiPortalDisplayStarted = false;

    if (apActive) {
      Serial.println(F("WiFi setup AP active; displaying its password on the matrix"));
    } else {
      P.displayClear();
      P.displayReset();
      lastText[0] = '\0';
      lastMode = 255;
    }
  }
}

void displayWifiPortalPassword() {
  if (!isValidWifiPortalPassword(wifiPortalPassword)) return;

  if (!wifiPortalDisplayStarted) {
    P.displayClear();
    P.displayReset();
    P.setTextAlignment(PA_CENTER);
    P.displayText(
      wifiPortalPassword.c_str(),
      PA_CENTER,
      80,
      0,
      PA_SCROLL_LEFT,
      PA_SCROLL_LEFT);
    wifiPortalDisplayStarted = true;
  }

  if (P.displayAnimate()) {
    P.displayReset();
  }
}

bool loadConfig() {
  if (!LittleFS.exists(CONFIG_FILE)) {
    Serial.println(F("Config: /config.json not found, using defaults"));
    return false;
  }

  File file = LittleFS.open(CONFIG_FILE, "r");

  if (!file) {
    Serial.println(F("Config: failed to open /config.json"));
    return false;
  }

  String json = file.readString();
  file.close();

  // Read old numeric fields first so version 1.71 configurations can be migrated.
  configTimezone = (int8_t)readJsonInt(json, "timezone", configTimezone);
  configTimezoneMinutes = (int8_t)readJsonInt(json, "timezone_minutes", configTimezoneMinutes);
  configDST = readJsonUInt(json, "dst", configDST ? 1 : 0) != 0;

  String savedTimezoneIana = readJsonString(json, "timezone_iana", "");
  if (savedTimezoneIana.length() == 0) {
    // The factory default was UTC-7 without DST; map that to Arizona.
    // Preserve any other legacy offset exactly until the user selects a city.
    if (configTimezone == -7 && configTimezoneMinutes == 0 && !configDST) {
      configTimezoneIana = "America/Phoenix";
      Serial.println(F("Config: migrated legacy UTC-7/no-DST setting to America/Phoenix"));
    } else {
      configTimezoneIana = "Legacy";
      Serial.println(F("Config: preserving previous custom timezone offset; select an IANA zone to enable automatic DST"));
    }
  } else if (savedTimezoneIana == "Legacy" || isValidTimezoneIana(savedTimezoneIana)) {
    configTimezoneIana = savedTimezoneIana;
  } else {
    configTimezoneIana = "America/Phoenix";
    Serial.println(F("Config: unrecognized IANA timezone; using America/Phoenix"));
  }

  configHostname = readJsonString(json, "hostname", configHostname);
  configHostname.trim();
  if (!isValidHostname(configHostname)) configHostname = getDefaultHostname();
  configSpanishDays = readJsonUInt(json, "spanish_days", configSpanishDays ? 1 : 0) != 0;
  configNtpServer1 = readJsonString(json, "ntp_server1", configNtpServer1);
  configNtpServer2 = readJsonString(json, "ntp_server2", configNtpServer2);
  configNtpServer3 = readJsonString(json, "ntp_server3", configNtpServer3);

  configClockFormat = readJsonString(json, "clock_format", configClockFormat);
  configLeadingZero = readJsonString(json, "leading_zero", configLeadingZero);
  configShowAmPm = readJsonUInt(json, "show_ampm", configShowAmPm ? 1 : 0) != 0;
  configSpanishDays = readJsonUInt(json, "spanish_days", configSpanishDays ? 1 : 0) != 0;

  configNMA = readJsonString(json, "night_mode", configNMA);
  configNMABehavior = readJsonString(json, "night_behavior", configNMABehavior);
  configNMAStart = readJsonString(json, "night_start", configNMAStart);
  configNMAEnd = readJsonString(json, "night_end", configNMAEnd);

  configNtpSyncMinutes = readJsonUInt(json, "ntp_sync_minutes", configNtpSyncMinutes);
  // Zero is no longer a valid user setting; use a one-minute minimum.
  if (configNtpSyncMinutes < 1) configNtpSyncMinutes = 1;

  uint32_t savedRtcCorrectionThreshold =
      readJsonUInt(json, "rtc_correction_threshold_seconds", configRtcCorrectionThresholdSeconds);
  // Zero means rewrite the RTC at every successful NTP synchronization.
  if (savedRtcCorrectionThreshold > 10) savedRtcCorrectionThreshold = 10;
  configRtcCorrectionThresholdSeconds = (uint8_t)savedRtcCorrectionThreshold;

  configBrightness = readJsonUInt(json, "brightness", configBrightness);
  configNMABrightness = readJsonInt(json, "night_brightness", configNMABrightness);
  configNMBTimeout = readJsonUInt(json, "manual_night_timeout", configNMBTimeout);

  configNMABrightness = constrain(configNMABrightness, 0, 7);
  configNMBBrightness = constrain(configNMBBrightness, 0, 7);

  if (configNMBTimeout < 1)
  {
    configNMBTimeout = 24;
  }

  if (configNMBTimeout > 168)
  {
    configNMBTimeout = 168;
  }

  configNMBGpio0 = readJsonUInt(json, "gpio0_override_enable", configNMBGpio0 ? 1 : 0) != 0;

  configNMBBrightness = readJsonUInt(json, "manual_dim_brightness", configNMBBrightness);

  configNMABrightness = constrain(configNMABrightness, 0, 7);
  configNMBBrightness = constrain(configNMBBrightness, 0, 7);


  configModeEnabled[0] = readJsonUInt(json, "mode_time", 1) != 0;
  configModeEnabled[1] = readJsonUInt(json, "mode_day", 1) != 0;
  configModeEnabled[2] = readJsonUInt(json, "mode_date", 1) != 0;
  configModeEnabled[3] = readJsonUInt(json, "mode_temp", 1) != 0;
  configModeEnabled[4] = readJsonUInt(json, "mode_hum", 1) != 0;

  configTimeDuration =
    readJsonUInt(json, "time_duration", configTimeDuration);

  configDayDuration =
    readJsonUInt(json, "day_duration", configDayDuration);

  configDateDuration =
    readJsonUInt(json, "date_duration", configDateDuration);

  configTempDuration =
    readJsonUInt(json, "temp_duration", configTempDuration);

  configHumDuration =
    readJsonUInt(json, "hum_duration", configHumDuration);

  bool anyModeEnabled = false;

  for (uint8_t i = 0; i < 5; i++) {
    if (configModeEnabled[i]) {
      anyModeEnabled = true;
      break;
    }
  }

  if (!anyModeEnabled) {
    configModeEnabled[0] = true;
  }

  Serial.println(F("Config: /config.json loaded"));
  return true;
}


void loadHeapStatistics() {

  if (!LittleFS.exists(HEAP_STATS_FILE)) {

    Serial.println(F("Heap: /heap.json not found"));

    return;

  }

  File file = LittleFS.open(HEAP_STATS_FILE, "r");

  if (!file) {

    Serial.println(F("Heap: failed to open /heap.json"));

    return;

  }

  String json = file.readString();

  file.close();

  savedLowestFreeHeap = readJsonUInt(json, "lowest_heap", 0);

  if (savedLowestFreeHeap > 0) {

    lowestFreeHeap = savedLowestFreeHeap;

  }

  Serial.print(F("Heap: restored lowest = "));

  Serial.println(savedLowestFreeHeap);

}

bool saveConfig() {
  File file = LittleFS.open(CONFIG_FILE, "w");

  if (!file) {
    Serial.println(F("Config: failed to open /config.json for writing"));
    return false;
  }

  file.println(F("{"));

  file.print(F("  \"timezone_iana\": \""));
  file.print(configTimezoneIana);
  file.println(F("\","));

  // Keep legacy values in the JSON for safe downgrade/migration compatibility.
  file.print(F("  \"timezone\": "));
  file.print(configTimezone);
  file.println(F(","));

  file.print(F("  \"timezone_minutes\": "));
  file.print(configTimezoneMinutes);
  file.println(F(","));

  file.print(F("  \"dst\": "));
  file.print(configDST ? 1 : 0);
  file.println(F(","));

  file.print(F("  \"hostname\": \""));
  file.print(configHostname);
  file.println(F("\","));

  file.print(F("  \"ntp_server1\": \""));
  file.print(configNtpServer1);
  file.println(F("\","));

  file.print(F("  \"ntp_server2\": \""));
  file.print(configNtpServer2);
  file.println(F("\","));

  file.print(F("  \"ntp_server3\": \""));
  file.print(configNtpServer3);
  file.println(F("\","));

  file.print(F("  \"clock_format\": \""));
  file.print(configClockFormat);
  file.println(F("\","));

  file.print(F("  \"leading_zero\": \""));
  file.print(configLeadingZero);
  file.println(F("\","));

  file.print(F("  \"night_mode\": \""));
  file.print(configNMA);
  file.println(F("\","));

  file.print(F("  \"night_behavior\": \""));
  file.print(configNMABehavior);
  file.println(F("\","));

  file.print(F("  \"night_start\": \""));
  file.print(configNMAStart);
  file.println(F("\","));

  file.print(F("  \"night_end\": \""));
  file.print(configNMAEnd);
  file.println(F("\","));

  file.print(F("  \"night_brightness\": "));
  file.print(configNMABrightness);
  file.println(F(","));

  file.print(F("  \"manual_night_timeout\": "));
  file.print(configNMBTimeout);
  file.println(F(","));

  file.print(F("  \"gpio0_override_enable\": "));
  file.print(configNMBGpio0 ? 1 : 0);
  file.println(F(","));

  file.print(F("  \"manual_dim_brightness\": "));
  file.print(configNMBBrightness);
  file.println(F(","));

  file.print(F("  \"show_ampm\": "));
  file.print(configShowAmPm ? 1 : 0);
  file.println(F(","));

  file.print(F("  \"spanish_days\": "));
  file.print(configSpanishDays ? 1 : 0);
  file.println(F(","));

  file.print(F("  \"ntp_sync_minutes\": "));
  file.print(configNtpSyncMinutes);
  file.println(F(","));

  file.print(F("  \"rtc_correction_threshold_seconds\": "));
  file.print(configRtcCorrectionThresholdSeconds);
  file.println(F(","));

  file.print(F("  \"brightness\": "));
  file.print(configBrightness);
  file.println(F(","));

  file.print(F("  \"mode_time\": "));
  file.print(configModeEnabled[0] ? 1 : 0);
  file.println(F(","));

  file.print(F("  \"mode_day\": "));
  file.print(configModeEnabled[1] ? 1 : 0);
  file.println(F(","));

  file.print(F("  \"mode_date\": "));
  file.print(configModeEnabled[2] ? 1 : 0);
  file.println(F(","));

  file.print(F("  \"mode_temp\": "));
  file.print(configModeEnabled[3] ? 1 : 0);
  file.println(F(","));

  file.print(F("  \"mode_hum\": "));
  file.print(configModeEnabled[4] ? 1 : 0);
  file.println(F(","));

  file.print(F("  \"time_duration\": "));
  file.print(configTimeDuration);
  file.println(F(","));

  file.print(F("  \"day_duration\": "));
  file.print(configDayDuration);
  file.println(F(","));

  file.print(F("  \"date_duration\": "));
  file.print(configDateDuration);
  file.println(F(","));

  file.print(F("  \"temp_duration\": "));
  file.print(configTempDuration);
  file.println(F(","));

  file.print(F("  \"hum_duration\": "));
  file.println(configHumDuration);

  file.println(F("}"));
  file.close();

  Serial.println(F("Config: /config.json saved"));
  return true;
}

void saveHeapStatistics() {
  File file = LittleFS.open(HEAP_STATS_FILE, "w");

  if (!file) {
    Serial.println(F("Heap: failed to open /heap.json"));
    return;
  }

  file.println(F("{"));

  file.print(F("  \"lowest_heap\": "));
  file.print(lowestFreeHeap);

  file.println();

  file.println(F("}"));

  file.close();

  savedLowestFreeHeap = lowestFreeHeap;

  Serial.print(F("Heap: lowest heap saved = "));
  Serial.println(lowestFreeHeap);
}

// Webpage design
String htmlHeader(const String& title) {
  String page;

  page += F("<!DOCTYPE html><html><head>");
  page += F("<meta name='viewport' content='width=device-width, initial-scale=1'>");

  page += F("<title>");
  page += title;
  page += F("</title>");

  page += F("<style>");

  page += F(
    "table {"
    "border-collapse: collapse;"
    "width: 450px;"
    "max-width: 100%;"
    "margin-top: 15px;"
    "table-layout: fixed;"
    "background: #37474F;"
    "}"

    "th {"
    "text-align: left;"
    "padding: 10px;"
    "background: #455A64;"
    "}"

    "td {"
    "padding: 10px;"
    "border-bottom: 1px solid #607D8B;"
    "vertical-align: middle;"
    "}"

    "th:nth-child(1), td:nth-child(1) {"
    "width: 45%;"
    "}"

    "th:nth-child(2), td:nth-child(2) {"
    "width: 20%;"
    "text-align: center;"
    "}"

    "th:nth-child(3), td:nth-child(3) {"
    "width: 35%;"
    "}"

    "input[type='checkbox'] {"
    "transform: scale(1.25);"
    "}"

    "table input[type='number'] {"
    "width: 70px;"
    "padding: 6px;"
    "text-align: center;"
    "}"

  );

  page += F(
    ".inline-row{"
    "display:flex;"
    "justify-content:center;"
    "align-items:center;"
    "gap:12px;"
    "}");

  page += F(
    "input[type=time]{"
    "width:120px;"
    "padding:8px;"
    "font-size:16px;"
    "}");

  page += F(
    "body{"
    "background-color:#263238;"
    "color:white;"
    "font-family:Arial,sans-serif;"
    "margin:24px;"
    "max-width:650px;"
    "line-height:1.5;"
    "}"

    "h1{"
    "font-size:22px;"
    "color:#ECEFF1;"
    "}"

    "h2{"
    "font-size:18px;"
    "margin:22px 0 6px;"
    "}"

    "label{"
    "display:block;"
    "margin-top:10px;"
    "font-weight:bold;"
    "}"

    "input[type=text], input[type=number], input[type=search], select{"
    "box-sizing:border-box;"
    "width:100%;"
    "padding:8px;"
    "font-size:16px;"
    "}"

    "input[type=checkbox]{"
    "width:auto;"
    "margin-right:8px;"
    "}"

    "button{"
    "margin-top:22px;"
    "padding:10px 20px;"
    "font-size:16px;"
    "background:#0288D1;"
    "color:white;"
    "border:none;"
    "border-radius:6px;"
    "}"
    
  
  ".button-row{"
  "display:flex;"
  "gap:12px;"
  "margin-top:22px;"
  "}"

  ".button-row button{"
  "flex:1;"
  "}"

  ".save-btn{"
  "background:#43A047;"
  "}"

  ".firmware-row{"
  "display:flex;"
  "gap:12px;"
  "justify-content:center;"
  "margin-top:12px;"
  "}"

  ".firmware-row button{"
  "width:100%;"
  "}"

  ".config-row{"
  "display:flex;"
  "justify-content:center;"
  "margin-top:12px;"
  "}"

  ".config-row button{"
  "width:100%;"
  "}"

  ".button-row form{"
  "flex:1;"
  "}"

  ".button-row button{"
  "width:100%;"
  "}"

    ".note{"
    "font-size:13px;"
    "color:#B0BEC5;"
    "}"

    "a{"
    "color:#80DEEA;"
    "font-weight:bold;"
    "}"

    ".box{"
    "background:#37474F;"
    "padding:14px;"
    "border-radius:8px;"
    "margin-bottom:15px;"
    "}"

    "pre{"
    "font-size:16px;"
    "background:transparent;"
    "color:white;"
    "padding:0;"
    "margin:0;"
    "}");

  page += F("</style>");

  page += F("</head><body>");

  return page;
}

void handleConfigPage() {
  if (!requireWebAuthentication()) return;
  String page;
  page.reserve(9500);  // Search-only timezone control; no 90-entry quick-pick HTML list is generated

  page += htmlHeader("Matrix Clock Configuration");

  page += F("<h1 style='text-align:center;'>ESP8266 RTC/NTP MATRIX CLOCK</h1>");

  page += F("<h2>WI-FI SETUP ACCESS POINT</h2>"
            "<label>AP password</label>"
            "<div class='note'>Use this password when connecting directly to the clock's Wi-Fi setup network.</div>"
            "<div style='display:flex;gap:8px;align-items:center;'>"
            "<input id='wifiApPassword' type='password' readonly style='flex:1;letter-spacing:2px;' value='");
  page += wifiPortalPassword;
  page += F("'>"
            "<button type='button' style='margin-top:10px;' "
            "onclick=\"var p=document.getElementById('wifiApPassword');"
            "if(p.type==='password'){p.type='text';this.textContent='Hide';}"
            "else{p.type='password';this.textContent='Show';}\">Show</button>"
            "</div>");

  page += F("<form method='POST' action='/save'>");
  appendCsrfTokenField(page);
  page += F("<h2>NETWORK</h2>"
            "<label>Device hostname</label>"
            "<input type='text' name='hostname' maxlength='32' pattern='[A-Za-z0-9]([A-Za-z0-9-]{0,30}[A-Za-z0-9])?' value='");
  page += configHostname;
  page += F("'>"
            "<div class='note'>Default: MatrixClock- plus the last 6 hexadecimal characters of this device's MAC address. Use letters, numbers, and hyphens only. Leave blank to restore the MAC-based default. After saving, access the clock at http://hostname.local:8080/ when mDNS is supported on your network.</div>"
            "<h2>TIMEZONE</h2>"
            "<input type='hidden' id='timezone_iana' name='timezone_iana' value='");
  page += configTimezoneIana;
  page += F("'>"
            "<div class='box'>"
            "<label for='timezoneSearch'>Search all 418 geographic timezone locations (Default is America/Phoenix, MST7, UTC-7)</label>"
            "<input id='timezoneSearch' type='search' maxlength='32' autocomplete='off' "
            "placeholder='e.g. Tokyo, Buenos Aires, America/Indiana'>"
            "<div id='timezoneSearchStatus' class='note'>Enter at least 2 characters. Search by city/region text or IANA identifier, then select a result.</div>"
            "<div id='timezoneSearchResults' style='max-height:220px;overflow-y:auto;margin:6px 0 12px;'></div>"
            "<div class='note'>Search accesses 418 geographic IANA identifiers plus Etc/UTC. Current/future local-time and daylight-saving rules are based on the embedded IANA-derived rules. NTP and RTC measurements remain in UTC.</div>"
            "</div>"
            "<div id='timezoneSelected' class='box' style='background:#263238;border-left:4px solid #80DEEA;border-right:4px solid #80DEEA;padding:12px 14px;margin-top:0;font-size:14px;font-weight:600;'>");
  if (configTimezoneIana == "Legacy") {
    page += F("Timezone in use: previous custom UTC offset. Choose an IANA location to enable automatic timezone rules.");
  } else {
    page += F("Timezone in use: ");
    page += configTimezoneIana;
  }
  page += F("</div><script src='/timezone-search.js' defer></script>");

  page += F("<h2>NTP SERVERS</h2>"
            "<label>NTP Server 1</label>"
            "<input type='text' name='ntp1' value='");

  page += configNtpServer1;
  page += F("'>"
            "<label>NTP Server 2</label>"
            "<input type='text' name='ntp2' value='");

  page += configNtpServer2;
  page += F("'>"
            "<label>NTP Server 3</label>"
            "<input type='text' name='ntp3' value='");

  page += configNtpServer3;
  
  page += F("'>");
  
  page += F("<h2>NTP SYNC</h2>"
          "<label>NTP sync interval (minutes)</label>"
          "<input type='number' min='1' name='ntpminutes' value='");

  page += String(configNtpSyncMinutes);

  page += F("'>");

  page += F("<h2>DISPLAY</h2>"
            "<label>Clock brightness (0-15)</label>"
            "<input type='number' min='0' max='15' name='brightness' value='");

  page += String(configBrightness);
  page += F("'>");

  page += F("<label>Clock Format</label>");
  page += F("<select name='clock_format'>");

  if (configClockFormat == "24") {
    page += F("<option value='12'>12 Hour</option>");
    page += F("<option value='24' selected>24 Hour</option>");
  } else {
    page += F("<option value='12' selected>12 Hour</option>");
    page += F("<option value='24'>24 Hour</option>");
  }

  page += F("</select><br>");

  page += F("<label>Leading Zero</label>");
  page += F("<select name='leading_zero'>");

  if (configLeadingZero == "ON") {
  page += F("<option value='ON' selected>ON</option>");
  page += F("<option value='OFF'>OFF</option>");
  } else {
  page += F("<option value='ON'>ON</option>");
  page += F("<option value='OFF' selected>OFF</option>");
  }
  page += F("</select><br>");


  // Day name language
  page += F("<label>Day Language / Lenguaje (dias)</label>");
  page += F("<select name='spanish_days'>");

  if (configSpanishDays) {
  page += F("<option value='0'>English</option>");
  page += F("<option value='1' selected>Espa&ntilde;ol</option>");
  } else {
  page += F("<option value='0' selected>English</option>");
  page += F("<option value='1'>Espa&ntilde;ol</option>");
  }

  page += F("</select><br>");

  // AM/PM display option
  page += F("<label>Show AM/PM Indicator</label>");

  page += F("<input type='checkbox' name='show_ampm' value='1' ");

  if (configShowAmPm) {
  page += F("checked");
  }

  page += F("><br>");

  page += F("<h3>NIGHT MODE</h3>");

  page += F("<label>Night Mode (Auto)</label>");
  page += F("<select name='night_mode'>");

  if (configNMA == "ON") {
    page += F("<option value='OFF'>OFF</option>");
    page += F("<option value='ON' selected>ON</option>");
  } else {
    page += F("<option value='OFF' selected>OFF</option>");
    page += F("<option value='ON'>ON</option>");
  }

  page += F("</select><br><br>");


  page += F("<label>Night Behavior</label>");
  page += F("<select name='night_behavior'>");

  if (configNMABehavior == "DIM") {
    page += F("<option value='OFF'>DISPLAY OFF</option>");
    page += F("<option value='DIM' selected>DIM</option>");
  } else {
    page += F("<option value='OFF' selected>DISPLAY OFF</option>");
    page += F("<option value='DIM'>DIM</option>");
  }

  page += F("</select><br><br>");


  page += F("<div class='inline-row'>");

  page += F("<label>Night Start:</label>");
  page += F("<input type='time' name='night_start' value='");
  page += configNMAStart;
  page += F("'>");

  page += F("<label>Night End:</label>");
page += F("<input type='time' name='night_end' value='");
page += configNMAEnd;
page += F("'>");

page += F("</div>");


page += F("<label>Night Dim Brightness (0-7)</label>");
page += F("<input type='number' name='night_brightness' min='0' max='7' value='");
page += String(configNMABrightness);
page += F("'><br>");

page += F("<div class='note'>Normal operating brightness takes precedence</div>");

page += F("<label style='margin-top:30px; display:block;'>Night Mode (Manual)</label>");
// GPIO0 Manual Override Feature
page += F("<select name='gpio0_override_enable'>");

if (configNMBGpio0) {
  page += F("<option value='ON' selected>ON</option>");
  page += F("<option value='OFF'>OFF</option>");
} else {
  page += F("<option value='ON'>ON</option>");
  page += F("<option value='OFF' selected>OFF</option>");
}

page += F("</select><br>");

page += F("<div class='note'>Button control (Download button in most units). Press the download button 2 times rapidly for DIM mode, and 3 times for DARK mode. Pressing and holding the same button for 5 seconds exits either mode.</div>");


// Manual dim brightness
page += F("<label>Manual Dim Brightness (0-7)</label>");
page += F("<input type='number' name='manual_dim_brightness' min='0' max='7' value='");
page += String(configNMBBrightness);
page += F("'><br>");

page += F("<div class='note'>Normal operating brightness takes precedence</div>");

page += F("<label>Manual Night Duration (hours)</label>");
page += F("<input type='number' name='manual_night_timeout' min='1' max='168' value='");
page += String(configNMBTimeout);
page += F("'>");

page += F("<div class='note'>min = 1, max = 168, default = 24 hours</div><br>");

  page += F("<h3>DISPLAY MODES</h3>");

  page += F(
    "<table>"
    "<tr>"
    "<th>Mode</th>"
    "<th>Enabled</th>"
    "<th>Duration (sec)</th>"
    "</tr>");

  page += F("<tr><td>Time</td><td>"
            "<input type='checkbox' name='mode_time' value='1'");
  if (configModeEnabled[0]) {
    page += F(" checked");
  }
  page += F("></td><td>"
            "<input type='number' min='1' max='3600' "
            "name='time_duration' value='");

  page += String(configTimeDuration);

  page += F("'></td></tr>");



  page += F("<tr><td>Day</td><td>"
            "<input type='checkbox' name='mode_day' value='1'");
  if (configModeEnabled[1]) {
    page += F(" checked");
  }
  page += F("></td><td>"
            "<input type='number' min='1' max='3600' "
            "name='day_duration' value='");

  page += String(configDayDuration);

  page += F("'></td></tr>");



  page += F("<tr><td>Date</td><td>"
            "<input type='checkbox' name='mode_date' value='1'");
  if (configModeEnabled[2]) {
    page += F(" checked");
  }
  page += F("></td><td>"
            "<input type='number' min='1' max='3600' "
            "name='date_duration' value='");

  page += String(configDateDuration);

  page += F("'></td></tr>");



  page += F("<tr><td>Temperature</td><td>"
            "<input type='checkbox' name='mode_temp' value='1'");
  if (configModeEnabled[3]) {
    page += F(" checked");
  }
  page += F("></td><td>"
            "<input type='number' min='1' max='3600' "
            "name='temp_duration' value='");

  page += String(configTempDuration);

  page += F("'></td></tr>");



  page += F("<tr><td>Humidity</td><td>"
            "<input type='checkbox' name='mode_hum' value='1'");
  if (configModeEnabled[4]) {
    page += F(" checked");
  }
  page += F("></td><td>"
            "<input type='number' min='1' max='3600' "
            "name='hum_duration' value='");

  page += String(configHumDuration);

  page += F("'></td></tr>"
            "</table>");

page += F(
"<div class='button-row'>"
"<button class='save-btn' type='submit'>SAVE & REBOOT</button>"
"</div></form>"

"<div class='button-row'>"
"<form action='/status' method='get' style='flex:1;'>"
"<button type='submit'>STATUS PAGE</button>"
"</form>"
"</div>"

"<div class='firmware-row'>"
"<form action='/update' method='get' style='flex:1;'>"
"<button type='submit'>FIRMWARE UPDATE PAGE</button>"
"</form>"

"<form action='/advanced-status' method='get' style='flex:1;'>"
"<button type='submit'>ADVANCED STATUS</button>"
"</form>"
"</div>"
);

  addWebSecurityResponseHeaders();
  server.send(200, "text/html", page);
}

// Return up to 18 matching IANA identifiers as newline-separated text.
// Search runs over the PROGMEM catalog and copies only one 32-byte record
// at a time; no 400-entry String/vector is built in heap.
void handleTimezoneSearch() {
  if (!requireWebAuthentication()) return;

  String requested = server.arg("q");
  requested.trim();
  if (requested.length() < 2 || requested.length() > 32) {
    addWebSecurityResponseHeaders();
    String emptyResponse;
    server.send(200, "text/plain; charset=utf-8", emptyResponse);
    return;
  }

  char query[33];
  requested.toCharArray(query, sizeof(query));
  for (size_t i = 0; query[i] != '\0'; ++i) {
    if (query[i] == ' ') query[i] = '_';
    query[i] = timezoneSearchLower(query[i]);
  }

  char response[640];
  size_t used = 0;
  uint8_t matches = 0;
  IanaTimezoneRecord record;
  for (size_t i = 0; i < IANA_TIMEZONE_COUNT && matches < 18; ++i) {
    if (!readIanaTimezoneRecord(i, &record)) continue;
    if (!timezoneIdContainsQuery(record.id, query)) continue;

    int written = snprintf(response + used, sizeof(response) - used, "%s\n", record.id);
    if (written <= 0 || (size_t)written >= sizeof(response) - used) break;
    used += (size_t)written;
    ++matches;
  }
  if (used > 0 && response[used - 1] == '\n') response[used - 1] = '\0';
  else response[0] = '\0';

  addWebSecurityResponseHeaders();
  String responseBody(response);
  server.send(200, "text/plain; charset=utf-8", responseBody);
}

static const char TIMEZONE_SEARCH_JS[] PROGMEM = R"tzjs(
(function(){
  var input=document.getElementById('timezoneSearch');
  var results=document.getElementById('timezoneSearchResults');
  var status=document.getElementById('timezoneSearchStatus');
  var selectedInput=document.getElementById('timezone_iana');
  var selectedLabel=document.getElementById('timezoneSelected');
  if(!input||!results||!status||!selectedInput||!selectedLabel)return;
  var timer=0, sequence=0;
  function clearResults(){while(results.firstChild)results.removeChild(results.firstChild);}
  function chooseZone(id){
    selectedInput.value=id;
    selectedLabel.textContent='Timezone selected (pending save): '+id;
    input.value=id;
    clearResults();
    status.textContent='Selected '+id+'. Save & reboot to apply it.';
  }
  function runSearch(){
    var q=input.value.replace(/^\s+|\s+$/g,'');
    clearResults();
    if(q.length<2){status.textContent='Enter at least 2 characters to search all IANA locations.';return;}
    var requestId=++sequence;
    var xhr=new XMLHttpRequest();
    xhr.open('GET','/timezone-search?q='+encodeURIComponent(q),true);
    xhr.onreadystatechange=function(){
      if(xhr.readyState!==4||requestId!==sequence)return;
      clearResults();
      if(xhr.status!==200){status.textContent='Timezone search failed ('+xhr.status+'). Check the connection and authentication.';return;}
      var ids=xhr.responseText?xhr.responseText.split(/\r?\n/):[];
      if(!ids.length){status.textContent='No matching IANA locations. Try a city or a more specific identifier.';return;}
      for(var i=0;i<ids.length;i++){
        if(!ids[i])continue;
        (function(id){
          var button=document.createElement('button');
          button.type='button';
          button.style.display='block';
          button.style.width='100%';
          button.style.textAlign='left';
          button.style.margin='4px 0';
          button.style.padding='8px';
          button.textContent=id.replace(/_/g,' ').replace(/\//g,' / ')+'  ['+id+']';
          button.addEventListener('click',function(){chooseZone(id);});
          results.appendChild(button);
        })(ids[i]);
      }
      status.textContent=ids.length===18?'Showing first 18 matches. Add characters to narrow the search.':'Found '+ids.length+' matching IANA locations. Select one to use it.';
    };
    xhr.send(null);
  }
  input.addEventListener('input',function(){
    if(timer)clearTimeout(timer);
    timer=setTimeout(runSearch,250);
  });
  if(selectedInput.value==='Legacy'){
    selectedLabel.textContent='Timezone in use: previous custom UTC offset. Choose an IANA location to enable automatic timezone rules.';
  }else{
    selectedLabel.textContent='Timezone in use: '+selectedInput.value;
  }
})();
)tzjs";

void handleTimezoneSearchScript() {
  if (!requireWebAuthentication()) return;
  addWebSecurityResponseHeaders();
  server.send_P(200, PSTR("application/javascript; charset=utf-8"), TIMEZONE_SEARCH_JS);
}

void handleConfigSave() {
  if (!requireWebAuthentication()) return;
  if (!requirePostCsrfToken()) return;
  if (server.hasArg("hostname")) {
    String requestedHostname = server.arg("hostname");
    requestedHostname.trim();
    if (requestedHostname.length() == 0) requestedHostname = getDefaultHostname();
    if (!isValidHostname(requestedHostname)) {
      server.send(400, "text/plain",
                  "Invalid hostname. Use 1-32 letters, numbers, or hyphens; the first and last characters must be alphanumeric.");
      return;
    }
    configHostname = requestedHostname;
  }

  if (server.hasArg("timezone_iana")) {
    String requestedTimezone = server.arg("timezone_iana");
    requestedTimezone.trim();
    if (requestedTimezone != "Legacy" && !isValidTimezoneIana(requestedTimezone)) {
      server.send(400, "text/plain", "Invalid IANA timezone selection");
      return;
    }
    configTimezoneIana = requestedTimezone;
  }

  if (server.hasArg("ntp1"))
    configNtpServer1 = server.arg("ntp1");

  if (server.hasArg("ntp2"))
    configNtpServer2 = server.arg("ntp2");

  if (server.hasArg("ntp3"))
    configNtpServer3 = server.arg("ntp3");

  if (server.hasArg("ntpminutes")) {
    long value = server.arg("ntpminutes").toInt();
    configNtpSyncMinutes = (value >= 1) ? (uint32_t)value : 1;
  }

  if (server.hasArg("brightness")) {
    configBrightness = server.arg("brightness").toInt();

    if (configBrightness > 15) {
      configBrightness = 15;

      if (configBrightness < 0) {
        configBrightness = 0;
      }
    }

    P.setIntensity(configBrightness);
  }

  if (server.hasArg("night_brightness")) {
    configNMABrightness = server.arg("night_brightness").toInt();

    if (configNMABrightness > 15) {
      configNMABrightness = 15;
    }

    if (configNMABrightness < 0) {
      configNMABrightness = 0;
    }
  }

  if (server.hasArg("gpio0_override_enable")) {

  configNMBGpio0 =
      server.arg("gpio0_override_enable") == "ON";

}

if (server.hasArg("manual_dim_brightness")) {

  configNMBBrightness =
      server.arg("manual_dim_brightness").toInt();

}

if (server.hasArg("manual_night_timeout")) {

    configNMBTimeout =
        server.arg("manual_night_timeout").toInt();
}

  if (server.hasArg("clock_format")) {
    configClockFormat = server.arg("clock_format");
  }

  if (server.hasArg("leading_zero")) {
    configLeadingZero = server.arg("leading_zero");
  }
  
  configShowAmPm = server.hasArg("show_ampm");

  if (server.hasArg("spanish_days")) {
  configSpanishDays = server.arg("spanish_days") == "1";
  }

  updateDayNameLanguage();

  if (server.hasArg("night_mode")) {
    configNMA = server.arg("night_mode");
  }

  if (server.hasArg("night_behavior")) {
    configNMABehavior = server.arg("night_behavior");
  }

  if (server.hasArg("night_start")) {
    configNMAStart = server.arg("night_start");
  }

  if (server.hasArg("night_end")) {
    configNMAEnd = server.arg("night_end");
  }

  // Display mode selections
  configModeEnabled[0] = server.hasArg("mode_time");

  configModeEnabled[1] = server.hasArg("mode_day");

  configModeEnabled[2] = server.hasArg("mode_date");

  configModeEnabled[3] = server.hasArg("mode_temp");

  configModeEnabled[4] = server.hasArg("mode_hum");


  if (server.hasArg("time_duration")) {
    configTimeDuration = server.arg("time_duration").toInt();
  }

  if (server.hasArg("day_duration")) {
    configDayDuration = server.arg("day_duration").toInt();
  }

  if (server.hasArg("date_duration")) {
    configDateDuration = server.arg("date_duration").toInt();
  }

  if (server.hasArg("temp_duration")) {
    configTempDuration = server.arg("temp_duration").toInt();
  }

  if (server.hasArg("hum_duration")) {
    configHumDuration = server.arg("hum_duration").toInt();
  }

  // Make sure at least one display mode is active

  bool anyModeEnabled = false;

  for (uint8_t i = 0; i < 5; i++) {
    if (configModeEnabled[i]) {
      anyModeEnabled = true;
      break;
    }
  }

  if (!anyModeEnabled) {
    configModeEnabled[0] = true;  // Force Time mode
  }


  if (saveConfig()) {

    updateManualNightTimeout();
    NTP_SYNC_INTERVAL = configNtpSyncMinutes * 60000UL;

    Serial.print(F("NTP sync interval updated to: "));
    Serial.print(configNtpSyncMinutes);
    Serial.println(F(" minutes"));

    server.send(200, "text/html",
                "<html><head>"
                "<meta http-equiv='refresh' content='5;url=/'>"
                "</head><body>"
                "<h2>Configuration saved</h2>"
                "<p>Rebooting...</p>"
                "<p>Returning to configuration page...</p>"
                "</body></html>");

    delay(3000);

    ESP.restart();
  } else {
    server.send(500, "text/plain", "Failed to save configuration");
  }
}


unsigned long getModeDuration(uint8_t m) {
  switch (m) {
    case 0:
      return configTimeDuration * 1000UL;

    case 1:
      return configDayDuration * 1000UL;

    case 2:
      return configDateDuration * 1000UL;

    case 3:
      return configTempDuration * 1000UL;

    case 4:
      return configHumDuration * 1000UL;
  }

  return 3000UL;
}


// DHT11 Update
void updateDHT() {
  humid = dht11.readHumidity();
  tempC = dht11.readTemperature();

  if (!isnan(tempC)) {
    tempF = tempC * 9.0 / 5.0 + 32.0;
  } else {
    tempF = NAN;
  }

  if (isnan(humid) || isnan(tempC)) {
    Serial.println(F("DHT11 Read Failed"));
    return;
  }

  if (millis() - lastDhtRollingSample >= DHT_ROLLING_INTERVAL) {
    lastDhtRollingSample = millis();

    updateDht24HourRolling(tempF, humid);
  }

  bool newExtreme = false;

  if (isnan(minHumid) || isnan(maxHumid) || isnan(minTempF) || isnan(maxTempF))

  {
    DateTime currentTime = rtc.now();
    uint32_t currentEpoch = currentTime.unixtime();

    minHumid = humid;
    maxHumid = humid;

    minTempF = tempF;
    maxTempF = tempF;

    minHumidTime = currentEpoch;
    maxHumidTime = currentEpoch;

    minTempFTime = currentEpoch;
    maxTempFTime = currentEpoch;

    newExtreme = true;

  }

  else

  {
    DateTime currentTime = rtc.now();
    uint32_t currentEpoch = currentTime.unixtime();

    if (tempF < minTempF) {
      minTempF = tempF;
      minTempFTime = currentEpoch;
      newExtreme = true;
    }

    if (tempF > maxTempF) {
      maxTempF = tempF;
      maxTempFTime = currentEpoch;
      newExtreme = true;
    }

    if (humid < minHumid) {
      minHumid = humid;
      minHumidTime = currentEpoch;
      newExtreme = true;
    }

    if (humid > maxHumid) {
      maxHumid = humid;
      maxHumidTime = currentEpoch;
      newExtreme = true;
    }
  }

  if (newExtreme) {
    dhtLifetimeDirty = true;
  }

  Serial.println();
  Serial.println(F("================================"));
  Serial.println(F("          TEMPERATURE"));
  Serial.println(F("================================"));

  Serial.printf(
    "Temperature     = %6.1f F\n",
    tempF);

  Serial.printf(
    "Temperature     = %6.1f C\n",
    tempC);

  Serial.printf(
    "Humidity        = %6.1f %%\n",
    humid);

  Serial.println(F("--------------------------------"));
  Serial.println(F("    24-HOUR ROLLING LOW/HIGH"));
  Serial.println(F("--------------------------------"));

  Serial.printf("Temperature MIN = %.1f F\n", dht24HourMinTempF);

  Serial.printf("Temperature MAX = %.1f F\n", dht24HourMaxTempF);

  Serial.printf("Humidity MIN    = %.1f %%\n", dht24HourMinHumid);

  Serial.printf("Humidity MAX    = %.1f %%\n", dht24HourMaxHumid);

  Serial.println(F("--------------------------------"));
  Serial.println(F("    LIFETIME RECORD LOW/HIGH"));
  Serial.println(F("--------------------------------"));

  Serial.printf(
    "Temp MIN = %.1f F  %s\n",
    isnan(minTempF) ? 0.0 : minTempF,
    formatLocalEpochTime(minTempFTime).c_str());

  Serial.printf(
    "Temp MAX = %.1f F  %s\n",
    isnan(maxTempF) ? 0.0 : maxTempF,
    formatLocalEpochTime(maxTempFTime).c_str());

  Serial.printf(
    "Hum MIN  = %.1f %%  %s\n",
    isnan(minHumid) ? 0.0 : minHumid,
    formatLocalEpochTime(minHumidTime).c_str());

  Serial.printf(
    "Hum MAX  = %.1f %%  %s\n",
    isnan(maxHumid) ? 0.0 : maxHumid,
    formatLocalEpochTime(maxHumidTime).c_str());

  Serial.println(F("================================"));
}

// Valid RTC Time
bool rtcTimeIsValid(const DateTime& t) {
  if (t.year() < 2020)
    return false;

  if (t.year() > 2099)
    return false;

  if (t.month() < 1 || t.month() > 12)
    return false;

  if (t.day() < 1 || t.day() > 31)
    return false;

  if (t.hour() > 23)
    return false;

  if (t.minute() > 59)
    return false;

  if (t.second() > 59)
    return false;

  return true;
}

// Has Valid Time
bool hasValidTime() {
  if (rtcAvailable) {
    return rtcTimeIsValid(now);
  }

  if (ntpTimeValid) {
    return true;
  }

  return false;
}

// RTC I2C Connection Check
bool isRTCConnected() {
  Wire.beginTransmission(DS3231_ADDRESS);
  return (Wire.endTransmission() == 0);
}

// Read DS3231 Status Register
// Register 0x0F = Status Register
// Bit 7 = Oscillator Stop Flag
uint8_t readRTCStatus() {
  Wire.beginTransmission(DS3231_ADDRESS);
  Wire.write(0x0F);

  if (Wire.endTransmission(false) != 0) {
    return 0xFF;
  }

  Wire.requestFrom((uint8_t)DS3231_ADDRESS, (uint8_t)1);

  if (Wire.available() < 1) {
    return 0xFF;
  }

  return Wire.read();
}

// RTC OSF Check
bool rtcOSFSet() {
  uint8_t status = readRTCStatus();

  if (status == 0xFF) {
    return false;
  }

  return (status & 0x80);
}

// Clear RTC OSF
bool clearRTC_OSF() {
  uint8_t status = readRTCStatus();

  if (status == 0xFF) {
    Serial.println(F("RTC: unable to read status register"));
    return false;
  }

  status &= ~(0x80);

  Wire.beginTransmission(DS3231_ADDRESS);
  Wire.write(0x0F);
  Wire.write(status);

  if (Wire.endTransmission() != 0) {
    Serial.println(F("RTC: failed to clear OSF"));
    return false;
  }

  delay(2);

  uint8_t verify = readRTCStatus();

  if (verify == 0xFF) {
    Serial.println(F("RTC: OSF verification failed"));
    return false;
  }

  if (verify & 0x80) {
    Serial.println(F("RTC: OSF still SET"));
    return false;
  }

  Serial.println(F("RTC: OSF cleared"));
  rtcOSFWarned = false;

  return true;
}

// Stop NTP Client
void stopNtpClient() {
  ntpUdp.stop();
}

// Get Current NTP Server
const char* getCurrentNtpServer() {
  switch (ntpServerIndex) {
    case 0:
      return ntpServer1;
    case 1:
      return ntpServer2;
    case 2:
      return ntpServer3;
  }

  return ntpServer1;
}

// Convert NTP Timestamp To Unix Epoch
double ntpTimestampToUnix(
  const uint8_t* packet,
  uint8_t offset,
  uint32_t* fractionOut = nullptr) {
  uint32_t secondsSince1900 =
    ((uint32_t)packet[offset] << 24)
    | ((uint32_t)packet[offset + 1] << 16)
    | ((uint32_t)packet[offset + 2] << 8)
    | ((uint32_t)packet[offset + 3]);

  uint32_t fraction =
    ((uint32_t)packet[offset + 4] << 24)
    | ((uint32_t)packet[offset + 5] << 16)
    | ((uint32_t)packet[offset + 6] << 8)
    | ((uint32_t)packet[offset + 7]);

  if (fractionOut != nullptr) {
    *fractionOut = fraction;
  }

  if (secondsSince1900 < 2208988800UL) {
    return 0.0;
  }

  return (double)(secondsSince1900 - 2208988800UL)
         + ((double)fraction / 4294967296.0);
}

// Build an NTP timestamp in network byte order.
void writeNtpTimestamp(uint8_t *destination, double unixEpoch) {
  if (!destination || !isfinite(unixEpoch) || unixEpoch <= 0.0) return;
  double wholeSecondsDouble = floor(unixEpoch);
  uint64_t ntpSeconds64 = (uint64_t)wholeSecondsDouble + 2208988800ULL;
  double fractionDouble = unixEpoch - wholeSecondsDouble;
  if (fractionDouble < 0.0) fractionDouble = 0.0;
  if (fractionDouble >= 1.0) fractionDouble = 0.999999999;
  uint32_t fraction = (uint32_t)(fractionDouble * 4294967296.0);
  uint32_t seconds = (uint32_t)ntpSeconds64;
  destination[0] = (uint8_t)(seconds >> 24);
  destination[1] = (uint8_t)(seconds >> 16);
  destination[2] = (uint8_t)(seconds >> 8);
  destination[3] = (uint8_t)seconds;
  destination[4] = (uint8_t)(fraction >> 24);
  destination[5] = (uint8_t)(fraction >> 16);
  destination[6] = (uint8_t)(fraction >> 8);
  destination[7] = (uint8_t)fraction;
}

bool ntpTimestampBytesAreNonzero(const uint8_t *bytes) {
  if (!bytes) return false;
  for (uint8_t i = 0; i < 8; i++) {
    if (bytes[i] != 0) return true;
  }
  return false;
}

const char *getNtpServerHost(uint8_t serverIndex) {
  switch (serverIndex) {
    case 0: return ntpServer1;
    case 1: return ntpServer2;
    case 2: return ntpServer3;
    default: return "";
  }
}

// A slot is configured only when it contains at least one non-whitespace
// character. This prevents blank or whitespace-only web fields from entering
// provider classification, failover selection, or recovery probes.
bool ntpServerSlotConfigured(uint8_t serverIndex) {
  if (serverIndex >= NTP_SERVER_COUNT) return false;
  const char *hostname = getNtpServerHost(serverIndex);
  if (!hostname) return false;

  while (*hostname == ' ' || *hostname == '\t' ||
         *hostname == '\r' || *hostname == '\n') {
    hostname++;
  }
  if (*hostname == '\0') return false;

  for (const char *p = hostname; *p; p++) {
    if (*p != ' ' && *p != '\t' && *p != '\r' && *p != '\n') {
      return true;
    }
  }
  return false;
}

bool anyNtpServerConfigured() {
  for (uint8_t i = 0; i < NTP_SERVER_COUNT; i++) {
    if (ntpServerSlotConfigured(i)) return true;
  }
  return false;
}

bool ntpHostEqualsOrSubdomainOf(const char *hostname, const char *domain) {
  if (!hostname || !domain || !*hostname || !*domain) return false;

  while (*hostname == ' ' || *hostname == '\t') hostname++;
  size_t hostLength = strlen(hostname);
  while (hostLength > 0 && (hostname[hostLength - 1] == ' ' ||
         hostname[hostLength - 1] == '\t' || hostname[hostLength - 1] == '.')) {
    hostLength--;
  }

  size_t domainLength = strlen(domain);
  if (hostLength < domainLength) return false;
  size_t offset = hostLength - domainLength;
  if (offset > 0 && hostname[offset - 1] != '.') return false;

  for (size_t i = 0; i < domainLength; i++) {
    char a = hostname[offset + i];
    char b = domain[i];
    if (a >= 'A' && a <= 'Z') a = (char)(a - 'A' + 'a');
    if (b >= 'A' && b <= 'Z') b = (char)(b - 'A' + 'a');
    if (a != b) return false;
  }
  return true;
}

bool ntpHostIsPrivateIpv4(const char *hostname) {
  if (!hostname) return false;
  while (*hostname == ' ' || *hostname == '\t') hostname++;
  unsigned int octet[4] = {0, 0, 0, 0};
  const char *p = hostname;
  for (uint8_t i = 0; i < 4; i++) {
    if (*p < '0' || *p > '9') return false;
    unsigned int value = 0;
    while (*p >= '0' && *p <= '9') {
      value = value * 10U + (unsigned int)(*p - '0');
      if (value > 255U) return false;
      p++;
    }
    octet[i] = value;
    if (i < 3) {
      if (*p != '.') return false;
      p++;
    }
  }
  while (*p == ' ' || *p == '\t') p++;
  if (*p != '\0') return false;

  return octet[0] == 10U ||
         (octet[0] == 172U && octet[1] >= 16U && octet[1] <= 31U) ||
         (octet[0] == 192U && octet[1] == 168U) ||
         octet[0] == 127U ||
         (octet[0] == 169U && octet[1] == 254U);
}

NtpProviderPolicy classifyNtpProvider(uint8_t serverIndex) {
  const char *hostname = getNtpServerHost(serverIndex);
  if (!ntpServerSlotConfigured(serverIndex)) return NTP_PROVIDER_UNKNOWN_PUBLIC;

  // Private/local endpoints are not public-provider services.
  if (ntpHostIsPrivateIpv4(hostname) ||
      ntpHostEqualsOrSubdomainOf(hostname, "localhost") ||
      ntpHostEqualsOrSubdomainOf(hostname, "local") ||
      ntpHostEqualsOrSubdomainOf(hostname, "lan") ||
      ntpHostEqualsOrSubdomainOf(hostname, "home.arpa")) {
    return NTP_PROVIDER_LOCAL;
  }

  if (ntpHostEqualsOrSubdomainOf(hostname, "pool.ntp.org"))
    return NTP_PROVIDER_POOL;
  if (ntpHostEqualsOrSubdomainOf(hostname, "nist.gov"))
    return NTP_PROVIDER_NIST;
  if (ntpHostEqualsOrSubdomainOf(hostname, "time.cloudflare.com"))
    return NTP_PROVIDER_CLOUDFLARE;

  return NTP_PROVIDER_UNKNOWN_PUBLIC;
}

uint32_t calculateNtpServerInterval(uint8_t serverIndex) {
  if (serverIndex >= NTP_SERVER_COUNT || !ntpServerSlotConfigured(serverIndex)) return 0;

  NtpProviderPolicy policy = classifyNtpProvider(serverIndex);
  uint32_t configuredInterval = NTP_UNKNOWN_PUBLIC_MIN_INTERVAL_MS;
  switch (policy) {
    case NTP_PROVIDER_LOCAL:
      configuredInterval = NTP_LOCAL_MIN_INTERVAL_MS;
      break;
    case NTP_PROVIDER_NIST:
      configuredInterval = NTP_NIST_MIN_INTERVAL_MS;
      break;
    case NTP_PROVIDER_CLOUDFLARE:
      configuredInterval = NTP_CLOUDFLARE_MIN_INTERVAL_MS;
      break;
    case NTP_PROVIDER_POOL:
      configuredInterval = NTP_POOL_MIN_INTERVAL_MS;
      configuredInterval += (uint32_t)random(0, NTP_UNKNOWN_JITTER_MAX_SECONDS + 1UL) * 1000UL;
      break;
    case NTP_PROVIDER_UNKNOWN_PUBLIC:
    default:
      configuredInterval = NTP_UNKNOWN_PUBLIC_MIN_INTERVAL_MS;
      configuredInterval += (uint32_t)random(0, NTP_UNKNOWN_JITTER_MAX_SECONDS + 1UL) * 1000UL;
      break;
  }

  // The web setting is an additional minimum; it can lengthen but never
  // shorten the interval required by the identified provider policy.
  if (NTP_SYNC_INTERVAL > configuredInterval) configuredInterval = NTP_SYNC_INTERVAL;
  if (ntpServerRateBackoffMs[serverIndex] > configuredInterval) {
    configuredInterval = ntpServerRateBackoffMs[serverIndex];
  }
  return configuredInterval;
}

bool ntpServerIsDue(uint8_t serverIndex, uint32_t nowMs) {
  if (serverIndex >= NTP_SERVER_COUNT || !ntpServerSlotConfigured(serverIndex)) return false;
  if (!ntpServerEverRequested[serverIndex]) return true;
  uint32_t requiredInterval = ntpServerLastIntervalMs[serverIndex];
  if (NTP_SYNC_INTERVAL > requiredInterval) requiredInterval = NTP_SYNC_INTERVAL;
  return (uint32_t)(nowMs - ntpServerLastRequestMs[serverIndex]) >= requiredInterval;
}

const char *ntpIntervalDescription(uint8_t serverIndex) {
  if (!ntpServerSlotConfigured(serverIndex)) return "empty slot: skipped";
  switch (classifyNtpProvider(serverIndex)) {
    case NTP_PROVIDER_LOCAL: return "local/private NTP: 16 seconds minimum";
    case NTP_PROVIDER_NIST: return "NIST: 64 seconds minimum";
    case NTP_PROVIDER_CLOUDFLARE: return "Cloudflare: 64 seconds minimum (conservative)";
    case NTP_PROVIDER_POOL: return "NTP Pool: 34 min 8 sec minimum + 0-120 sec jitter";
    case NTP_PROVIDER_UNKNOWN_PUBLIC: return "unrecognized public host: 30 min minimum + 0-120 sec jitter";
    default: return "unknown host policy";
  }
}

uint32_t applyVerifiedRateKodBackoff(uint8_t serverIndex) {
  if (serverIndex >= NTP_SERVER_COUNT) return NTP_RATE_BACKOFF_INITIAL_MS;
  uint32_t previous = ntpServerRateBackoffMs[serverIndex];
  uint32_t nextInterval;
  if (previous < NTP_RATE_BACKOFF_INITIAL_MS) nextInterval = NTP_RATE_BACKOFF_INITIAL_MS;
  else if (previous >= NTP_RATE_BACKOFF_MAX_MS / 2UL) nextInterval = NTP_RATE_BACKOFF_MAX_MS;
  else {
    nextInterval = previous * 2UL;
    if (nextInterval > NTP_RATE_BACKOFF_MAX_MS) nextInterval = NTP_RATE_BACKOFF_MAX_MS;
  }
  ntpServerRateBackoffMs[serverIndex] = nextInterval;
  ntpServerRateKodCount[serverIndex]++;
  ntpServerLastRequestMs[serverIndex] = millis();
  ntpServerEverRequested[serverIndex] = true;
  ntpServerLastIntervalMs[serverIndex] = calculateNtpServerInterval(serverIndex);
  return ntpServerLastIntervalMs[serverIndex];
}

void reduceNtpRateBackoffAfterValidResponse(uint8_t serverIndex) {
  if (serverIndex >= NTP_SERVER_COUNT || ntpServerRateBackoffMs[serverIndex] == 0) return;
  uint32_t previous = ntpServerRateBackoffMs[serverIndex];
  uint32_t nextInterval = previous / 2UL;
  if (nextInterval < NTP_RATE_BACKOFF_INITIAL_MS) nextInterval = NTP_RATE_BACKOFF_INITIAL_MS;
  ntpServerRateBackoffMs[serverIndex] = nextInterval;
  ntpServerLastIntervalMs[serverIndex] = calculateNtpServerInterval(serverIndex);
  Serial.printf("Valid NTP response from server %u; RATE backoff reduced from %.0f to %.0f seconds (subject to its configured minimum).\n",
                (unsigned)(serverIndex + 1), (double)previous / 1000.0,
                (double)nextInterval / 1000.0);
}

void returnFromPrimaryProbeFailure(const char *reason) {
  uint8_t fallbackIndex = ntpProbeReturnServerIndex;
  ntpPrimaryProbePending = false;
  ntpFailoverPending = false;
  lastPrimaryProbeAttemptMs = millis();
  const char *fallbackName = (fallbackIndex == 0) ? ntpServer1 :
                             (fallbackIndex == 1) ? ntpServer2 : ntpServer3;
  Serial.printf("Preferred local NTP probe failed (%s); returning to backup server %u/3: %s\n",
                reason, (unsigned)(fallbackIndex + 1),
                fallbackIndex < NTP_SERVER_COUNT ? fallbackName : "unknown");
  if (fallbackIndex < NTP_SERVER_COUNT && fallbackIndex != ntpServerIndex) {
    ntpServerSwitchCount++;
    switchActiveNtpServer(fallbackIndex, false);
  }
}

// Start an NTP request using the active server. The request carries a valid
// client transmit timestamp whenever the RTC/precise clock has a plausible date.
bool startNtpRequestToCurrentServer() {
  if (!WiFi.isConnected() || ntpSyncPending) return false;
  const char *server = getCurrentNtpServer();
  uint8_t serverIndex = ntpServerIndex;
  if (!ntpServerSlotConfigured(serverIndex)) {
    Serial.printf("NTP: server slot %u is empty; request skipped\n", (unsigned)(serverIndex + 1));
    return false;
  }

  uint32_t scheduledIntervalMs = calculateNtpServerInterval(serverIndex);
  ntpServerLastIntervalMs[serverIndex] = scheduledIntervalMs;
  Serial.println(F("================================"));
  Serial.println(F("INITIATING NTP SYNCHRONIZATION"));
  Serial.printf("NTP server (%u/3): %s\n", (unsigned)(serverIndex + 1), server);
  Serial.printf("NTP port: %u; server floor: %s; effective interval: %.0f seconds\n",
                (unsigned)NTP_SERVER_PORT, ntpIntervalDescription(serverIndex),
                (double)scheduledIntervalMs / 1000.0);
  if (ntpServerRateBackoffMs[serverIndex] > 0) {
    Serial.printf("  RATE backoff: %.0f seconds; verified RATE count: %lu\n",
                  (double)ntpServerRateBackoffMs[serverIndex] / 1000.0,
                  (unsigned long)ntpServerRateKodCount[serverIndex]);
  }

  memset(ntpPacketBuffer, 0, sizeof(ntpPacketBuffer));
  ntpPacketBuffer[0] = 0x23; // LI=0, VN=4, mode=3 (client)
  int pollExponent = (int)lround(log((double)scheduledIntervalMs / 1000.0) / log(2.0));
  if (pollExponent < 0) pollExponent = 0;
  if (pollExponent > 17) pollExponent = 17;
  ntpPacketBuffer[2] = (uint8_t)pollExponent;
  ntpPacketBuffer[3] = 0xEC; // precision: 2^-20 seconds
  ntpRequestTransmitTimestampValid = false;
  ntpRequestSqwPhaseValid = false;

  ntpUdp.stop();
  if (!ntpUdp.begin(0)) {
    Serial.println(F("NTP: UDP begin failed"));
    return false;
  }
  if (!ntpUdp.beginPacket(server, NTP_SERVER_PORT)) {
    Serial.println(F("NTP: beginPacket failed"));
    ntpUdp.stop();
    return false;
  }

  double localEpoch = 0.0;
  uint32_t anchorMicros = micros();
  if (ntpPreciseEpoch > 0.0) {
    anchorMicros = micros();
    localEpoch = ntpPreciseEpoch + ((double)(anchorMicros - ntpPreciseStartMicros) / 1000000.0);
  } else if (rtcAvailable) {
    DateTime rtcAnchor = rtc.now();
    anchorMicros = micros();
    localEpoch = (double)rtcAnchor.unixtime();
  }

  // Timestamp the request immediately before handing it to the UDP stack.
  ntpSendMicros = micros();
  ntpRequestStartedMicros = ntpSendMicros;
  if (localEpoch > 1600000000.0) {
    ntpLocalEpochAtSend = localEpoch + ((double)(ntpSendMicros - anchorMicros) / 1000000.0);
    writeNtpTimestamp(&ntpPacketBuffer[40], ntpLocalEpochAtSend);
    ntpRequestTransmitTimestampValid = ntpTimestampBytesAreNonzero(&ntpPacketBuffer[40]);
  } else {
    ntpLocalEpochAtSend = 0.0;
  }

  ntpRequestSqwPhaseValid = getSqwPhaseCoordinate(ntpRequestSqwPhase);
  ntpUdp.write(ntpPacketBuffer, sizeof(ntpPacketBuffer));
  if (!ntpUdp.endPacket()) {
    Serial.println(F("NTP: endPacket failed"));
    ntpRequestSqwPhaseValid = false;
    ntpRequestTransmitTimestampValid = false;
    ntpUdp.stop();
    return false;
  }

  ntpRequestStart = millis();
  ntpServerLastRequestMs[serverIndex] = ntpRequestStart;
  ntpServerEverRequested[serverIndex] = true;
  ntpSyncPending = true;
  Serial.printf("  Client transmit timestamp: %s\n",
                ntpRequestTransmitTimestampValid ? "valid and echoed for response matching" : "unavailable (RTC/clock not yet valid)");
  return true;
}

void beginNtpRequestWithFailover() {
  if (!WiFi.isConnected() || ntpSyncPending) return;
  uint8_t startIndex = ntpServerIndex;
  uint32_t nowMs = millis();
  bool foundConfiguredServer = false;
  bool foundEligibleServer = false;

  // Prefer server 1 whenever it is configured and eligible. Empty or
  // whitespace-only slots are skipped without attempting DNS or UDP startup.
  // Otherwise preserve the backup order and use only an eligible configured slot.
  for (uint8_t offset = 0; offset < NTP_SERVER_COUNT; offset++) {
    uint8_t candidate;
    if (offset == 0) candidate = 0;
    else {
      uint8_t backupStart = (startIndex == 0) ? 1 : startIndex;
      candidate = (uint8_t)(1 + (((backupStart - 1) + (offset - 1)) % 2));
    }

    if (!ntpServerSlotConfigured(candidate)) continue;
    foundConfiguredServer = true;
    if (!ntpServerIsDue(candidate, nowMs)) continue;

    foundEligibleServer = true;
    ntpNoEligibleServerReported = false;
    ntpNoConfiguredServersReported = false;
    if (candidate != ntpServerIndex) {
      switchActiveNtpServer(candidate, true);
      ntpServerSwitchCount++;
      Serial.printf("Selecting eligible NTP server %u/3: %s\n",
                    (unsigned)(candidate + 1), getCurrentNtpServer());
    }
    if (startNtpRequestToCurrentServer()) return;
    ntpServerFailures[candidate]++;
    // A failed attempt to start the preferred server is still a probe attempt;
    // throttle another primary probe so DNS/UDP startup failures cannot cause
    // repeated primary probes on every scheduler pass.
    if (candidate == 0) lastPrimaryProbeAttemptMs = millis();
    Serial.printf("NTP request could not be started for server %u (%s); checking the next eligible server.\n",
                  (unsigned)(candidate + 1), getCurrentNtpServer());
  }

  if (!foundConfiguredServer) {
    if (!ntpNoConfiguredServersReported) {
      Serial.println(F("NTP: all three server slots are empty; no requests will be attempted."));
      ntpNoConfiguredServersReported = true;
    }
    ntpNoEligibleServerReported = false;
    ntpFailoverPending = false;
    return;
  }

  ntpNoConfiguredServersReported = false;
  if (!foundEligibleServer) {
    if (!ntpNoEligibleServerReported) {
      Serial.println(F("NTP: no configured server is currently eligible; waiting for the next per-server interval."));
      ntpNoEligibleServerReported = true;
    }
  } else {
    Serial.println(F("NTP: all eligible server request starts failed; retry scan will be rate-limited."));
  }
  ntpFailoverPending = true;
  lastFailoverScanMs = millis();
}

// Service a one-shot manual RTC correction using only the server that was
// active when the button was pressed. If that server is not due, wait for its
// own provider interval/RATE backoff; do not select a backup server.
void serviceForceRtcCorrectionRequest() {
  if (!forceRtcCorrectionPending || !WiFi.isConnected() || ntpSyncPending) return;

  uint32_t nowMs = millis();
  if ((uint32_t)(nowMs - lastForceRtcCorrectionScanMs) < NTP_FAILOVER_RESCAN_MS) return;
  lastForceRtcCorrectionScanMs = nowMs;

  uint8_t targetIndex = forceRtcCorrectionServerIndex;
  if (targetIndex >= NTP_SERVER_COUNT || !ntpServerSlotConfigured(targetIndex)) {
    if (!forceRtcCorrectionWaitingReported) {
      Serial.printf("MANUAL FORCE RTC CORRECTION: waiting for selected NTP server slot %u to be configured; no backup server will be substituted.\n",
                    (unsigned)(targetIndex + 1));
      forceRtcCorrectionWaitingReported = true;
    }
    ntpFailoverPending = false;
    ntpPrimaryProbePending = false;
    return;
  }

  ntpFailoverPending = false;
  ntpPrimaryProbePending = false;
  if (ntpServerIndex != targetIndex) {
    switchActiveNtpServer(targetIndex, true);
    Serial.printf("MANUAL FORCE RTC CORRECTION: pinned to active server %u/3: %s\n",
                  (unsigned)(targetIndex + 1), getCurrentNtpServer());
  }

  if (!ntpServerIsDue(targetIndex, nowMs)) {
    if (!forceRtcCorrectionWaitingReported) {
      uint32_t requiredInterval = ntpServerLastIntervalMs[targetIndex];
      if (NTP_SYNC_INTERVAL > requiredInterval) requiredInterval = NTP_SYNC_INTERVAL;
      uint32_t elapsed = (uint32_t)(nowMs - ntpServerLastRequestMs[targetIndex]);
      uint32_t remaining = (requiredInterval > elapsed) ? requiredInterval - elapsed : 0;
      Serial.printf("MANUAL FORCE RTC CORRECTION: waiting for server %u/3 (%s) to become eligible; approximately %.0f seconds remain. No failover will occur.\n",
                    (unsigned)(targetIndex + 1), getCurrentNtpServer(),
                    (double)remaining / 1000.0);
      forceRtcCorrectionWaitingReported = true;
    }
    return;
  }

  forceRtcCorrectionWaitingReported = false;
  Serial.printf("MANUAL FORCE RTC CORRECTION: requesting time from pinned server %u/3: %s\n",
                (unsigned)(targetIndex + 1), getCurrentNtpServer());
  if (!startNtpRequestToCurrentServer()) {
    ntpServerFailures[targetIndex]++;
    Serial.printf("MANUAL FORCE RTC CORRECTION: request to server %u could not be started; will retry this server without failover.\n",
                  (unsigned)(targetIndex + 1));
  }
}

// NTP Sync Request
void requestNtpSync() {
  if (ntpSyncPending) {
    Serial.println(F("NTP sync already pending - request ignored"));
    return;
  }
  if (!WiFi.isConnected()) {
    Serial.println(F("NTP: WiFi not connected"));
    return;
  }
  if (forceRtcCorrectionPending) {
    Serial.println(F("NTP sync request deferred to the pinned manual RTC correction server."));
    return;
  }
  ntpFailoverPending = true;
  lastFailoverScanMs = millis() - NTP_FAILOVER_RESCAN_MS;
  beginNtpRequestWithFailover();
}

// A failure never causes a tight retry loop. Subsequent server selection is
// governed by each server's independent due time and a one-second rescan cadence.
void advanceNtpServer(const char *reason) {
  ntpUdp.stop();
  ntpSyncPending = false;
  ntpRequestSqwPhaseValid = false;
  ntpRequestTransmitTimestampValid = false;
  Serial.printf("NTP server %u failed (%s): %s\n",
                (unsigned)(ntpServerIndex + 1), reason, getCurrentNtpServer());
  if (forceRtcCorrectionPending) {
    ntpFailoverPending = false;
    ntpPrimaryProbePending = false;
    lastForceRtcCorrectionScanMs = millis();
    if (ntpServerIndex != forceRtcCorrectionServerIndex &&
        forceRtcCorrectionServerIndex < NTP_SERVER_COUNT &&
        ntpServerSlotConfigured(forceRtcCorrectionServerIndex)) {
      switchActiveNtpServer(forceRtcCorrectionServerIndex, true);
    }
    Serial.printf("MANUAL FORCE RTC CORRECTION remains pending on server %u/3; no failover will occur after %s.\n",
                  (unsigned)(forceRtcCorrectionServerIndex + 1), reason);
    return;
  }
  if (ntpPrimaryProbePending) {
    returnFromPrimaryProbeFailure(reason);
    return;
  }
  ntpFailoverPending = true;
  lastFailoverScanMs = millis() - NTP_FAILOVER_RESCAN_MS;
  Serial.println(F("NTP: selecting the next eligible server without bypassing its query interval."));
}

// Record one completed post-initialization NTP-to-RTC correction.
void recordNtpRtcCorrection(uint32_t correctionEpoch, int32_t adjustmentSeconds) {
  for (int i = (int)NTP_RTC_CORRECTION_HISTORY_SIZE - 1; i > 0; --i) {
    ntpRtcCorrectionHistory[i] = ntpRtcCorrectionHistory[i - 1];
  }

  ntpRtcCorrectionHistory[0].correctionEpoch = correctionEpoch;
  ntpRtcCorrectionHistory[0].adjustmentSeconds = adjustmentSeconds;

  if (ntpRtcCorrectionHistoryCount < NTP_RTC_CORRECTION_HISTORY_SIZE) {
    ntpRtcCorrectionHistoryCount++;
  }

  ntpRtcLifetimeNetAdjustmentSeconds += (int64_t)adjustmentSeconds;
}

int64_t getNtpRtcRecentNetAdjustmentSeconds() {
  int64_t total = 0;
  for (uint8_t i = 0; i < ntpRtcCorrectionHistoryCount; ++i) {
    total += (int64_t)ntpRtcCorrectionHistory[i].adjustmentSeconds;
  }
  return total;
}

// RTC/NTP Synchronization Handler
void timeSyncHandler() {
   DateTime ntpTime =
    DateTime((uint32_t)llround(ntpPreciseEpoch));

  DateTime ntpWholeSecondTime =
    DateTime((uint32_t)ntpPreciseEpoch);

  ntpReceivedTime = ntpTime;
  ntpTimeValid = true;

  Serial.println(F("NTP SYNCHRONIZATION RESULTS"));
  Serial.printf(
    "NTP = %04d-%02d-%02d %02d:%02d:%02d\n",
    ntpTime.year(),
    ntpTime.month(),
    ntpTime.day(),
    ntpTime.hour(),
    ntpTime.minute(),
    ntpTime.second());

  Serial.printf(
    "NTP precise epoch = %.9f\n",
    ntpPreciseEpoch);

  // Update RTC
  // A connected RTC may have an invalid time after power loss/OSF.
  // It must still be reinitialized from NTP.
  if (rtcDetected) {
    DateTime rtcTime = rtc.now();

    Serial.print(F("NTP TIME (secs) = "));
    DateTime debugNtpWhole(ntpWholeSecondTime.unixtime());

    Serial.printf(
    "%04d-%02d-%02d %02d:%02d:%02d\n",
    debugNtpWhole.year(),
    debugNtpWhole.month(),
    debugNtpWhole.day(),
    debugNtpWhole.hour(),
    debugNtpWhole.minute(),
    debugNtpWhole.second());

    double diff =
      (double)ntpWholeSecondTime.unixtime()
      - (double)rtcTime.unixtime();

    // Keep the latest measured whole-second NTP - RTC offset after the
    // initial RTC setup. The first NTP response may be replacing an invalid
    // RTC date, so it is not a meaningful running-offset measurement.
    if (ntpSetupComplete) {
      ntpRtcLatestMeasuredOffsetSeconds = diff;
      ntpRtcLatestMeasuredAt = ntpWholeSecondTime.unixtime();
      ntpRtcLatestMeasuredOffsetValid = true;
    }

    Serial.print(F("NTP TIME (rounded) = "));
    DateTime debugNtp(ntpTime.unixtime());

    Serial.printf(
      "%04d-%02d-%02d %02d:%02d:%02d\n",
      debugNtp.year(),
      debugNtp.month(),
      debugNtp.day(),
      debugNtp.hour(),
      debugNtp.minute(),
      debugNtp.second());

    Serial.print(F("RTC TIME = "));
    DateTime debugRtc(rtcTime.unixtime());

    Serial.printf(
      "%04d-%02d-%02d %02d:%02d:%02d\n",
      debugRtc.year(),
      debugRtc.month(),
      debugRtc.day(),
      debugRtc.hour(),
      debugRtc.minute(),
      debugRtc.second());

    Serial.printf("DIFFERENCE = %.6f seconds\n", diff);

    // RTC discipline validation
if (lastDisciplineNtpEpoch != 0 && rtcDisciplineReady) {

  uint32_t elapsed =
      ntpWholeSecondTime.unixtime() -
      lastDisciplineNtpEpoch;

  double predictedError =
      (rtcLearnedPPM / 1000000.0) *
      (double)elapsed;

  double disciplineResidual =
      diff - predictedError;

  Serial.println();
  Serial.println(F("RTC DISCIPLINE VALIDATION"));

  Serial.printf(
    "Elapsed        : %lu seconds\n",
    elapsed
  );

  Serial.printf(
    "Learned PPM    : %+.4f\n",
    rtcLearnedPPM
  );

  Serial.printf(
    "Predicted Err  : %+.6f sec\n",
    predictedError
  );

  Serial.printf(
    "Actual Err     : %+.6f sec\n",
    diff
  );

  Serial.printf(
    "Residual       : %+.6f sec\n",
    disciplineResidual
  );
}

// Save this NTP point for the next comparison
lastDisciplineNtpEpoch =
    ntpWholeSecondTime.unixtime();

lastDisciplineRtcError = diff;

    // A one-shot manual request bypasses only the normal RTC correction
    // threshold. The correction still uses a fully validated NTP response.
    const bool manualForceRequested = forceRtcCorrectionPending;
    const bool correctionThresholdReached =
        configRtcCorrectionThresholdSeconds == 0 ||
        fabs(diff) >= (double)configRtcCorrectionThresholdSeconds;

    if (manualForceRequested || correctionThresholdReached) {

      if (manualForceRequested) {
        Serial.println(F("MANUAL FORCE RTC CORRECTION: applying validated NTP time; normal threshold bypassed."));
      }

      if (diff > 0) {
        Serial.println(F("RTC is behind NTP"));
      }
      else if (diff < 0) {
        Serial.println(F("RTC is ahead of NTP"));
      }
      else if (manualForceRequested) {
        Serial.println(F("RTC matches the NTP whole second; applying the requested rewrite anyway."));
      }

      // Diagnostic: display the actual RTC/NTP difference
      Serial.print(F("RTC offset: "));
      Serial.print(diff);
      Serial.println(F(" seconds"));

      
      rtc.adjust(ntpWholeSecondTime);
      handleRtcCalendarTimeCorrection();

      Serial.println(F("RTC corrected from NTP"));
      if (manualForceRequested) {
        forceRtcCorrectionPending = false;
        forceRtcCorrectionWaitingReported = false;
        forceRtcCorrectionServerIndex = 0;
        startupNtpPending = false;
        startupNtpRequested = true;
        Serial.println(F("One-shot manual force correction completed and cleared."));
      }

      // Ignore only the correction during initial setup
      if (ntpSetupComplete) {

        ntpRtcCorrectionCount++;

        // Save previous correction time
        previousNtpRtcCorrectionTime = lastNtpRtcCorrectionTime;

        // Save current correction time and record its signed adjustment.
        lastNtpRtcCorrectionTime = ntpWholeSecondTime.unixtime();
        recordNtpRtcCorrection(
          (uint32_t)lastNtpRtcCorrectionTime,
          (int32_t)llround(diff));

        Serial.print(F("NTP --> RTC correction count: "));
        Serial.println(ntpRtcCorrectionCount);

        Serial.print(F("Correction time: "));
        Serial.println(formatLocalEpochTime(lastNtpRtcCorrectionTime));

        if (previousNtpRtcCorrectionTime != 0) {

          uint32_t correctionInterval =
              lastNtpRtcCorrectionTime
              - previousNtpRtcCorrectionTime;

          Serial.print(F("Time since previous correction: "));
          Serial.print(correctionInterval);
          Serial.println(F(" seconds"));
        }

        // Print the rolling history immediately after a correction.
        printNtpRtcCorrectionSummary();
      }
      else {
        Serial.println(F("Initial RTC correction history ignored"));
      }
    }
    else {
      Serial.print(F("RTC correction not needed < +/- "));
      Serial.print((unsigned)configRtcCorrectionThresholdSeconds);
      Serial.println(F(".0"));
    }

    Serial.println(F("================================"));

    now = rtc.now();
    rtcAvailable = true;
    rtcDetected = true;

    // Clear OSF after successful NTP synchronization.
    if (rtcOSFSet()) {
      clearRTC_OSF();
    }
  }
  else {
    now = ntpTime;
  }

  // The 24-hour timer begins AFTER successful synchronization.
  lastNtpSync = millis();
  ntpClockStart = lastNtpSync;

  ntpSetupComplete = true;

  if (!initialSetupComplete) {
    initialSetupComplete = true;

    Serial.println(F("++++++++++++++++++++++++++++++++"));
    Serial.println(F("         SETUP COMPLETE"));
    Serial.println(F("++++++++++++++++++++++++++++++++"));
    Serial.println();
  }
}


void updateRtcDisciplineEstimate(double observedPPM)
{
  rtcObservedPPM = observedPPM;

  if (rtcDisciplineSamples == 0) {

    // First measurement becomes the starting point
    rtcLearnedPPM = observedPPM;

  } else {

    // Slow adaptive update
    rtcLearnedPPM =
      (rtcLearnedPPM * (1.0 - RTC_DISCIPLINE_ALPHA)) +
      (observedPPM * RTC_DISCIPLINE_ALPHA);
  }

  rtcDisciplineSamples++;

  // Require multiple observations before trusting it
  if (rtcDisciplineSamples >= 24) {
    rtcDisciplineReady = true;
  }

  Serial.println();
  Serial.println(F("RTC DISCIPLINE UPDATE"));

  Serial.printf(
    "Observed PPM : %+.4f\n",
    rtcObservedPPM
  );

  Serial.printf(
    "Learned PPM  : %+.4f\n",
    rtcLearnedPPM
  );

  Serial.printf(
    "Samples      : %lu\n",
    (unsigned long)rtcDisciplineSamples
  );

  Serial.printf(
    "Ready        : %s\n",
    rtcDisciplineReady ? "YES" : "NO"
  );
}

// Update NTP Statistics
void updateNtpStatistics(
  uint32_t rtt,
  double delay) {
  ntpMeasurementCount++;
  ntpRttCurrent = rtt;

  if (rtt < ntpRttMin)
    ntpRttMin = rtt;

  if (rtt > ntpRttMax)
    ntpRttMax = rtt;

  ntpRttAverage =
    ((ntpRttAverage * (ntpMeasurementCount - 1))
     + rtt)
    / ntpMeasurementCount;

  if (delay < ntpDelayMin)
    ntpDelayMin = delay;

  if (delay > ntpDelayMax)
    ntpDelayMax = delay;

  ntpDelayAverage =
    ((ntpDelayAverage * (ntpMeasurementCount - 1))
     + delay)
    / ntpMeasurementCount;

  if (ntpDelayJitterValid) {
    double variation = fabs(delay - previousNtpDelay);

    ntpDelayJitter +=
      (variation - ntpDelayJitter) / 16.0;
  } else {
    ntpDelayJitterValid = true;
  }

  previousNtpDelay = delay;
}

// NTP Completion Detection and response validation.
void checkNtpSync() {
  if (!ntpSyncPending) return;

  if (!WiFi.isConnected()) {
    Serial.println(F("NTP: WiFi lost while request was pending"));
    ntpSyncPending = false;
    stopNtpClient();
    ntpRequestSqwPhaseValid = false;
    ntpRequestTransmitTimestampValid = false;
    if (startupNtpPending) {
      startupNtpRequested = false;
      Serial.println(F("Initial NTP interrupted - will retry when WiFi returns"));
    }
    if (forceRtcCorrectionPending) {
      ntpFailoverPending = false;
      ntpPrimaryProbePending = false;
      lastForceRtcCorrectionScanMs = millis();
      Serial.printf("Manual force RTC correction remains pinned to server %u/3 while Wi-Fi reconnects.\n",
                    (unsigned)(forceRtcCorrectionServerIndex + 1));
    } else if (ntpPrimaryProbePending) returnFromPrimaryProbeFailure("WiFi disconnected");
    else {
      ntpFailoverPending = true;
      lastFailoverScanMs = millis();
      switchActiveNtpServer(0, true);
    }
    return;
  }

  int packetSize = ntpUdp.parsePacket();
  if (packetSize > 0) {
    // Capture arrival time and SQW phase before reading or validating the packet.
    uint32_t responseReceivedMicros = micros();
    double phaseAtReceive = NAN;
    bool receivePhaseValid = getSqwPhaseCoordinate(phaseAtReceive);
    IPAddress responseIp = ntpUdp.remoteIP();
    uint16_t responsePort = ntpUdp.remotePort();

    uint8_t packet[48] = {0};
    int bytesRead = ntpUdp.read(packet, sizeof(packet));
    uint32_t rttUs = (uint32_t)(responseReceivedMicros - ntpSendMicros);
    double rttMs = (double)rttUs / 1000.0;
    lastNtpRttMs = rttMs;
    ntpSyncPending = false;
    ntpUdp.stop();

    bool haveFullHeader = packetSize >= 48 && bytesRead >= 48;
    uint8_t leapIndicator = haveFullHeader ? (uint8_t)(packet[0] >> 6) : 255;
    uint8_t ntpVersion = haveFullHeader ? (uint8_t)((packet[0] >> 3) & 0x07) : 0;
    uint8_t ntpMode = haveFullHeader ? (uint8_t)(packet[0] & 0x07) : 0;
    uint8_t ntpStratum = haveFullHeader ? packet[1] : 255;
    bool validLeapIndicator = haveFullHeader && leapIndicator != 3;
    bool validVersion = haveFullHeader && (ntpVersion == 3 || ntpVersion == 4);
    bool validMode = haveFullHeader && ntpMode == 4;
    bool validStratum = haveFullHeader && ntpStratum >= 1 && ntpStratum <= 15;
    bool validNtpHeader = validLeapIndicator && validVersion && validMode && validStratum;
    bool validOriginateTimestamp = haveFullHeader &&
        (!ntpRequestTransmitTimestampValid || memcmp(&packet[24], &ntpPacketBuffer[40], 8) == 0);
    double t2Utc = haveFullHeader ? ntpTimestampToUnix(packet, 32) : NAN;
    uint32_t t3Fraction = 0;
    double t3Utc = haveFullHeader ? ntpTimestampToUnix(packet, 40, &t3Fraction) : NAN;
    bool validReceiveTimestamp = isfinite(t2Utc) && t2Utc > 1600000000.0;
    bool validTransmitTimestamp = isfinite(t3Utc) && t3Utc > 1600000000.0;
    bool orderedTimestamps = validReceiveTimestamp && validTransmitTimestamp && t3Utc >= t2Utc;
    bool saneServerProcessingTime = orderedTimestamps && (t3Utc - t2Utc) <= 2.0;
    bool validServerPair = validNtpHeader && validOriginateTimestamp &&
        validReceiveTimestamp && validTransmitTimestamp && orderedTimestamps && saneServerProcessingTime;
    bool responseWithinTimeout = rttUs <= (NTP_REQUEST_TIMEOUT * 1000UL);
    bool isRateKodSignature = haveFullHeader && ntpStratum == 0 && memcmp(&packet[12], "RATE", 4) == 0;
    bool validRateKod = isRateKodSignature && validVersion && validMode &&
        ntpRequestTransmitTimestampValid && validOriginateTimestamp &&
        ntpTimestampBytesAreNonzero(&packet[24]) && responseWithinTimeout &&
        responsePort == NTP_SERVER_PORT;

    int serverPollExponent = (packet[2] < 128) ? (int)packet[2] : (int)packet[2] - 256;
    double serverPollSeconds = NAN;
    if (serverPollExponent >= 0 && serverPollExponent <= 20) {
      serverPollSeconds = (double)(1UL << serverPollExponent);
    } else if (serverPollExponent < 0 && serverPollExponent >= -20) {
      serverPollSeconds = 1.0 / (double)(1UL << (-serverPollExponent));
    }

    Serial.printf("NTP response from %s:%u; datagram=%d bytes, read=%d, RTT=%.3f ms\n",
                  responseIp.toString().c_str(), (unsigned)responsePort,
                  packetSize, bytesRead, rttMs);

    // A verified RATE packet is a protocol instruction, not a time sample.
    if (validRateKod) {
      uint8_t rateServerIndex = ntpServerIndex;
      ntpServerFailures[rateServerIndex]++;
      uint32_t backoffMs = applyVerifiedRateKodBackoff(rateServerIndex);
      ntpRequestSqwPhaseValid = false;
      ntpRequestTransmitTimestampValid = false;
      Serial.println(F("NTP RATE KISS-O'-DEATH ACCEPTED"));
      Serial.printf("  Server %u: %s; LI=%u VN=%u mode=%u stratum=0; refid=RATE\n",
                    (unsigned)(rateServerIndex + 1), getCurrentNtpServer(),
                    (unsigned)leapIndicator, (unsigned)ntpVersion, (unsigned)ntpMode);
      Serial.printf("  Source port %u; RTT %.3f ms; client originate timestamp matched.\n",
                    (unsigned)responsePort, rttMs);
      if (isfinite(serverPollSeconds)) {
        Serial.printf("  Server poll exponent %d (%.0f seconds) is diagnostic only; it is not trusted as a delay.\n",
                      serverPollExponent, serverPollSeconds);
      }
      Serial.printf("  Client backoff is now %.0f seconds; RATE count for this server: %lu.\n",
                    (double)backoffMs / 1000.0,
                    (unsigned long)ntpServerRateKodCount[rateServerIndex]);
      if (forceRtcCorrectionPending) advanceNtpServer("verified RATE Kiss-o'-Death");
      else if (ntpPrimaryProbePending) returnFromPrimaryProbeFailure("verified RATE Kiss-o'-Death");
      else advanceNtpServer("verified RATE Kiss-o'-Death");
      return;
    }

    if (!validServerPair || !responseWithinTimeout) {
      ntpInvalidResponseCount++;
      ntpServerFailures[ntpServerIndex]++;
      if (!validServerPair) rtcPhaseRejectedBadTimestamp++;
      else rtcPhaseRejectedHighRtt++;
      ntpRequestSqwPhaseValid = false;
      ntpRequestTransmitTimestampValid = false;

      Serial.println(F("NTP RESPONSE REJECTED: detailed validation"));
      Serial.printf("  Server %u/3: %s\n", (unsigned)(ntpServerIndex + 1), getCurrentNtpServer());
      Serial.printf("  Datagram=%d bytes; bytes read=%d; RTT=%.3f ms; timeout=%lu ms\n",
                    packetSize, bytesRead, rttMs, (unsigned long)NTP_REQUEST_TIMEOUT);
      if (!haveFullHeader) {
        Serial.println(F("  FAIL: packet must contain at least 48 bytes."));
      } else {
        Serial.printf("  Header: LI=%u VN=%u mode=%u stratum=%u\n",
                      (unsigned)leapIndicator, (unsigned)ntpVersion,
                      (unsigned)ntpMode, (unsigned)ntpStratum);
        if (!validLeapIndicator) Serial.println(F("  FAIL: LI=3 reports the server is unsynchronized."));
        if (!validVersion) Serial.println(F("  FAIL: NTP version must be 3 or 4."));
        if (!validMode) Serial.println(F("  FAIL: response mode must be 4 (server)."));
        if (!validStratum) {
          if (ntpStratum == 0) {
            Serial.printf("  FAIL: stratum=0; reference ID='%c%c%c%c' (possible KoD).\n",
                          packet[12], packet[13], packet[14], packet[15]);
          } else Serial.println(F("  FAIL: stratum is outside the accepted range 1..15."));
        }
        if (!validOriginateTimestamp) Serial.println(F("  FAIL: response originate timestamp does not match the request transmit timestamp."));
        if (!validReceiveTimestamp) Serial.printf("  FAIL: server receive timestamp t2 invalid (%.6f).\n", t2Utc);
        if (!validTransmitTimestamp) Serial.printf("  FAIL: server transmit timestamp t3 invalid (%.6f).\n", t3Utc);
        if (validReceiveTimestamp && validTransmitTimestamp && !orderedTimestamps) {
          Serial.println(F("  FAIL: t3 is earlier than t2."));
        }
        if (orderedTimestamps && !saneServerProcessingTime) {
          Serial.printf("  FAIL: server processing interval %.6f seconds exceeds 2 seconds.\n", t3Utc - t2Utc);
        }
      }
      if (!responseWithinTimeout) Serial.println(F("  FAIL: response arrived after the configured timeout."));
      if (responsePort != NTP_SERVER_PORT) {
        Serial.printf("  NOTE: ordinary time responses from source port %u are accepted only when all other checks pass; verified RATE instructions require port %u.\n",
                      (unsigned)responsePort, (unsigned)NTP_SERVER_PORT);
      }
      if (isRateKodSignature && !validRateKod) {
        Serial.println(F("  RATE packet was not honored because its header, origin, timeout, or source-port checks failed."));
        if (!ntpRequestTransmitTimestampValid) Serial.println(F("  RATE instruction cannot be authenticated because the request transmit timestamp was unavailable."));
      }
      if (forceRtcCorrectionPending) advanceNtpServer("NTP response validation failed");
      else if (ntpPrimaryProbePending) returnFromPrimaryProbeFailure("NTP response validation failed");
      else advanceNtpServer("NTP response validation failed");
      return;
    }

    reduceNtpRateBackoffAfterValidResponse(ntpServerIndex);
    ntpLastSuccessfulServerIndex = ntpServerIndex;

    // Use the arrival timestamp captured before UDP packet processing.
    uint32_t ntpReceiveMicros = responseReceivedMicros;
    updateLowestFreeHeap();

    // Four-timestamp calculation when the client had a usable local clock
    // at request time. On a cold start with an invalid/unset RTC there is no
    // trustworthy t1, so do not calculate an offset from a fabricated zero.
    // Instead seed the clock from server t3 plus half the measured RTT; the
    // first true four-timestamp correction is collected on a later request.
    bool haveFourTimestampReference = ntpRequestTransmitTimestampValid &&
                                      isfinite(ntpLocalEpochAtSend) &&
                                      ntpLocalEpochAtSend > 1600000000.0;
    double t1Utc = haveFourTimestampReference ? ntpLocalEpochAtSend : NAN;
    double t4Utc;
    if (haveFourTimestampReference) {
      t4Utc = t1Utc + ((double)(ntpReceiveMicros - ntpSendMicros) / 1000000.0);
      ntpCorrectionSeconds = ((t2Utc - t1Utc) + (t3Utc - t4Utc)) / 2.0;
      ntpDelaySeconds = (t4Utc - t1Utc) - (t3Utc - t2Utc);
      if (!skipFirstNtpMeasurement) updateNtpOffsetStatistics(ntpCorrectionSeconds);
    } else {
      double halfRttSeconds = (double)(ntpReceiveMicros - ntpSendMicros) / 2000000.0;
      t4Utc = t3Utc + halfRttSeconds;
      ntpCorrectionSeconds = 0.0;
      ntpDelaySeconds = NAN;
      Serial.println(F("NTP cold-start bootstrap: no valid client t1; seeding local time from server t3 + half RTT. Offset/delay statistics are deferred until a valid four-timestamp sample."));
    }
    ntpT1 = t1Utc;
    ntpT2 = t2Utc;
    ntpT3 = t3Utc;
    ntpT4 = t4Utc;

    // Method A: server transmit timestamp versus extended ESP8266 micros().
    updateExtendedLocalMicrosAt(ntpReceiveMicros);
    double localSeconds = extendedLocalMicros / 1000000.0;
    if (ntpResumeCheckPending) {
      bool canCheck = ntpSamplesAccepted >= MIN_REGRESSION_SAMPLES &&
                      isfinite(regressionSxx) && regressionSxx > 0.0;
      bool continuityPassed = true;
      double continuityResidual = NAN;
      if (canCheck) {
        double priorSlope = regressionSxy / regressionSxx;
        double predictedNtp = regressionMeanNtp + priorSlope * (localSeconds - regressionMeanLocal);
        continuityResidual = t3Utc - predictedNtp;
        continuityPassed = isfinite(priorSlope) && priorSlope > 0.0 &&
                           isfinite(continuityResidual) &&
                           fabs(continuityResidual) <= SERVER_RESUME_MAX_CONTINUITY_RESIDUAL_SECONDS;
      }
      if (!continuityPassed) {
        Serial.printf("WARNING: NTP server %u resumed with %.3f s timestamp residual; discarding its stale calibration fit.\n",
                      (unsigned)(ntpServerIndex + 1), continuityResidual);
        clearActiveServerCalibrationState();
      } else if (canCheck) {
        Serial.printf("NTP server %u resume continuity check passed (residual %+.3f s).\n",
                      (unsigned)(ntpServerIndex + 1), continuityResidual);
        resetEspTimerStabilityForResume();
      } else {
        Serial.printf("NTP server %u resumed; insufficient prior data for a continuity test, restarting timer stability qualification.\n",
                      (unsigned)(ntpServerIndex + 1));
        resetEspTimerStabilityForResume();
      }
      ntpResumeCheckPending = false;
    }
    addNtpPair(localSeconds, t3Utc);

    if (!ntpRequestSqwPhaseValid || !receivePhaseValid) rtcPhaseRejectedNoSqw++;
    else if (rttUs > MAX_RTC_PHASE_RTT_US) rtcPhaseRejectedHighRtt++;
    else {
      double sqwPhaseMidpoint = (ntpRequestSqwPhase + phaseAtReceive) * 0.5;
      double serverTimeMidpoint = t2Utc + (t3Utc - t2Utc) * 0.5;
      addRtcNtpPhasePair(sqwPhaseMidpoint, serverTimeMidpoint);
    }
    ntpRequestSqwPhaseValid = false;
    ntpRequestTransmitTimestampValid = false;

    ntpRttCurrent = rttUs;
    if (haveFourTimestampReference) {
      if (!skipFirstNtpMeasurement) updateNtpStatistics(rttUs, ntpDelaySeconds);
      else skipFirstNtpMeasurement = false;
    }
    ntpFractionRaw = t3Fraction;
    ntpPreciseEpoch = t4Utc + ntpCorrectionSeconds;
    ntpPreciseStartMicros = ntpReceiveMicros;

    Serial.println(F("NTP response: TRUE (all protocol and timestamp checks passed)"));
    ntpSyncPending = false;
    ntpFailoverPending = false;
    ntpNoEligibleServerReported = false;
    if (ntpPrimaryProbePending) {
      ntpPrimaryProbePending = false;
      lastPrimaryProbeAttemptMs = millis();
      Serial.println(F("Preferred local NTP server passed validation and is active again."));
    }
    if (startupNtpPending) {
      startupNtpPending = false;
      startupNtpRequested = true;
      Serial.println(F("INITIAL NTP SYNC COMPLETED"));
    }
    ntpTimeValid = true;
    timeSyncHandler();
    updateLowestFreeHeap();
    stopNtpClient();
    saveServerCalibrationState(ntpServerIndex);
    return;
  }

  if ((uint32_t)(millis() - ntpRequestStart) >= NTP_REQUEST_TIMEOUT) {
    ntpSyncPending = false;
    ntpTimeoutCount++;
    ntpServerFailures[ntpServerIndex]++;
    ntpRequestSqwPhaseValid = false;
    ntpRequestTransmitTimestampValid = false;
    Serial.printf("NTP RESPONSE TIMEOUT: server %u/3 (%s) did not respond within %lu ms.\n",
                  (unsigned)(ntpServerIndex + 1), getCurrentNtpServer(),
                  (unsigned long)NTP_REQUEST_TIMEOUT);
    if (forceRtcCorrectionPending) advanceNtpServer("request timeout");
    else if (ntpPrimaryProbePending) returnFromPrimaryProbeFailure("request timeout");
    else advanceNtpServer("request timeout");
  }
}

// Initialize RTC At Boot
bool initializeRTC() {
  Serial.println(F("================================"));
  Serial.println(F("INITIALIZING DS3231..."));

  Serial.printf("I2C SDA = GPIO%d\n", I2C_SDA);
  Serial.printf("I2C SCL = GPIO%d\n", I2C_SCL);
  Serial.printf("DS3231 SQW input: GPIO%d (1 Hz)\n", DS3231_SQW_PIN);

  rtcDetected = false;
  rtcAvailable = false;

  // First attempt
  if (!rtc.begin()) {
    Serial.println(F("RTC: DS3231 not found"));
    Serial.println(F("RTC: attempting I2C bus recovery..."));

    recoverI2CBus();

    delay(10);

    // Second attempt
    if (!rtc.begin()) {
      Serial.println(F("RTC: DS3231 still not found"));
      Serial.println(F("RTC: RTC unavailable"));

      return false;
    }
    else {
      Serial.println(F("RTC: DS3231 recovered"));
    }
  }
  else {
    Serial.println(F("RTC: DS3231 detected"));
  }

  // RTC initialization succeeded
  rtcDetected = true;
  rtcAvailable = true;


  // Check lostPower()
  bool lostPower = rtc.lostPower();

  if (lostPower) {
    Serial.println(F("RTC: lostPower() = TRUE"));
  } else {
    Serial.println(F("RTC: lostPower() = FALSE"));
  }

  // Check OSF
  if (rtcOSFSet()) {
    Serial.println(F("RTC: OSF = SET"));
    Serial.println(F("RTC: previous oscillator/power event detected"));
    rtcOSFWarned = true;
  } else {
    Serial.println(F("RTC: OSF = CLEAR"));
    rtcOSFWarned = false;
  }

  DateTime t = rtc.now();

  Serial.printf(
    "RTC time: %04d-%02d-%02d %02d:%02d:%02d\n",
    t.year(),
    t.month(),
    t.day(),
    t.hour(),
    t.minute(),
    t.second());

  // Validate RTC time
  if (!rtcTimeIsValid(t)) {
    Serial.println(F("RTC: time is INVALID"));

    rtcAvailable = false;
  } else {
    rtcAvailable = true;
    now = t;

    Serial.println(F("RTC: valid time available"));
  }

  return true;
}

void recoverI2CBus()
{
  Serial.println(F("I2C BUS RECOVERY START"));

  // Take manual control of I2C lines

  pinMode(I2C_SDA, INPUT_PULLUP);
  pinMode(I2C_SCL, OUTPUT);

  digitalWrite(I2C_SCL, HIGH);
  delayMicroseconds(5);

  // Generate 9 clock pulses
  // Allows a stuck I2C slave to release SDA

  for (int i = 0; i < 9; i++)
  {
    digitalWrite(I2C_SCL, LOW);
    delayMicroseconds(5);

    digitalWrite(I2C_SCL, HIGH);
    delayMicroseconds(5);
  }

  // Generate STOP condition

  pinMode(I2C_SDA, OUTPUT);

  digitalWrite(I2C_SDA, LOW);
  delayMicroseconds(5);

  digitalWrite(I2C_SCL, HIGH);
  delayMicroseconds(5);

  digitalWrite(I2C_SDA, HIGH);
  delayMicroseconds(5);


  // Return pins to Wire control

  Wire.begin(I2C_SDA, I2C_SCL);

  Serial.println(F("I2C BUS RECOVERY COMPLETE"));
}


void probeRTC()
{
  if (rtcAvailable)
  {
    return;
  }

  unsigned long currentMs = millis();

  if (currentMs - lastRtcReconnectAttempt < RTC_PROBE_INTERVAL)
  {
    return;
  }

  lastRtcReconnectAttempt = currentMs;

  Serial.println(F("RTC: probing DS3231..."));

  if (!isRTCConnected())
  {
    Serial.println(F("RTC: no response"));
    return;
  }

  if (!rtc.begin())
  {
    Serial.println(F("RTC: begin() failed"));
    return;
  }

  rtcDetected = true;

  // --------------------------------------------------------
  // Check for previous RTC power/oscillator failure.
  // If lostPower() is TRUE, do NOT trust the RTC time.
  // NTP must reinitialize it.
  // --------------------------------------------------------

  if (rtc.lostPower())
  {
    Serial.println(F("RTC: connected but lostPower() is TRUE"));
    Serial.println(F("RTC: waiting for NTP before accepting RTC"));
    return;
  }

  DateTime t = rtc.now();

  Serial.printf(
    "RTC probe time: %04d-%02d-%02d %02d:%02d:%02d\n",
    t.year(),
    t.month(),
    t.day(),
    t.hour(),
    t.minute(),
    t.second());

  // --------------------------------------------------------
  // Validate RTC calendar/time fields.
  // --------------------------------------------------------

  if (!rtcTimeIsValid(t))
  {
    Serial.println(F("RTC: connected but time is invalid"));
    rtcAvailable = false;
    return;
  }

  // --------------------------------------------------------
  // If we already have a valid NTP-derived clock, compare
  // the recovered RTC against the current clock.
  //
  // This prevents a stale-but-valid RTC from suddenly
  // replacing the correct NTP time and causing a large
  // backwards/forwards jump.
  // --------------------------------------------------------

  if (ntpTimeValid)
  {
    DateTime referenceTime = now;

    int64_t rtcDifference =
      (int64_t)t.unixtime() -
      (int64_t)referenceTime.unixtime();

    Serial.printf(
      "RTC recovery difference: %lld seconds\n",
      rtcDifference);


    if (llabs(rtcDifference) > RTC_RECOVERY_MAX_DIFFERENCE)
    {
      Serial.println(F("RTC: recovered time differs too much"));
      Serial.println(F("RTC: NOT accepted - waiting for NTP"));
      rtcAvailable = false;
      return;
    }
  }

  // --------------------------------------------------------
  // RTC passed recovery checks.
  // --------------------------------------------------------

  rtcAvailable = true;
  now = t;

  Serial.println(F("RTC: recovered and time is valid"));
}


// Update RTC Time
void updateRTC() {
  if (!rtcAvailable) {
    if (ntpPreciseEpoch > 0.0) {
      double preciseNow =
        ntpPreciseEpoch
        + ((double)(micros() - ntpPreciseStartMicros) / 1000000.0);

      now =
        DateTime(
          (uint32_t)preciseNow);
    } else if (ntpTimeValid && ntpClockStart != 0) {
      uint32_t elapsedSeconds =
        (millis() - ntpClockStart) / 1000UL;

      now =
        ntpReceivedTime
        + TimeSpan(elapsedSeconds);
    }

    return;
  }

  unsigned long currentMs = millis();

  if (currentMs - lastRtcRead < RTC_READ_INTERVAL) {
    return;
  }

  lastRtcRead = currentMs;

  DateTime rtcNow = rtc.now();

  if (rtcTimeIsValid(rtcNow)) {
    now = rtcNow;
  } else {
    Serial.println(F("RTC: invalid time detected"));

    // Preserve the current clock time before switching
    // to NTP/micros-based timekeeping.
    if (ntpTimeValid) {
      if (ntpPreciseEpoch <= 0.0) {
        ntpPreciseEpoch =
          (double)now.unixtime();

        ntpPreciseStartMicros =
          micros();
      }

      ntpReceivedTime = now;
      ntpClockStart = millis();
    }

    rtcAvailable = false;
  }
}

// RTC Health Check
bool isRTCHealthy() {
  if (!isRTCConnected()) {
    return false;
  }

  uint8_t status = readRTCStatus();

  if (status == 0xFF) {
    return false;
  }

  if (status & 0x80) {
    if (!rtcOSFWarned) {
      Serial.println(F("RTC: OSF SET - previous oscillator/power event"));
      rtcOSFWarned = true;
    }
  }

  DateTime t = rtc.now();

  if (!rtcTimeIsValid(t)) {
    Serial.println(F("RTC: invalid date/time"));
    return false;
  }

  // lostPower() is checked here only for actual RTC recovery.
  if (rtc.lostPower()) {
    Serial.println(F("RTC: lostPower() detected during health check"));

    return false;
  }

  return true;
}

// RTC Health Manager
void runRTCHealthCheck() {
  unsigned long currentMs = millis();

  if (currentMs - lastRtcHealthCheck < RTC_HEALTH_INTERVAL) {
    return;
  }

  lastRtcHealthCheck = currentMs;

  bool healthy = isRTCHealthy();

  if (healthy) {
    rtcFailCount = 0;
    return;
  }

  rtcFailCount++;

  Serial.printf("RTC failure count: %d\n", rtcFailCount);

  if (rtcFailCount >= RTC_FAIL_LIMIT) {
    if (rtcAvailable) {
      Serial.println(F("RTC failed - RTC marked unavailable"));

      if (ntpTimeValid) {
        if (ntpPreciseEpoch <= 0.0) {
          ntpPreciseEpoch =
            (double)now.unixtime();

          ntpPreciseStartMicros =
            micros();
        }

        ntpReceivedTime = now;
        ntpClockStart = millis();
      }
    }

    rtcAvailable = false;
  }
}

// Normal NTP scheduler. Each server has its own minimum interval and RATE
// backoff. The preferred local server is probed periodically while a backup is active.
void runNtpScheduler() {
  if (!WiFi.isConnected() || ntpSyncPending) return;
  uint32_t currentMs = millis();

  if (!anyNtpServerConfigured()) {
    ntpFailoverPending = false;
    if (!ntpNoConfiguredServersReported) {
      Serial.println(F("NTP scheduler idle: all three server slots are empty."));
      ntpNoConfiguredServersReported = true;
    }
    return;
  }
  ntpNoConfiguredServersReported = false;

  if (forceRtcCorrectionPending) {
    serviceForceRtcCorrectionRequest();
    return;
  }

  if (ntpFailoverPending) {
    if ((uint32_t)(currentMs - lastFailoverScanMs) >= NTP_FAILOVER_RESCAN_MS) {
      lastFailoverScanMs = currentMs;
      beginNtpRequestWithFailover();
    }
    return;
  }

  if (ntpServerIndex != 0 && ntpServerSlotConfigured(0) &&
      ntpServerIsDue(0, currentMs) &&
      (uint32_t)(currentMs - lastPrimaryProbeAttemptMs) >= NTP_PRIMARY_PROBE_INTERVAL_MS) {
    ntpProbeReturnServerIndex = ntpServerIndex;
    ntpServerSwitchCount++;
    switchActiveNtpServer(0, true);
    ntpPrimaryProbePending = true;
    lastPrimaryProbeAttemptMs = currentMs;
    Serial.printf("Probing preferred local NTP server 1/3 for recovery: %s\n", getCurrentNtpServer());
    if (!startNtpRequestToCurrentServer()) {
      ntpServerFailures[0]++;
      returnFromPrimaryProbeFailure("request could not be started");
    }
    return;
  }

  if (!ntpServerSlotConfigured(ntpServerIndex)) {
    // The active slot may be blank after startup or a Wi-Fi interruption.
    // Start a scan immediately so another configured slot can take over.
    ntpFailoverPending = true;
    lastFailoverScanMs = currentMs - NTP_FAILOVER_RESCAN_MS;
    beginNtpRequestWithFailover();
    return;
  }

  if (ntpServerIsDue(ntpServerIndex, currentMs)) {
    ntpFailoverPending = true;
    lastFailoverScanMs = currentMs - NTP_FAILOVER_RESCAN_MS;
    beginNtpRequestWithFailover();
  }
}

// Startup NTP Synchronization
void startInitialNtpSync() {
  // A queued manual correction owns the NTP path until its selected server
  // returns a validated response; do not start a competing failover request.
  if (forceRtcCorrectionPending) {
    return;
  }

  // Initial synchronization already completed.
  if (startupNtpRequested) {
    return;
  }

  // Initial sequence is already active.
  if (startupNtpPending) {
    return;
  }

  // Wait until WiFi is actually connected.
  if (!WiFi.isConnected()) {
    return;
  }

  Serial.println(F("================================"));
  Serial.println(F("INITIAL NTP SYNC SETUP"));
  Serial.println(F("Server order:"));
  Serial.print(F("1. "));
  Serial.println(ntpServer1);
  Serial.print(F("2. "));
  Serial.println(ntpServer2);
  Serial.print(F("3. "));
  Serial.println(ntpServer3);

  startupNtpPending = true;
  startupNtpRequested = true;

  requestNtpSync();

  if (!ntpSyncPending && !ntpFailoverPending) {
    startupNtpPending = false;
    startupNtpRequested = false;
  }
}

// WiFi Connected Notification
void displayWifiNotification() {
  if (!wifiMessageStarted) {
    wifiMessageStarted = true;

    P.displayClear();

    P.displayText(
      "Wi-Fi Connected",
      PA_CENTER,
      80,
      0,
      PA_SCROLL_RIGHT,
      PA_SCROLL_RIGHT);
      

    P.displayReset();
  }

  if (P.displayAnimate()) {
    showWifiNotification = false;
    wifiMessageStarted = false;

    lastText[0] = '\0';
    lastMode = 255;
    lastModeSwitch = millis();
  }
}

// Calculate DS3231M oscillator drift directly from its 1 Hz SQW output.

void processDS3231SQWDrift()
{
  bool ready = false;
  uint32_t elapsedUs = 0;
  noInterrupts();
  if (sqwWindowReady) {
    elapsedUs = sqwReadyElapsedMicros;
    sqwWindowReady = false;
    ready = true;
  }
  interrupts();
  if (!ready || elapsedUs == 0) return;

  if (elapsedUs < SQW_DIAG_MIN_ELAPSED_US ||
      elapsedUs > SQW_DIAG_MAX_ELAPSED_US) {
    sqwIntervalRejectedWindowCount++;
    return;
  }

  double elapsedSeconds = (double)elapsedUs / 1000000.0;
  double samplePpm = ((elapsedSeconds - 10.0) / 10.0) * 1000000.0;
  if (!isfinite(samplePpm)) {
    sqwIntervalRejectedWindowCount++;
    sqwIntervalRejectedNonFiniteCount++;
    return;
  }
  if (fabs(samplePpm) > MAX_SQW_DIAG_PPM) {
    sqwIntervalRejectedWindowCount++;
    sqwIntervalRejectedPlausibilityCount++;
    return;
  }

  sqwLastAcceptedWindowMs = millis();
  sqwHasAcceptedWindow = true;
  sqwIntervalLatestPPM = samplePpm;
  sqwIntervalPpmSum += samplePpm;
  sqwIntervalWindowCount++;
  if (sqwIntervalCurrentServerWindowCount == 0) {
    sqwIntervalCurrentServerFirstWindowMs = millis();
    sqwIntervalCurrentServerHaveFirstWindow = true;
  }
  sqwIntervalCurrentServerPpmSum += samplePpm;
  sqwIntervalCurrentServerWindowCount++;
  if (samplePpm < sqwIntervalMinPPM) sqwIntervalMinPPM = samplePpm;
  if (samplePpm > sqwIntervalMaxPPM) sqwIntervalMaxPPM = samplePpm;
  sqwIntervalErrorMeanPPM = sqwIntervalPpmSum / (double)sqwIntervalWindowCount;
}

// Load lifetime DHT11 data
void loadDhtLifetime() {
  if (!littleFSAvailable) {
    return;
  }

  if (!LittleFS.exists(DHT_LIFETIME_FILE)) {
    Serial.println(F("LittleFS: no saved DHT11 lifetime data"));
    return;
  }

  File file = LittleFS.open(DHT_LIFETIME_FILE, "r");

  if (!file) {
    Serial.println(F("LittleFS: failed to open DHT11 lifetime data"));
    return;
  }

  PersistentDhtLifetime saved;

  size_t bytesRead = file.readBytes(
    (char*)&saved,
    sizeof(saved));

  file.close();

  if (bytesRead != sizeof(saved) || saved.magic != DHT_LIFETIME_MAGIC || saved.version != DHT_LIFETIME_VERSION || isnan(saved.minHumid) || isnan(saved.maxHumid) || isnan(saved.minTempF) || isnan(saved.maxTempF)) {
    Serial.println(F("LittleFS: saved DHT11 lifetime data invalid"));
    return;
  }

  minHumid = saved.minHumid;
  maxHumid = saved.maxHumid;
  minTempF = saved.minTempF;
  maxTempF = saved.maxTempF;

  minHumidTime = saved.minHumidTime;
  maxHumidTime = saved.maxHumidTime;
  minTempFTime = saved.minTempFTime;
  maxTempFTime = saved.maxTempFTime;

  dhtStatisticsStatusPending = true;
  dhtStatisticsRestored = true;
}

// Save rolling DHT11 data

void saveDhtRolling() {
  if (!littleFSAvailable) {
    return;
  }

  PersistentDhtRolling saved;

  saved.magic = DHT_ROLLING_MAGIC;
  saved.version = DHT_ROLLING_VERSION;
  saved.reserved = 0;
  saved.index = dhtRollingIndex;
  saved.count = dhtRollingCount;
  saved.padding = 0;

  memcpy(saved.samples, dhtRolling, sizeof(dhtRolling));

  File file = LittleFS.open(DHT_ROLLING_TEMP_FILE, "w");

  if (!file) {
    Serial.println(F("LittleFS: failed to create DHT rolling file"));
    return;
  }

  size_t bytesWritten = file.write(
    (const uint8_t*)&saved,
    sizeof(saved));

  file.flush();
  file.close();

  if (bytesWritten != sizeof(saved)) {
    Serial.println(F("LittleFS: DHT rolling write failed"));
    LittleFS.remove(DHT_ROLLING_TEMP_FILE);
    return;
  }

  LittleFS.remove(DHT_ROLLING_FILE);

  if (!LittleFS.rename(DHT_ROLLING_TEMP_FILE, DHT_ROLLING_FILE)) {
    Serial.println(F("LittleFS: failed to finalize DHT rolling"));
    return;
  }

  Serial.println(F("LittleFS: DHT rolling saved"));

  incrementDhtRollingWrites();
}


void loadDhtRolling() {
  if (!littleFSAvailable || !LittleFS.exists(DHT_ROLLING_FILE)) {
    return;
  }

  File file = LittleFS.open(DHT_ROLLING_FILE, "r");

  if (!file) {
    return;
  }

  PersistentDhtRolling saved;

  size_t bytesRead = file.readBytes(
    (char*)&saved,
    sizeof(saved));

  file.close();

  if (bytesRead != sizeof(saved) || saved.magic != DHT_ROLLING_MAGIC || saved.version != DHT_ROLLING_VERSION) {
    Serial.println(F("LittleFS: DHT rolling invalid"));
    return;
  }

  dhtRollingIndex = saved.index;
  dhtRollingCount = saved.count;

  memcpy(dhtRolling, saved.samples, sizeof(dhtRolling));

  calculateDht24HourStats();

  Serial.println(F("LittleFS: DHT rolling restored"));
}


void saveDhtLifetime() {
  if (!littleFSAvailable || !dhtLifetimeDirty) {
    return;
  }

  if (isnan(minHumid) || isnan(maxHumid) || isnan(minTempF) || isnan(maxTempF)) {
    return;
  }

  PersistentDhtLifetime saved;

  saved.magic = DHT_LIFETIME_MAGIC;
  saved.version = DHT_LIFETIME_VERSION;
  saved.reserved = 0;

  saved.minHumid = minHumid;
  saved.maxHumid = maxHumid;
  saved.minTempF = minTempF;
  saved.maxTempF = maxTempF;

  saved.minHumidTime = minHumidTime;
  saved.maxHumidTime = maxHumidTime;
  saved.minTempFTime = minTempFTime;
  saved.maxTempFTime = maxTempFTime;

  updateLowestFreeHeap();  // Lowest free heap check
  File file = LittleFS.open(DHT_LIFETIME_TEMP_FILE, "w");

  if (!file) {
    Serial.println(F("LittleFS: failed to create DHT lifetime statistics file"));
    return;
  }

  size_t bytesWritten = file.write(
    (const uint8_t*)&saved,
    sizeof(saved));

  file.flush();
  file.close();

  if (bytesWritten != sizeof(saved)) {
    Serial.println(F("LittleFS: DHT lifetime statistics saved"));
    LittleFS.remove(DHT_LIFETIME_TEMP_FILE);
    return;
  }

  LittleFS.remove(DHT_LIFETIME_FILE);

  if (!LittleFS.rename(
        DHT_LIFETIME_TEMP_FILE,
        DHT_LIFETIME_FILE)) {
    Serial.println(F("LittleFS: failed to finalize DHT11 lifetime data"));
    return;
  }
  updateLowestFreeHeap();

  dhtLifetimeDirty = false;
  lastDhtLifetimeSave = millis();

  Serial.println(F("LittleFS: DHT11 lifetime data saved"));
  Serial.println(F("DHT RECORD VALUES SAVED:"));
  Serial.printf("Min Temp = %.1f F\n", minTempF);
  Serial.printf("Max Temp = %.1f F\n", maxTempF);
  Serial.printf("Min Hum  = %.1f %%\n", minHumid);
  Serial.printf("Max Hum  = %.1f %%\n", maxHumid);

  Serial.printf("Min Temp Time = %s\n", formatEpochTime(minTempFTime).c_str());
  Serial.printf("Max Temp Time = %s\n", formatEpochTime(maxTempFTime).c_str());
  Serial.printf("Min Hum Time  = %s\n", formatEpochTime(minHumidTime).c_str());
  Serial.printf("Max Hum Time  = %s\n", formatEpochTime(maxHumidTime).c_str());

  incrementDhtLifetimeWrites();
}

// Save DHT11 Lifetime data Only Occasionally To Minimize Flash Wear
void runDhtLifetimeSave() {
  if (!littleFSAvailable || !dhtLifetimeDirty) {
    return;
  }

  unsigned long currentMs = millis();

  if (currentMs - lastDhtLifetimeSave < DHT_LIFETIME_CHECK_INTERVAL) {
    return;
  }

  saveDhtLifetime();
}

// Load Persistent Statistics
void loadPersistentStatistics() {
  if (!littleFSAvailable) {
    return;
  }

  if (!LittleFS.exists(STATS_FILE)) {
    ntpStatisticsStatusPending = true;
    StatisticsRestored = false;
    return;
  }

  File file = LittleFS.open(STATS_FILE, "r");

  if (!file) {
    Serial.println(F("LittleFS: failed to open stats"));
    return;
  }

  PersistentStats saved;
  size_t bytesRead = file.readBytes(
    (char*)&saved,
    sizeof(saved));

  file.close();

  if (bytesRead != sizeof(saved) || saved.magic != STATS_MAGIC || saved.version != STATS_VERSION) {
    Serial.println(F("LittleFS: saved stats invalid"));
    return;
  }

  ntpMeasurementCount = saved.ntpMeasurementCount;
  ntpRttMin = saved.ntpRttMin;
  ntpRttMax = saved.ntpRttMax;
  ntpRttAverage = saved.ntpRttAverage;

  ntpDelayMin = saved.ntpDelayMin;
  ntpDelayMax = saved.ntpDelayMax;
  ntpDelayAverage = saved.ntpDelayAverage;


  ntpStatisticsStatusPending = true;
  StatisticsRestored = true;
}

// Save Persistent Statistics
void savePersistentStatistics() {
  if (!littleFSAvailable) {
    return;
  }

  PersistentStats saved;

  saved.magic = STATS_MAGIC;
  saved.version = STATS_VERSION;
  saved.reserved = 0;

  saved.ntpMeasurementCount = ntpMeasurementCount;

  saved.ntpRttMin = ntpRttMin;
  saved.ntpRttMax = ntpRttMax;
  saved.ntpRttAverage = ntpRttAverage;

  saved.ntpDelayMin = ntpDelayMin;
  saved.ntpDelayMax = ntpDelayMax;
  saved.ntpDelayAverage = ntpDelayAverage;

  // Legacy RTC drift slots remain zeroed to preserve the existing stats.dat layout.
  saved.reservedLegacyRtcDriftMin = 0.0;
  saved.reservedLegacyRtcDriftMax = 0.0;
  saved.reservedLegacyRtcDriftAverage = 0.0;
  saved.reservedLegacyRtcDriftSamples = 0;

  updateLowestFreeHeap();
  File file = LittleFS.open(STATS_TEMP_FILE, "w");

  if (!file) {
    Serial.println(F("LittleFS: failed to create stats file"));
    return;
  }

  size_t bytesWritten = file.write(
    (const uint8_t*)&saved,
    sizeof(saved));

  file.flush();
  file.close();

  if (bytesWritten != sizeof(saved)) {
    Serial.println(F("LittleFS: stats write failed"));
    LittleFS.remove(STATS_TEMP_FILE);
    return;
  }

  // Replace the old file only after the new record is complete.
  LittleFS.remove(STATS_FILE);

  if (!LittleFS.rename(
        STATS_TEMP_FILE,
        STATS_FILE)) {
    Serial.println(F("LittleFS: failed to finalize stats"));
    return;
  }

  updateLowestFreeHeap();
  Serial.println(F("LittleFS: stats saved"));

  incrementStatsWrites();
}

// Save Statistics Only Occasionally To Minimize Flash Wear
void runPersistentStatisticsSave() {
  if (!littleFSAvailable) {
    return;
  }

  unsigned long currentMs = millis();

  if (currentMs - lastStatsSave < STATS_SAVE_INTERVAL) {
    return;
  }

  savePersistentStatistics();
  lastStatsSave = currentMs;
}

// Convert the measured cumulative RTC drift into average time-based rates.
// The projections use a 30-day month and a 365-day year for consistent display.
bool calculateCumulativeRtcDriftRates(double &secondsPerDay,
                                      double &secondsPerMonth,
                                      double &secondsPerYear) {
  if (!cumulativeRtcDriftStarted || cumulativeRtcIntegratedIntervals == 0 ||
      !isfinite(cumulativeRtcIntegratedElapsedSeconds) ||
      cumulativeRtcIntegratedElapsedSeconds <= 0.0 ||
      !isfinite(cumulativeRtcDriftSeconds)) {
    return false;
  }

  // Project only from time spans for which a valid Method B slope was used.
  // Pauses while Method B reacquires after RTC/aging-register changes are not
  // treated as zero-drift time.
  secondsPerDay = cumulativeRtcDriftSeconds * 86400.0 /
                  cumulativeRtcIntegratedElapsedSeconds;
  secondsPerMonth = secondsPerDay * 30.0;
  secondsPerYear = secondsPerDay * 365.0;

  return isfinite(secondsPerDay) && isfinite(secondsPerMonth) &&
         isfinite(secondsPerYear);
}

String formatSignedInt64(int64_t value) {
  char buffer[24];
  char reversedDigits[20];
  uint8_t digitCount = 0;
  uint8_t outputIndex = 0;
  const bool negative = (value < 0);

  // Handle INT64_MIN without overflowing a signed negation.
  uint64_t magnitude = negative
      ? (uint64_t)(-(value + 1)) + 1ULL
      : (uint64_t)value;

  do {
    reversedDigits[digitCount++] = (char)('0' + (magnitude % 10ULL));
    magnitude /= 10ULL;
  } while (magnitude > 0 && digitCount < sizeof(reversedDigits));

  if (negative) buffer[outputIndex++] = '-';
  while (digitCount > 0) {
    buffer[outputIndex++] = reversedDigits[--digitCount];
  }
  buffer[outputIndex] = '\0';
  return String(buffer);
}

// Print the same rolling correction summary exposed on the advanced-status page.
double currentRtcPhaseResidualSigmaSeconds();

void printNtpRtcCorrectionSummary() {
  Serial.println(F("NTP --> RTC CORRECTIONS"));
  Serial.printf("  Count                  : %lu\n",
                (unsigned long)ntpRtcCorrectionCount);

  Serial.print(F("  Latest offset          : "));
  if (ntpRtcLatestMeasuredOffsetValid) {
    Serial.printf("%+.0f secs  (%s)\n",
                  ntpRtcLatestMeasuredOffsetSeconds,
                  formatLocalEpochTime(ntpRtcLatestMeasuredAt).c_str());
  } else {
    Serial.println(F("N/A"));
  }

  for (uint8_t i = 0; i < NTP_RTC_CORRECTION_HISTORY_SIZE; ++i) {
    Serial.printf("  %u. ", (unsigned)(i + 1));
    if (i < ntpRtcCorrectionHistoryCount &&
        ntpRtcCorrectionHistory[i].correctionEpoch != 0) {
      Serial.printf("%s  %+ld secs\n",
                    formatLocalEpochTime(ntpRtcCorrectionHistory[i].correctionEpoch).c_str(),
                    (long)ntpRtcCorrectionHistory[i].adjustmentSeconds);
    } else {
      Serial.println(F("None"));
    }
  }

  Serial.printf("  Total (last 6)         : %s secs\n",
                formatSignedInt64(getNtpRtcRecentNetAdjustmentSeconds()).c_str());
  Serial.printf("  Lifetime               : %s secs\n",
                formatSignedInt64(ntpRtcLifetimeNetAdjustmentSeconds).c_str());
}

// NTP Measurement Presentation
void presentNtpMeasurement() {
  unsigned long currentMs = millis();
  if (currentMs - lastNtpMeasurementPresentation < NTP_MEASUREMENT_INTERVAL) return;
  lastNtpMeasurementPresentation = currentMs;

  Serial.println();
  Serial.println(F("================================"));
  Serial.println(F("       NTP MEASUREMENT"));
  Serial.println(F("================================"));
  Serial.printf("NTP T1 local = %.9f\n", ntpT1);
  Serial.printf("NTP T2 local = %.9f\n", ntpT2);
  Serial.printf("NTP T3 local = %.9f\n", ntpT3);
  Serial.printf("NTP T4 local = %.9f\n", ntpT4);
  Serial.printf("NTP fractional = %.9f seconds\n", (double)ntpFractionRaw / 4294967296.0);
  Serial.printf("NTP RTT = %lu us\n", (unsigned long)ntpRttCurrent);
  Serial.printf("NTP correction = %+.9f seconds\n", ntpCorrectionSeconds);
  Serial.printf("NTP delay = %.9f seconds\n", ntpDelaySeconds);

  Serial.println(F("--------------------------------"));
  Serial.println(F("ESP TIMER DRIFT ESTIMATE"));
  Serial.printf("NTP samples     : %lu\n", (unsigned long)ntpSamplesAccepted);
  if (ntpSamplesAccepted >= 2 && isfinite(firstNtpLocalSeconds) && isfinite(lastNtpLocalSeconds))
    Serial.printf("Elapsed         : %.2f hours\n", (lastNtpLocalSeconds-firstNtpLocalSeconds)/3600.0);
  else Serial.println(F("Elapsed         : collecting samples"));
  if (isfinite(espTimerDriftPPM)) {
    Serial.printf("Timer drift     : %+.5f ppm (%s)\n", espTimerDriftPPM,
                  espEstimateValid ? "validated" : "not yet validated");
    Serial.printf("Rate            : %+.5f sec/day\n", espTimerDriftPPM*0.0864);
  } else Serial.println(F("Timer drift     : N/A"));
  Serial.printf("Stability       : %s\n", espEstimateValid ? "VALIDATED" : "WAITING");

  double methodA = timerCorrectedSqwIntervalDriftPPM();
  uint32_t methodAWindows = methodASqwSpanWindowCount();
  double methodAS = methodASqwSpanMeanPPM();
  Serial.println(F("--------------------------------"));
  Serial.println(F("RTC AGING RECOMMENDATION - METHOD A"));
  Serial.printf("SQW windows     : %lu / %lu\n", (unsigned long)methodAWindows,
                (unsigned long)MIN_SQW_CROSSCHECK_WINDOWS);
  if (isfinite(methodAS)) Serial.printf("SQW interval S  : %+.5f ppm\n", methodAS);
  else Serial.println(F("SQW interval S  : N/A"));
  if (isfinite(methodA)) {
    long methodASteps = lround(methodA / AGING_PPM_PER_STEP);
    Serial.printf("RTC drift       : %+.5f ppm\n", methodA);
    if (ds3231MAgingOffsetValid) {
      Serial.printf("Current aging register: %+d\n", (int)ds3231MAgingOffsetValue);
    } else {
      Serial.println(F("Current aging register: N/A (not read)"));
    }
    Serial.printf("Suggested adjustment: %+ld steps\n", methodASteps);
    if (ds3231MAgingOffsetValid) {
      long proposed = (long)ds3231MAgingOffsetValue + methodASteps;
      if (proposed < -127) proposed = -127;
      if (proposed > 127) proposed = 127;
      Serial.printf("Proposed register value: %+ld\n", proposed);
    } else {
      Serial.println(F("Proposed register value: N/A (aging register not read)"));
    }
  } else {
    Serial.println(F("Method A status : WAITING for timer validation and 30 SQW windows"));
    if (ds3231MAgingOffsetValid) {
      Serial.printf("Current aging register: %+d\n", (int)ds3231MAgingOffsetValue);
    } else {
      Serial.println(F("Current aging register: N/A (not read)"));
    }
    Serial.println(F("Suggested adjustment: WAITING"));
    Serial.println(F("Proposed register value: N/A"));
  }

  Serial.println(F("--------------------------------"));
  Serial.println(F("RTC AGING RECOMMENDATION - METHOD B"));
  Serial.printf("Phase samples    : %lu / %lu\n", (unsigned long)rtcPhaseSamplesAccepted,
                (unsigned long)MIN_RTC_RECOMMENDATION_SAMPLES);
  double phaseSpan = (isfinite(rtcPhaseFirstRaw) && isfinite(rtcPhaseLastRaw)) ?
                     fmax(0.0, rtcPhaseLastRaw-rtcPhaseFirstRaw) : 0.0;
  Serial.printf("Phase span       : %.2f / %.2f hours\n", phaseSpan/3600.0,
                MIN_RTC_RECOMMENDATION_SPAN_SECONDS/3600.0);
  Serial.printf("Rejected high RTT: %lu\n", (unsigned long)rtcPhaseRejectedHighRtt);
  Serial.printf("Rejected residual: %lu\n", (unsigned long)rtcPhaseRejectedResidual);
  double residualSigmaSecSerial = currentRtcPhaseResidualSigmaSeconds();
  if (!isfinite(residualSigmaSecSerial) || residualSigmaSecSerial < 0.0) residualSigmaSecSerial = 0.0;
  double residualLimitMsSerial = fmax(RTC_PHASE_OUTLIER_FLOOR_SEC,
                                      RTC_PHASE_OUTLIER_SIGMA_MULTIPLIER * residualSigmaSecSerial) * 1000.0;
  if (rtcPhaseSamplesAccepted >= RTC_PHASE_OUTLIER_MIN_SAMPLES && isfinite(rtcPhaseBaseNtp)) {
    Serial.printf("Residual sigma   : %.3f ms\n", residualSigmaSecSerial * 1000.0);
    Serial.printf("Residual limit   : %.3f ms\n", residualLimitMsSerial);
    Serial.printf("Max residual     : %.3f ms\n", rtcMaxObservedResidualUs / 1000.0);
    if (rtcMaxRejectedResidualSample > 0) {
      Serial.printf("Max rejected     : %.3f ms at measurement %lu\n",
                    rtcMaxRejectedResidualUs / 1000.0,
                    (unsigned long)rtcMaxRejectedResidualSample);
    } else {
      Serial.println(F("Max rejected     : none"));
    }
  } else {
    Serial.println(F("Residual diagnostics: gate not yet active"));
  }
  bool methodBReadySerial =
      rtcPhaseSamplesAccepted >= MIN_RTC_RECOMMENDATION_SAMPLES &&
      phaseSpan >= MIN_RTC_RECOMMENDATION_SPAN_SECONDS &&
      isfinite(rtcDriftVsNtpPPM);
  if (isfinite(rtcDriftVsNtpPPM)) {
    Serial.printf("RTC drift       : %+.5f ppm\n", rtcDriftVsNtpPPM);
  } else {
    Serial.println(F("RTC drift       : collecting phase regression"));
  }
  if (ds3231MAgingOffsetValid) {
    Serial.printf("Current aging register: %+d\n", (int)ds3231MAgingOffsetValue);
  } else {
    Serial.println(F("Current aging register: N/A (not read)"));
  }
  if (methodBReadySerial) {
    long methodBSteps = lround(rtcDriftVsNtpPPM / AGING_PPM_PER_STEP);
    Serial.printf("Suggested adjustment: %+ld steps\n", methodBSteps);
    if (ds3231MAgingOffsetValid) {
      long proposed = (long)ds3231MAgingOffsetValue + methodBSteps;
      if (proposed < -127) proposed = -127;
      if (proposed > 127) proposed = 127;
      Serial.printf("Proposed register value: %+ld\n", proposed);
    } else {
      Serial.println(F("Proposed register value: N/A (aging register not read)"));
    }
  } else {
    Serial.println(F("Suggested adjustment: WAITING for 30 samples spanning 30 minutes"));
    Serial.println(F("Proposed register value: N/A"));
  }

  Serial.println(F("--------------------------------"));
  Serial.println(F("METHOD A vs METHOD B"));
  if (isfinite(methodA) &&
      rtcPhaseSamplesAccepted >= 3 &&
      isfinite(rtcDriftVsNtpPPM)) {
    double methodABDifferencePPM = methodA - rtcDriftVsNtpPPM;
    Serial.printf("Method A          : %+.5f ppm\n", methodA);
    Serial.printf("Method B          : %+.5f ppm\n", rtcDriftVsNtpPPM);
    Serial.printf("A - B difference  : %+.5f ppm\n", methodABDifferencePPM);
  } else {
    Serial.println(F("Difference : WAITING FOR BOTH METHODS"));
  }

  Serial.println(F("--------------------------------"));
  Serial.printf("Status : %s\n", rtcAvailable ? "OK" : "NOT AVAILABLE");
  Serial.printf("OSF    : %s\n", !rtcAvailable ? "UNKNOWN" : (rtcOSFSet() ? "SET" : "CLEAR"));
  Serial.println();
  Serial.println(F("RTC CUMULATIVE OSCILLATOR DRIFT"));
  if (cumulativeRtcDriftStarted) {
    // Wall-clock measurement duration is based on ESP uptime, not the most
    // recent accepted SQW/NTP phase pair. This continues advancing during NTP gaps.
    double cumulativeElapsed = fmax(0.0, cumulativeRtcElapsedSeconds);
    unsigned long elapsedWhole = (unsigned long)cumulativeElapsed;
    unsigned long elapsedDays = elapsedWhole / 86400UL;
    unsigned long elapsedHours = (elapsedWhole % 86400UL) / 3600UL;
    unsigned long elapsedMinutes = (elapsedWhole % 3600UL) / 60UL;
    unsigned long elapsedSeconds = elapsedWhole % 60UL;

    if (isfinite(cumulativeRtcStartNtpEpoch)) {
      Serial.printf("  Started        : %s\n",
                    formatLocalEpochTime((uint32_t)cumulativeRtcStartNtpEpoch).c_str());
    } else {
      Serial.println(F("  Started        : N/A"));
    }
    Serial.printf("  Elapsed        : %lud %luh %lum %lus\n",
                  elapsedDays, elapsedHours, elapsedMinutes, elapsedSeconds);

    double integratedElapsed =
        isfinite(cumulativeRtcIntegratedElapsedSeconds)
            ? fmax(0.0, cumulativeRtcIntegratedElapsedSeconds)
            : 0.0;
    unsigned long integratedWhole = (unsigned long)integratedElapsed;
    unsigned long integratedDays = integratedWhole / 86400UL;
    unsigned long integratedHours = (integratedWhole % 86400UL) / 3600UL;
    unsigned long integratedMinutes = (integratedWhole % 3600UL) / 60UL;
    unsigned long integratedSeconds = integratedWhole % 60UL;
    Serial.printf("  Elapsed valid  : %lud %luh %lum %lus\n",
                  integratedDays, integratedHours, integratedMinutes,
                  integratedSeconds);
    const bool cumulativeSlopeReady =
        !cumulativeRtcAwaitingFreshSlope &&
        isfinite(cumulativeRtcLastGoodSlope) &&
        cumulativeRtcLastGoodSlope > 0.0;
    const bool cumulativeMeasurementStale =
        cumulativeRtcHasAcceptedPhase &&
        (uint32_t)(millis() - cumulativeRtcLastAcceptedMillis) >=
            CUMULATIVE_RTC_STALE_TIMEOUT_MS;
    const char *cumulativeStatus = cumulativeMeasurementStale
        ? "STALE"
        : (cumulativeSlopeReady ? "ACTIVE" : "WAITING FOR 30 SAMPLES + 30 MIN");
    Serial.printf("  Accumulation    : %s\n", cumulativeStatus);

    if (cumulativeRtcIntegratedIntervals > 0 && integratedElapsed > 0.0) {
      double cumulativeAveragePPM =
          (cumulativeRtcDriftSeconds / integratedElapsed) * 1000000.0;

      Serial.printf("  Cumulative avg : %+.6f ppm\n",
                    cumulativeAveragePPM);
    } else {
      Serial.println(F("  Cumulative avg : N/A"));
    }

    if (cumulativeRtcIntegratedIntervals > 0) {
      Serial.printf("  Cumulative drift: %+.6f seconds (%+.3f ms)\n",
                    cumulativeRtcDriftSeconds,
                    cumulativeRtcDriftSeconds * 1000.0);
    } else {
      Serial.println(F("  Cumulative drift: N/A"));
    }

    double driftPerDay, driftPerMonth, driftPerYear;
    if (calculateCumulativeRtcDriftRates(driftPerDay, driftPerMonth, driftPerYear)) {
      Serial.printf("  Drift per day   : %+.6f seconds\n", driftPerDay);
      Serial.printf("  Drift per month : %+.6f seconds (30 days)\n", driftPerMonth);
      Serial.printf("  Drift per year  : %+.6f seconds (365 days)\n", driftPerYear);
    } else {
      Serial.println(F("  Drift per day   : N/A"));
      Serial.println(F("  Drift per month : N/A"));
      Serial.println(F("  Drift per year  : N/A"));
    }
  } else {
    Serial.println(F("  Started        : N/A"));
    Serial.println(F("  Elapsed        : 0d 0h 0m 0s"));
    Serial.println(F("  Cumulative drift: N/A"));
    Serial.println(F("  Drift per day   : N/A"));
    Serial.println(F("  Drift per month : N/A"));
    Serial.println(F("  Drift per year  : N/A"));
  }
  Serial.println(F("--------------------------------"));
  printNtpRtcCorrectionSummary();
  Serial.println(F("================================"));
}

// DS3231M SQW Measurement Presentation

void presentDs3231Measurement()
{
  static unsigned long lastReport = 0;
  unsigned long currentMs = millis();
  if (currentMs - lastReport < SQW_DIAGNOSTIC_INTERVAL) return;
  lastReport = currentMs;

  uint32_t edges, intervals, periodUs;
  bool haveEdge, diagRunning;
  noInterrupts();
  edges = sqwEdgeCount; intervals = sqwDiagIntervals;
  periodUs = sqwPeriodEstimateMicros; haveEdge = sqwHaveEdge;
  diagRunning = sqwDiagStarted;
  interrupts();

  Serial.println(F("================================"));
  Serial.println(F("          DS3231M SQW"));
  Serial.println(F("================================"));
  Serial.printf("GPIO12 level : %s\n", digitalRead(DS3231_SQW_PIN) ? "HIGH" : "LOW");
  Serial.printf("SQW edges    : %lu\n", (unsigned long)edges);
  Serial.printf("10s window   : %lu / 10 (%s)\n", (unsigned long)intervals,
                diagRunning ? "RUNNING" : "WAITING");
  Serial.printf("Period est.  : %lu us\n", (unsigned long)periodUs);
  if (isfinite(sqwIntervalLatestPPM)) Serial.printf("Latest S     : %+.5f ppm\n", sqwIntervalLatestPPM);
  Serial.printf("Accepted     : %lu; rejected: %lu\n", (unsigned long)sqwIntervalWindowCount,
                (unsigned long)sqwIntervalRejectedWindowCount);
  Serial.println(F("================================"));
}


// Memory Statistics
void printMemoryStatistics() {
  uint32_t freeHeap = ESP.getFreeHeap();
  uint32_t maxFreeBlock = ESP.getMaxFreeBlockSize();
  uint8_t heapFragmentation = ESP.getHeapFragmentation();

  Serial.printf("  Free heap       = %lu bytes\n", (unsigned long)freeHeap);
  Serial.printf("  Lowest heap     = %lu bytes\n", (unsigned long)lowestFreeHeap);
  Serial.printf("  Max free block  = %lu bytes\n", (unsigned long)maxFreeBlock);
  Serial.printf("  Heap fragment.  = %u%%\n", (unsigned)heapFragmentation);
}

// Statistics Presentation
void presentStatistics() {
  unsigned long currentMs = millis();

  if (currentMs - lastStatisticsPresentation < STATISTICS_INTERVAL) {
    return;
  }

  lastStatisticsPresentation = currentMs;

  Serial.println();
  Serial.println(F("========================================"));
  Serial.println(F("               STATISTICS"));
  Serial.println(F("========================================"));

  if (ntpStatisticsStatusPending) {
    if (StatisticsRestored) {
      Serial.println(F("LittleFS: stats restored"));
    } else {
      Serial.println(F("LittleFS: no saved stats"));
    }

    ntpStatisticsStatusPending = false;
  }

  if (dhtStatisticsStatusPending) {
    if (dhtStatisticsRestored) {
      Serial.println(F("LittleFS: DHT11 lifetime data restored"));
    } else {
      Serial.println(F("LittleFS: no saved DHT11 lifetime data"));
    }

    dhtStatisticsStatusPending = false;
  }

  Serial.println();
  Serial.println(F("NTP STATISTICS"));
  Serial.printf(
    "  Measurements       : %lu\n",
    ntpMeasurementCount);
  Serial.printf(
    "  RTT current        : %lu us\n",
    (unsigned long)ntpRttCurrent);
  Serial.printf(
    "  RTT min            : %lu us\n",
    ntpRttMin == UINT32_MAX ? 0UL : ntpRttMin);
  Serial.printf(
    "  RTT max            : %lu us\n",
    ntpRttMax);
  Serial.printf(
    "  RTT average        : %.1f us\n",
    ntpRttAverage);
  Serial.printf(
    "  Delay current      : %.6f ms\n",
    ntpDelaySeconds * 1000.0);
  Serial.printf(
    "  Delay min          : %.6f ms\n",
    ntpDelayMin == 999999.0 ? 0.0 : ntpDelayMin * 1000.0);
  Serial.printf(
    "  Delay max          : %.6f ms\n",
    ntpDelayMax == -999999.0 ? 0.0 : ntpDelayMax * 1000.0);
  Serial.printf(
    "  Delay average      : %.6f ms\n",
    ntpDelayAverage * 1000.0);
  Serial.printf(
    "  Delay jitter       : %.6f ms\n",
    ntpDelayJitter * 1000.0);
  Serial.printf(
    "  Fractional         : %.9f s\n",
    (double)ntpFractionRaw / 4294967296.0);

  Serial.println();

  Serial.println(F("NTP OFFSET STATISTICS"));

  Serial.printf(
    "  Samples          : %lu\n",
    ntpOffsetSamples);

  Serial.printf(
    "  Current          : %+0.6f sec\n",
    ntpCorrectionSeconds);

  Serial.printf(
    "  Min              : %+0.6f sec\n",
    ntpOffsetMin);

  Serial.printf(
    "  Max              : %+0.6f sec\n",
    ntpOffsetMax);

  Serial.printf(
    "  Average          : %+0.6f sec\n",
    ntpOffsetAverage);

  Serial.println();

  Serial.println(F("RTC / NTP CALIBRATION METHODS"));
  double methodADrift = timerCorrectedSqwIntervalDriftPPM();
  uint32_t methodAWindows = methodASqwSpanWindowCount();
  double phaseSpan = (isfinite(rtcPhaseFirstRaw) && isfinite(rtcPhaseLastRaw)) ?
                     fmax(0.0, rtcPhaseLastRaw - rtcPhaseFirstRaw) : 0.0;
  Serial.printf("  Active NTP server : %u\n", (unsigned)(ntpServerIndex + 1));
  Serial.printf("  Timer regression  : %lu samples; %s\n", (unsigned long)ntpSamplesAccepted,
                espEstimateValid ? "validated" : "waiting");
  if (isfinite(espTimerDriftPPM)) Serial.printf("  ESP timer drift E : %+.5f ppm\n", espTimerDriftPPM);
  Serial.printf("  Method A SQW span : %lu windows\n", (unsigned long)methodAWindows);
  if (isfinite(methodADrift)) Serial.printf("  Method A RTC drift: %+.5f ppm\n", methodADrift);
  Serial.printf("  Method B phase fit: %lu samples; %.2f hours\n",
                (unsigned long)rtcPhaseSamplesAccepted, phaseSpan/3600.0);
  if (isfinite(rtcDriftVsNtpPPM)) Serial.printf("  Method B RTC drift: %+.5f ppm\n", rtcDriftVsNtpPPM);


  Serial.println();
  Serial.println(F("MEMORY STATISTICS"));
  printMemoryStatistics();

  Serial.println();
  printStorageStatistics();
}

void updateLowestFreeHeap() {
  uint32_t currentHeap = ESP.getFreeHeap();

  if (currentHeap < lowestFreeHeap) {
    lowestFreeHeap = currentHeap;

    if (lowestFreeHeap < savedLowestFreeHeap || savedLowestFreeHeap == 0) {
      saveHeapStatistics();
    }
  }
}

// Persistent LittleFS write counter support
void saveWriteStats() {
  if (!littleFSAvailable)
    return;

  File file = LittleFS.open(WRITE_STATS_FILE, "w");
  if (!file)
    return;

  file.write((const uint8_t*)&writeStats, sizeof(writeStats));
  file.flush();
  file.close();
}

void loadWriteStats() {
  if (!littleFSAvailable)
    return;

  File file = LittleFS.open(WRITE_STATS_FILE, "r");
  if (!file)
    return;

  if (file.readBytes((char*)&writeStats, sizeof(writeStats)) != sizeof(writeStats)) {
    file.close();
    return;
  }

  file.close();

  if (writeStats.magic != WRITE_STATS_MAGIC || writeStats.version != WRITE_STATS_VERSION) {
    memset(&writeStats, 0, sizeof(writeStats));
    writeStats.magic = WRITE_STATS_MAGIC;
    writeStats.version = WRITE_STATS_VERSION;
  }
}

void incrementDhtLifetimeWrites() {
  writeStats.magic = WRITE_STATS_MAGIC;
  writeStats.version = WRITE_STATS_VERSION;
  writeStats.dhtLifetimeWrites++;
  writeStats.totalWrites++;
  saveWriteStats();
}

void incrementStatsWrites() {
  writeStats.magic = WRITE_STATS_MAGIC;
  writeStats.version = WRITE_STATS_VERSION;
  writeStats.StatsWrites++;
  writeStats.totalWrites++;
  saveWriteStats();
}

void incrementDhtRollingWrites() {
  writeStats.magic = WRITE_STATS_MAGIC;
  writeStats.version = WRITE_STATS_VERSION;
  writeStats.dhtRollingWrites++;
  writeStats.totalWrites++;
  saveWriteStats();
}

String formatEpochTime(uint32_t epoch) {
  if (epoch == 0)
    return "Never";

  DateTime utcTime(epoch);

  char buffer[24];

  snprintf(buffer, sizeof(buffer),
           "%04d-%02d-%02d %02d:%02d:%02d",
           utcTime.year(),
           utcTime.month(),
           utcTime.day(),
           utcTime.hour(),
           utcTime.minute(),
           utcTime.second());

  return String(buffer);
}

String formatLocalEpochTime(uint32_t epoch) {
  if (epoch == 0)
    return "Never";

  DateTime localTime = getLocalDateTime(DateTime(epoch));

  char buffer[24];

  snprintf(buffer, sizeof(buffer),
           "%04d-%02d-%02d %02d:%02d:%02d",
           localTime.year(),
           localTime.month(),
           localTime.day(),
           localTime.hour(),
           localTime.minute(),
           localTime.second());

  return String(buffer);
}

// Storage information for statistics
void printStorageStatistics() {
  if (!littleFSAvailable) {
    Serial.println(F("STORAGE STATISTICS"));
    Serial.println(F("LittleFS unavailable"));
    return;
  }

  FSInfo fs_info;
  LittleFS.info(fs_info);

  uint32_t totalBytes = fs_info.totalBytes;
  uint32_t usedBytes = fs_info.usedBytes;
  uint32_t freeBytes = totalBytes - usedBytes;

  float usedPercent = ((float)usedBytes / totalBytes) * 100.0;
  float freePercent = ((float)freeBytes / totalBytes) * 100.0;

  Serial.println(F("STORAGE STATISTICS"));

  Serial.printf(
    "  LittleFS used      = %lu bytes (%.1f%%)\n",
    usedBytes,
    usedPercent);

  Serial.printf(
    "  LittleFS remaining = %lu bytes (%.1f%%)\n",
    freeBytes,
    freePercent);

  Serial.println();
  Serial.println(F("FILES"));

  Dir dir = LittleFS.openDir("/");

  while (dir.next()) {
    Serial.printf(
      "  %-18s %lu bytes\n",
      dir.fileName().c_str(),
      dir.fileSize());
  }

  Serial.println();
  Serial.println(F("WRITE COUNTS"));
  Serial.printf("  DHT lifetime   = %lu\n", writeStats.dhtLifetimeWrites);
  Serial.printf("  Stats          = %lu\n", writeStats.StatsWrites);
  Serial.printf("  DHT rolling    = %lu\n", writeStats.dhtRollingWrites);
  Serial.printf("  TOTAL WRITES   = %lu\n", writeStats.totalWrites);

  // Uptime statistics
  unsigned long uptimeSeconds = millis() / 1000;

  unsigned long uptimeDays = uptimeSeconds / 86400;
  unsigned long uptimeHours = (uptimeSeconds % 86400) / 3600;
  unsigned long uptimeMinutes = (uptimeSeconds % 3600) / 60;
  unsigned long uptimeSecs = uptimeSeconds % 60;

  Serial.println();
  Serial.println(F("WIFI STATISTICS"));

  Serial.print(F("  Reconnects       : "));
  Serial.println(wifiReconnectCount);

  Serial.print(F("  RSSI current     : "));
  Serial.print(wifiRssiCurrent);
  Serial.print(F(" dBm ("));
  Serial.print(getRssiQuality(wifiRssiCurrent));
  Serial.println(F(")"));

  Serial.print(F("  RSSI minimum     : "));
  Serial.print(wifiRssiMin);
  Serial.println(F(" dBm"));

  Serial.print(F("  RSSI maximum     : "));
  Serial.print(wifiRssiMax);
  Serial.println(F(" dBm"));

  Serial.print(F("  RSSI average     : "));
  Serial.print(wifiRssiAverage, 1);
  Serial.print(F(" dBm ("));
  Serial.print(getRssiQuality((int)wifiRssiAverage));
  Serial.println(F(")"));

  Serial.println();
  Serial.println(F("UPTIME"));
  Serial.printf("  Clock uptime = %lu days %02lu:%02lu:%02lu\n",
                uptimeDays,
                uptimeHours,
                uptimeMinutes,
                uptimeSecs);

  Serial.println(F("================================"));
}

void updateDht24HourRolling(float tempF, float humidity) {
  uint32_t now = rtc.now().unixtime();

  dhtRolling[dhtRollingIndex].timestamp = now;
  dhtRolling[dhtRollingIndex].tempF = tempF;
  dhtRolling[dhtRollingIndex].humidity = humidity;

  dhtRollingIndex++;

  if (dhtRollingIndex >= DHT_ROLLING_SAMPLES) {
    dhtRollingIndex = 0;
  }

  if (dhtRollingCount < DHT_ROLLING_SAMPLES) {
    dhtRollingCount++;
  }

  calculateDht24HourStats();
}

void updateNtpOffsetStatistics(double offset) {
  if (ntpOffsetSamples == 0) {
    ntpOffsetMin = offset;
    ntpOffsetMax = offset;
  } else {
    if (offset < ntpOffsetMin)
      ntpOffsetMin = offset;

    if (offset > ntpOffsetMax)
      ntpOffsetMax = offset;
  }

  totalNtpOffsetSeconds += offset;
  ntpOffsetSamples++;

  ntpOffsetAverage =
    totalNtpOffsetSeconds / ntpOffsetSamples;
}

void updateRtcDisciplineEstimate(double observedPPM);

// Continuous local micros() extension used as the independent time axis for Method A.
void updateExtendedLocalMicrosAt(uint32_t nowMicros) {
  if (!localMicrosInitialized) {
    lastPairMicros = nowMicros;
    localMicrosInitialized = true;
    return;
  }
  extendedLocalMicros += (uint32_t)(nowMicros - lastPairMicros);
  lastPairMicros = nowMicros;
}

void updateExtendedLocalMicros() {
  updateExtendedLocalMicrosAt(micros());
}

bool getSqwPhaseCoordinate(double &phaseOut) {
  uint32_t nowUs, edges, lastEdgeUs, periodEstimateUs;
  bool haveEdge;
  noInterrupts();
  nowUs = micros();
  edges = sqwEdgeCount;
  lastEdgeUs = sqwLastEdgeMicros;
  periodEstimateUs = sqwPeriodEstimateMicros;
  haveEdge = sqwHaveEdge;
  interrupts();
  if (!haveEdge || periodEstimateUs == 0) return false;
  uint32_t sinceEdgeUs = (uint32_t)(nowUs - lastEdgeUs);
  if (sinceEdgeUs >= periodEstimateUs) return false;
  phaseOut = (double)edges + (double)sinceEdgeUs / (double)periodEstimateUs;
  return isfinite(phaseOut);
}

double currentRtcPhaseResidualSigmaSeconds() {
  if (rtcPhaseSamplesAccepted < 3 || rtcPhaseSxx <= 0.0) return NAN;
  double sse = rtcPhaseSyy - (rtcPhaseSxy * rtcPhaseSxy / rtcPhaseSxx);
  if (sse < 0.0) sse = 0.0;
  return sqrt(sse / (double)(rtcPhaseSamplesAccepted - 2));
}

void resetRtcPhaseRegression() {
  rtcPhaseSamplesAccepted = 0;
  rtcPhaseRejectedHighRtt = 0;
  rtcPhaseRejectedNoSqw = 0;
  rtcPhaseRejectedBadTimestamp = 0;
  rtcPhaseRejectedNonFinite = 0;
  rtcPhaseRejectedResidual = 0;
  rtcPhaseBaseRaw = NAN;
  rtcPhaseBaseNtp = NAN;
  rtcPhaseFirstRaw = NAN;
  rtcPhaseLastRaw = NAN;
  rtcPhaseMeanX = 0.0;
  rtcPhaseMeanY = 0.0;
  rtcPhaseSxx = 0.0;
  rtcPhaseSxy = 0.0;
  rtcPhaseSyy = 0.0;
  rtcPhaseSlopeNtpPerSqw = NAN;
  rtcDriftVsNtpPPM = NAN;
  rtcPhaseResidualSigmaUs = NAN;
  rtcMaxPriorFitResidualUs = 0.0;
  rtcMaxObservedResidualUs = 0.0;
  rtcMaxRejectedResidualUs = 0.0;
  rtcMaxRejectedResidualSample = 0;
}

void addRtcNtpPhasePair(double rawSqwPhase, double ntpMidpointEpoch) {
  if (!isfinite(rawSqwPhase) || !isfinite(ntpMidpointEpoch)) {
    rtcPhaseRejectedNonFinite++;
    return;
  }
  if (rtcPhaseSamplesAccepted == 0) {
    rtcPhaseBaseRaw = rawSqwPhase;
    rtcPhaseBaseNtp = ntpMidpointEpoch;
    rtcPhaseFirstRaw = rawSqwPhase;
  }
  double x = rawSqwPhase - rtcPhaseBaseRaw;
  double y = ntpMidpointEpoch - rtcPhaseBaseNtp;
  if (!isfinite(x) || !isfinite(y)) {
    rtcPhaseRejectedNonFinite++;
    return;
  }

  bool residualGateReady =
      rtcPhaseSamplesAccepted >= RTC_PHASE_OUTLIER_MIN_SAMPLES &&
      isfinite(rtcPhaseBaseNtp) &&
      (ntpMidpointEpoch - rtcPhaseBaseNtp) >= RTC_PHASE_OUTLIER_MIN_SPAN_SECONDS;
  if (residualGateReady && isfinite(rtcPhaseSlopeNtpPerSqw) &&
      rtcPhaseSlopeNtpPerSqw > 0.0) {
    double predictedY = rtcPhaseMeanY + rtcPhaseSlopeNtpPerSqw * (x - rtcPhaseMeanX);
    double absResidual = fabs(y - predictedY);
    uint32_t residualMeasurementNumber = rtcPhaseSamplesAccepted + rtcPhaseRejectedResidual + 1;
    if (isfinite(absResidual) && absResidual * 1000000.0 > rtcMaxObservedResidualUs) {
      rtcMaxObservedResidualUs = absResidual * 1000000.0;
    }
    if (isfinite(absResidual) && absResidual <= 5.0 &&
        absResidual * 1000000.0 > rtcMaxPriorFitResidualUs) {
      rtcMaxPriorFitResidualUs = absResidual * 1000000.0;
    }
    double sigmaSec = currentRtcPhaseResidualSigmaSeconds();
    if (!isfinite(sigmaSec) || sigmaSec < 0.0) sigmaSec = 0.0;
    double limitSec = fmax(RTC_PHASE_OUTLIER_FLOOR_SEC,
                           RTC_PHASE_OUTLIER_SIGMA_MULTIPLIER * sigmaSec);
    if (absResidual > limitSec) {
      if (isfinite(absResidual) && absResidual * 1000000.0 > rtcMaxRejectedResidualUs) {
        rtcMaxRejectedResidualUs = absResidual * 1000000.0;
        rtcMaxRejectedResidualSample = residualMeasurementNumber;
      }
      rtcPhaseRejectedResidual++;
      return;
    }
  }

  uint32_t nextCount = rtcPhaseSamplesAccepted + 1;
  double dx = x - rtcPhaseMeanX;
  double dy = y - rtcPhaseMeanY;
  rtcPhaseMeanX += dx / (double)nextCount;
  rtcPhaseMeanY += dy / (double)nextCount;
  rtcPhaseSxx += dx * (x - rtcPhaseMeanX);
  rtcPhaseSxy += dx * (y - rtcPhaseMeanY);
  rtcPhaseSyy += dy * (y - rtcPhaseMeanY);
  rtcPhaseSamplesAccepted = nextCount;
  rtcPhaseLastRaw = rawSqwPhase;
  if (cumulativeRtcDriftStarted) {
    cumulativeRtcLastAcceptedMillis = millis();
    cumulativeRtcHasAcceptedPhase = true;
  }

  rtcPhaseSlopeNtpPerSqw = NAN;
  rtcDriftVsNtpPPM = NAN;
  rtcPhaseResidualSigmaUs = NAN;
  if (rtcPhaseSamplesAccepted >= 3 && isfinite(rtcPhaseSxx) &&
      rtcPhaseSxx > 0.0 && isfinite(rtcPhaseSxy)) {
    double calculatedSlope = rtcPhaseSxy / rtcPhaseSxx;
    if (isfinite(calculatedSlope) && calculatedSlope > 0.0) {
      double calculatedDriftPPM = (1.0 / calculatedSlope - 1.0) * 1000000.0;
      if (isfinite(calculatedDriftPPM)) {
        rtcPhaseSlopeNtpPerSqw = calculatedSlope;
        rtcDriftVsNtpPPM = calculatedDriftPPM;
        double sigmaSec = currentRtcPhaseResidualSigmaSeconds();
        if (isfinite(sigmaSec) && sigmaSec >= 0.0 &&
            isfinite(sigmaSec * 1000000.0)) {
          rtcPhaseResidualSigmaUs = sigmaSec * 1000000.0;
        }
      }
    }
  }

  // Keep the existing RTC-discipline diagnostic tied to the new direct RTC/NTP estimate.
  double phaseSpan = rtcPhaseLastRaw - rtcPhaseFirstRaw;
  if (rtcPhaseSamplesAccepted >= MIN_RTC_RECOMMENDATION_SAMPLES &&
      phaseSpan >= MIN_RTC_RECOMMENDATION_SPAN_SECONDS &&
      isfinite(rtcDriftVsNtpPPM)) {
    updateRtcDisciplineEstimate(rtcDriftVsNtpPPM);

  }

  // Integrate only the NEW, non-overlapping SQW phase interval. The active
  // regression slope is NTP seconds per RTC/SQW second. Therefore
  // (1 - slope) * elapsed SQW seconds is RTC gain relative to NTP:
  // positive means the RTC is fast; negative means it is slow.
  // During ordinary NTP-server changes, retain the last valid slope while the
  // selected server rebuilds its fit. Explicit RTC-register-change handlers
  // invalidate all Method B fits and set cumulativeRtcAwaitingFreshSlope.
  if (!cumulativeRtcDriftStarted) {
    cumulativeRtcDriftStarted = true;
    cumulativeRtcStartRaw = rawSqwPhase;
    cumulativeRtcLatestRaw = rawSqwPhase;
    cumulativeRtcLastIntegratedRaw = rawSqwPhase;
    cumulativeRtcStartNtpEpoch = ntpMidpointEpoch;
    cumulativeRtcLastElapsedUpdateMillis = millis();
    cumulativeRtcElapsedSeconds = 0.0;
    cumulativeRtcLastAcceptedMillis = cumulativeRtcLastElapsedUpdateMillis;
    cumulativeRtcHasAcceptedPhase = true;
    cumulativeRtcDriftSeconds = 0.0;
    cumulativeRtcIntegratedIntervals = 0;
  } else {
    cumulativeRtcLatestRaw = rawSqwPhase;
    double currentRegressionSpan = rtcPhaseLastRaw - rtcPhaseFirstRaw;
    // Do not use a three-point preliminary slope for cumulative drift. Require
    // the same Method B qualification used for the formal recommendation:
    // at least 30 accepted samples spanning at least 30 minutes.
    bool currentSlopeValid =
        isfinite(rtcPhaseSlopeNtpPerSqw) &&
        rtcPhaseSlopeNtpPerSqw > 0.0 &&
        rtcPhaseSamplesAccepted >= MIN_RTC_RECOMMENDATION_SAMPLES &&
        isfinite(currentRegressionSpan) &&
        currentRegressionSpan >= MIN_RTC_RECOMMENDATION_SPAN_SECONDS;
    double intervalSpan = isfinite(cumulativeRtcLastIntegratedRaw)
                            ? rawSqwPhase - cumulativeRtcLastIntegratedRaw
                            : NAN;

    if (cumulativeRtcAwaitingFreshSlope) {
      // An aging-register write changes the oscillator rate, while writing the
      // RTC seconds register resets its countdown chain and may disturb the
      // phase reference. Preserve accumulated drift, but wait for a fresh
      // Method B slope. The first new phase pair establishes the new anchor.
      if (!isfinite(cumulativeRtcLastIntegratedRaw)) {
        cumulativeRtcLastIntegratedRaw = rawSqwPhase;
      } else if (currentSlopeValid) {
        if (isfinite(intervalSpan) && intervalSpan > 0.0) {
          cumulativeRtcDriftSeconds +=
              (1.0 - rtcPhaseSlopeNtpPerSqw) * intervalSpan;
          cumulativeRtcIntegratedElapsedSeconds += intervalSpan;
          cumulativeRtcIntegratedIntervals++;
        }
        cumulativeRtcLastIntegratedRaw = rawSqwPhase;
        cumulativeRtcAwaitingFreshSlope = false;
      }
    } else {
      // During ordinary NTP-server changes, retain the existing behavior of
      // using the last good slope while the selected server rebuilds its fit.
      double intervalSlope = currentSlopeValid
                               ? rtcPhaseSlopeNtpPerSqw
                               : cumulativeRtcLastGoodSlope;
      if (isfinite(intervalSlope) && intervalSlope > 0.0 &&
          isfinite(intervalSpan) && intervalSpan > 0.0) {
        cumulativeRtcDriftSeconds += (1.0 - intervalSlope) * intervalSpan;
        cumulativeRtcIntegratedElapsedSeconds += intervalSpan;
        cumulativeRtcLastIntegratedRaw = rawSqwPhase;
        cumulativeRtcIntegratedIntervals++;
      }
    }
  }
  // Retain only a fully qualified slope for use during ordinary NTP-server
  // switches. Preliminary fits are deliberately not promoted to the fallback.
  double finalRegressionSpan = rtcPhaseLastRaw - rtcPhaseFirstRaw;
  if (isfinite(rtcPhaseSlopeNtpPerSqw) && rtcPhaseSlopeNtpPerSqw > 0.0 &&
      rtcPhaseSamplesAccepted >= MIN_RTC_RECOMMENDATION_SAMPLES &&
      isfinite(finalRegressionSpan) &&
      finalRegressionSpan >= MIN_RTC_RECOMMENDATION_SPAN_SECONDS) {
    cumulativeRtcLastGoodSlope = rtcPhaseSlopeNtpPerSqw;
  }
}

void addNtpPair(double localSeconds, double ntpSeconds) {
  uint32_t nextCount = ntpSamplesAccepted + 1;
  if (ntpSamplesAccepted == 0) {
    firstNtpLocalSeconds = localSeconds;
    sqwIntervalSpanStartPpmSum = sqwIntervalPpmSum;
    sqwIntervalSpanStartWindowCount = sqwIntervalWindowCount;
    sqwIntervalSpanStartValid = true;
  }
  sqwIntervalSpanEndPpmSum = sqwIntervalPpmSum;
  sqwIntervalSpanEndWindowCount = sqwIntervalWindowCount;
  double dx = localSeconds - regressionMeanLocal;
  double dy = ntpSeconds - regressionMeanNtp;
  regressionMeanLocal += dx / (double)nextCount;
  regressionMeanNtp += dy / (double)nextCount;
  regressionSxx += dx * (localSeconds - regressionMeanLocal);
  regressionSxy += dx * (ntpSeconds - regressionMeanNtp);
  ntpSamplesAccepted = nextCount;
  lastNtpLocalSeconds = localSeconds;

  if (ntpSamplesAccepted < MIN_REGRESSION_SAMPLES || regressionSxx <= 0.0) {
    espEstimateValid = false; espDriftStable = false;
    espDriftStabilityReferencePPM = NAN; espDriftStabilityReferenceLocalSeconds = NAN;
    espDriftLastCheckpointPPM = NAN; espDriftLastCheckpointLocalSeconds = NAN;
    return;
  }
  double ntpPerLocal = regressionSxy / regressionSxx;
  if (!isfinite(ntpPerLocal) || ntpPerLocal <= 0.0) {
    espEstimateValid = false; espDriftStable = false;
    espDriftStabilityReferencePPM = NAN; espDriftStabilityReferenceLocalSeconds = NAN;
    espDriftLastCheckpointPPM = NAN; espDriftLastCheckpointLocalSeconds = NAN;
    return;
  }
  double calculatedDriftPPM = (1.0 / ntpPerLocal - 1.0) * 1000000.0;
  if (!isfinite(calculatedDriftPPM)) {
    espEstimateValid = false; espDriftStable = false;
    espDriftStabilityReferencePPM = NAN; espDriftStabilityReferenceLocalSeconds = NAN;
    espDriftLastCheckpointPPM = NAN; espDriftLastCheckpointLocalSeconds = NAN;
    return;
  }
  espTimerDriftPPM = calculatedDriftPPM;
  espEstimateValid = false;
  if (fabs(espTimerDriftPPM) > MAX_ESP_TIMER_DRIFT_PPM) {
    espDriftStable = false; espDriftStabilityReferencePPM = NAN;
    espDriftStabilityReferenceLocalSeconds = NAN; espDriftLastCheckpointPPM = NAN;
    espDriftLastCheckpointLocalSeconds = NAN;
    return;
  }
  double measurementSpanSeconds = lastNtpLocalSeconds - firstNtpLocalSeconds;
  if (!isfinite(measurementSpanSeconds) || measurementSpanSeconds < MIN_ESP_TIMER_SPAN_SECONDS) {
    espDriftStable = false; espDriftStabilityReferencePPM = NAN;
    espDriftStabilityReferenceLocalSeconds = NAN; espDriftLastCheckpointPPM = NAN;
    espDriftLastCheckpointLocalSeconds = NAN;
    return;
  }
  if (!isfinite(espDriftStabilityReferencePPM) ||
      !isfinite(espDriftStabilityReferenceLocalSeconds) ||
      !isfinite(espDriftLastCheckpointPPM) ||
      !isfinite(espDriftLastCheckpointLocalSeconds)) {
    espDriftStabilityReferencePPM = espTimerDriftPPM;
    espDriftStabilityReferenceLocalSeconds = lastNtpLocalSeconds;
    espDriftLastCheckpointPPM = espTimerDriftPPM;
    espDriftLastCheckpointLocalSeconds = lastNtpLocalSeconds;
    espDriftStable = false;
    return;
  }
  double changeFromReference = fabs(espTimerDriftPPM - espDriftStabilityReferencePPM);
  double changeFromCheckpoint = fabs(espTimerDriftPPM - espDriftLastCheckpointPPM);
  if (changeFromReference > ESP_TIMER_STABILITY_TOLERANCE_PPM ||
      changeFromCheckpoint > ESP_TIMER_STABILITY_TOLERANCE_PPM) {
    espDriftStable = false;
    espDriftStabilityReferencePPM = espTimerDriftPPM;
    espDriftStabilityReferenceLocalSeconds = lastNtpLocalSeconds;
    espDriftLastCheckpointPPM = espTimerDriftPPM;
    espDriftLastCheckpointLocalSeconds = lastNtpLocalSeconds;
    return;
  }
  double checkpointSpan = lastNtpLocalSeconds - espDriftLastCheckpointLocalSeconds;
  if (checkpointSpan >= ESP_TIMER_STABILITY_CHECK_SECONDS) {
    espDriftStable = true;
    espDriftLastCheckpointPPM = espTimerDriftPPM;
    espDriftLastCheckpointLocalSeconds = lastNtpLocalSeconds;
  }
  espEstimateValid = espDriftStable;
}

void clearActiveServerCalibrationState() {
  ntpSamplesAccepted = 0; regressionMeanLocal = 0.0; regressionMeanNtp = 0.0;
  regressionSxx = 0.0; regressionSxy = 0.0;
  firstNtpLocalSeconds = NAN; lastNtpLocalSeconds = NAN;
  espTimerDriftPPM = NAN; espEstimateValid = false;
  espDriftStabilityReferencePPM = NAN; espDriftStabilityReferenceLocalSeconds = NAN;
  espDriftLastCheckpointPPM = NAN; espDriftLastCheckpointLocalSeconds = NAN;
  espDriftStable = false;
  sqwIntervalCurrentServerPpmSum = 0.0; sqwIntervalCurrentServerWindowCount = 0;
  sqwIntervalCurrentServerFirstWindowMs = 0; sqwIntervalCurrentServerHaveFirstWindow = false;
  sqwIntervalSpanStartPpmSum = 0.0; sqwIntervalSpanStartWindowCount = 0;
  sqwIntervalSpanEndPpmSum = 0.0; sqwIntervalSpanEndWindowCount = 0;
  sqwIntervalSpanStartValid = false;
  resetRtcPhaseRegression();
  ntpResumeCheckPending = false;
}

struct ServerCalibrationState {
  uint32_t ntpSamplesAccepted;
  double regressionMeanLocal, regressionMeanNtp, regressionSxx, regressionSxy;
  double firstNtpLocalSeconds, lastNtpLocalSeconds, espTimerDriftPPM;
  bool espEstimateValid;
  double espDriftStabilityReferencePPM, espDriftStabilityReferenceLocalSeconds;
  double espDriftLastCheckpointPPM, espDriftLastCheckpointLocalSeconds;
  bool espDriftStable;
  double sqwIntervalCurrentServerPpmSum;
  uint32_t sqwIntervalCurrentServerWindowCount, sqwIntervalCurrentServerFirstWindowMs;
  bool sqwIntervalCurrentServerHaveFirstWindow;
  double sqwIntervalSpanStartPpmSum;
  uint32_t sqwIntervalSpanStartWindowCount;
  double sqwIntervalSpanEndPpmSum;
  uint32_t sqwIntervalSpanEndWindowCount;
  bool sqwIntervalSpanStartValid;
  uint32_t rtcPhaseSamplesAccepted, rtcPhaseRejectedHighRtt, rtcPhaseRejectedNoSqw;
  uint32_t rtcPhaseRejectedBadTimestamp, rtcPhaseRejectedNonFinite, rtcPhaseRejectedResidual;
  double rtcPhaseBaseRaw, rtcPhaseBaseNtp, rtcPhaseFirstRaw, rtcPhaseLastRaw;
  double rtcPhaseMeanX, rtcPhaseMeanY, rtcPhaseSxx, rtcPhaseSxy, rtcPhaseSyy;
  double rtcPhaseSlopeNtpPerSqw, rtcDriftVsNtpPPM, rtcPhaseResidualSigmaUs, rtcMaxPriorFitResidualUs;
  double rtcMaxObservedResidualUs, rtcMaxRejectedResidualUs;
  uint32_t rtcMaxRejectedResidualSample;
  bool resumeCheckPending;
};
ServerCalibrationState ntpCalibrationState[NTP_SERVER_COUNT];
bool ntpCalibrationStateInitialized[NTP_SERVER_COUNT] = {false, false, false};

// Clear only Method B data in a saved NTP-server state. Method A and its
// stability tracking are deliberately left untouched.
void resetSavedRtcPhaseRegression(uint8_t serverIndex) {
  if (serverIndex >= NTP_SERVER_COUNT) return;
  ServerCalibrationState &v = ntpCalibrationState[serverIndex];
  v.rtcPhaseSamplesAccepted = 0;
  v.rtcPhaseRejectedHighRtt = 0;
  v.rtcPhaseRejectedNoSqw = 0;
  v.rtcPhaseRejectedBadTimestamp = 0;
  v.rtcPhaseRejectedNonFinite = 0;
  v.rtcPhaseRejectedResidual = 0;
  v.rtcPhaseBaseRaw = NAN;
  v.rtcPhaseBaseNtp = NAN;
  v.rtcPhaseFirstRaw = NAN;
  v.rtcPhaseLastRaw = NAN;
  v.rtcPhaseMeanX = 0.0;
  v.rtcPhaseMeanY = 0.0;
  v.rtcPhaseSxx = 0.0;
  v.rtcPhaseSxy = 0.0;
  v.rtcPhaseSyy = 0.0;
  v.rtcPhaseSlopeNtpPerSqw = NAN;
  v.rtcDriftVsNtpPPM = NAN;
  v.rtcPhaseResidualSigmaUs = NAN;
  v.rtcMaxPriorFitResidualUs = 0.0;
  v.rtcMaxObservedResidualUs = 0.0;
  v.rtcMaxRejectedResidualUs = 0.0;
  v.rtcMaxRejectedResidualSample = 0;
}

// Invalidate Method B data after an RTC register operation that can change
// the relationship between the SQW phase observations and the timebase.
// Keep the cumulative drift total, original start point, total elapsed history,
// and the accumulated duration of intervals already integrated. Method A is
// independent of the RTC SQW phase and is deliberately untouched.
void resetMethodBForRtcPhaseDiscontinuity() {
  resetRtcPhaseRegression();

  // A server switch can restore cached Method B values. Clear those cached
  // fits too, otherwise a pre-event slope could reappear after failover.
  for (uint8_t i = 0; i < NTP_SERVER_COUNT; i++) {
    if (ntpCalibrationStateInitialized[i]) {
      resetSavedRtcPhaseRegression(i);
    }
  }

  // Never integrate across the register-write boundary using the old slope.
  // The first accepted post-event phase pair will establish a new anchor.
  cumulativeRtcLastGoodSlope = NAN;
  cumulativeRtcAwaitingFreshSlope = cumulativeRtcDriftStarted;
  if (cumulativeRtcDriftStarted) {
    double currentSqwPhase;
    if (getSqwPhaseCoordinate(currentSqwPhase)) {
      cumulativeRtcLatestRaw = currentSqwPhase;
    }
    cumulativeRtcLastIntegratedRaw = NAN;
  }

  // Do not allow an NTP request whose SQW request edge predates the register
  // operation to contribute a mixed pre/post-event Method B phase pair.
  ntpRequestSqwPhaseValid = false;

  // This separate predictor is based on successive whole-second RTC/NTP
  // offsets. A time rewrite is a discontinuity for that predictor too.
  rtcLearnedPPM = 0.0;
  rtcObservedPPM = 0.0;
  rtcDisciplineSamples = 0;
  rtcDisciplineReady = false;
  lastDisciplineNtpEpoch = 0;
  lastDisciplineRtcError = 0.0;
}

// Called after RTClib writes the RTC calendar time. The DS3231M datasheet
// states that writing the seconds register resets its countdown chain, so
// discard any Method B fit that could span that register-write boundary.
void handleRtcCalendarTimeCorrection() {
  resetMethodBForRtcPhaseDiscontinuity();
  Serial.println(F("RTC calendar time correction: Method B regression restarted."));
  Serial.println(F("Cumulative drift total and measured accumulation time retained; unmeasured gap excluded until Method B reacquires."));
}

// Called only after an aging-register write that changed the value, or when
// a write may have occurred but readback could not confirm the final value.
// Restart the Method A SQW measurement span and Method B phase fit so neither
// recommendation combines samples from different oscillator trim settings.
// The independent ESP timer estimate and cumulative drift history are retained.
void handleRtcAgingRegisterChange() {
  resetMethodBForRtcPhaseDiscontinuity();

  // Method A's SQW interval sums are lifetime diagnostics. Move the start/end
  // baselines to the current totals so its recommendation uses only windows
  // captured after the aging-register adjustment.
  const double methodABaselinePpmSum = sqwIntervalPpmSum;
  const uint32_t methodABaselineWindowCount = sqwIntervalWindowCount;
  sqwIntervalLatestPPM = NAN;
  sqwIntervalCurrentServerPpmSum = 0.0;
  sqwIntervalCurrentServerWindowCount = 0;
  sqwIntervalCurrentServerFirstWindowMs = 0;
  sqwIntervalCurrentServerHaveFirstWindow = false;
  sqwIntervalSpanStartPpmSum = methodABaselinePpmSum;
  sqwIntervalSpanStartWindowCount = methodABaselineWindowCount;
  sqwIntervalSpanEndPpmSum = methodABaselinePpmSum;
  sqwIntervalSpanEndWindowCount = methodABaselineWindowCount;
  sqwIntervalSpanStartValid = true;

  // Apply the same fresh Method A baseline to every cached NTP server without
  // discarding that server's independent ESP timer regression or stability.
  for (uint8_t i = 0; i < NTP_SERVER_COUNT; i++) {
    if (!ntpCalibrationStateInitialized[i]) continue;
    ServerCalibrationState &v = ntpCalibrationState[i];
    v.sqwIntervalCurrentServerPpmSum = 0.0;
    v.sqwIntervalCurrentServerWindowCount = 0;
    v.sqwIntervalCurrentServerFirstWindowMs = 0;
    v.sqwIntervalCurrentServerHaveFirstWindow = false;
    v.sqwIntervalSpanStartPpmSum = methodABaselinePpmSum;
    v.sqwIntervalSpanStartWindowCount = methodABaselineWindowCount;
    v.sqwIntervalSpanEndPpmSum = methodABaselinePpmSum;
    v.sqwIntervalSpanEndWindowCount = methodABaselineWindowCount;
    v.sqwIntervalSpanStartValid = true;
  }

  Serial.println(F("Aging-register change detected: Method A SQW span and Method B regression restarted."));
  Serial.println(F("Independent ESP timer calibration and cumulative RTC drift history retained; cumulative drift waits for a fresh Method B slope."));
}

void saveServerCalibrationState(uint8_t i) {
  if (i >= NTP_SERVER_COUNT) return;
  ServerCalibrationState &v = ntpCalibrationState[i];
  v.ntpSamplesAccepted=ntpSamplesAccepted; v.regressionMeanLocal=regressionMeanLocal;
  v.regressionMeanNtp=regressionMeanNtp; v.regressionSxx=regressionSxx; v.regressionSxy=regressionSxy;
  v.firstNtpLocalSeconds=firstNtpLocalSeconds; v.lastNtpLocalSeconds=lastNtpLocalSeconds;
  v.espTimerDriftPPM=espTimerDriftPPM; v.espEstimateValid=espEstimateValid;
  v.espDriftStabilityReferencePPM=espDriftStabilityReferencePPM;
  v.espDriftStabilityReferenceLocalSeconds=espDriftStabilityReferenceLocalSeconds;
  v.espDriftLastCheckpointPPM=espDriftLastCheckpointPPM;
  v.espDriftLastCheckpointLocalSeconds=espDriftLastCheckpointLocalSeconds; v.espDriftStable=espDriftStable;
  v.sqwIntervalCurrentServerPpmSum=sqwIntervalCurrentServerPpmSum;
  v.sqwIntervalCurrentServerWindowCount=sqwIntervalCurrentServerWindowCount;
  v.sqwIntervalCurrentServerFirstWindowMs=sqwIntervalCurrentServerFirstWindowMs;
  v.sqwIntervalCurrentServerHaveFirstWindow=sqwIntervalCurrentServerHaveFirstWindow;
  v.sqwIntervalSpanStartPpmSum=sqwIntervalSpanStartPpmSum;
  v.sqwIntervalSpanStartWindowCount=sqwIntervalSpanStartWindowCount;
  v.sqwIntervalSpanEndPpmSum=sqwIntervalSpanEndPpmSum;
  v.sqwIntervalSpanEndWindowCount=sqwIntervalSpanEndWindowCount;
  v.sqwIntervalSpanStartValid=sqwIntervalSpanStartValid;
  v.rtcPhaseSamplesAccepted=rtcPhaseSamplesAccepted; v.rtcPhaseRejectedHighRtt=rtcPhaseRejectedHighRtt;
  v.rtcPhaseRejectedNoSqw=rtcPhaseRejectedNoSqw; v.rtcPhaseRejectedBadTimestamp=rtcPhaseRejectedBadTimestamp;
  v.rtcPhaseRejectedNonFinite=rtcPhaseRejectedNonFinite; v.rtcPhaseRejectedResidual=rtcPhaseRejectedResidual;
  v.rtcPhaseBaseRaw=rtcPhaseBaseRaw; v.rtcPhaseBaseNtp=rtcPhaseBaseNtp;
  v.rtcPhaseFirstRaw=rtcPhaseFirstRaw; v.rtcPhaseLastRaw=rtcPhaseLastRaw;
  v.rtcPhaseMeanX=rtcPhaseMeanX; v.rtcPhaseMeanY=rtcPhaseMeanY; v.rtcPhaseSxx=rtcPhaseSxx;
  v.rtcPhaseSxy=rtcPhaseSxy; v.rtcPhaseSyy=rtcPhaseSyy;
  v.rtcPhaseSlopeNtpPerSqw=rtcPhaseSlopeNtpPerSqw; v.rtcDriftVsNtpPPM=rtcDriftVsNtpPPM;
  v.rtcPhaseResidualSigmaUs=rtcPhaseResidualSigmaUs; v.rtcMaxPriorFitResidualUs=rtcMaxPriorFitResidualUs;
  v.rtcMaxObservedResidualUs=rtcMaxObservedResidualUs; v.rtcMaxRejectedResidualUs=rtcMaxRejectedResidualUs;
  v.rtcMaxRejectedResidualSample=rtcMaxRejectedResidualSample;
  v.resumeCheckPending=ntpResumeCheckPending; ntpCalibrationStateInitialized[i]=true;
}

void restoreServerCalibrationState(uint8_t i) {
  if (i >= NTP_SERVER_COUNT) return;
  if (!ntpCalibrationStateInitialized[i]) { clearActiveServerCalibrationState(); ntpCalibrationStateInitialized[i]=true; return; }
  const ServerCalibrationState &v=ntpCalibrationState[i];
  ntpSamplesAccepted=v.ntpSamplesAccepted; regressionMeanLocal=v.regressionMeanLocal;
  regressionMeanNtp=v.regressionMeanNtp; regressionSxx=v.regressionSxx; regressionSxy=v.regressionSxy;
  firstNtpLocalSeconds=v.firstNtpLocalSeconds; lastNtpLocalSeconds=v.lastNtpLocalSeconds;
  espTimerDriftPPM=v.espTimerDriftPPM; espEstimateValid=v.espEstimateValid;
  espDriftStabilityReferencePPM=v.espDriftStabilityReferencePPM;
  espDriftStabilityReferenceLocalSeconds=v.espDriftStabilityReferenceLocalSeconds;
  espDriftLastCheckpointPPM=v.espDriftLastCheckpointPPM;
  espDriftLastCheckpointLocalSeconds=v.espDriftLastCheckpointLocalSeconds; espDriftStable=v.espDriftStable;
  sqwIntervalCurrentServerPpmSum=v.sqwIntervalCurrentServerPpmSum;
  sqwIntervalCurrentServerWindowCount=v.sqwIntervalCurrentServerWindowCount;
  sqwIntervalCurrentServerFirstWindowMs=v.sqwIntervalCurrentServerFirstWindowMs;
  sqwIntervalCurrentServerHaveFirstWindow=v.sqwIntervalCurrentServerHaveFirstWindow;
  sqwIntervalSpanStartPpmSum=v.sqwIntervalSpanStartPpmSum;
  sqwIntervalSpanStartWindowCount=v.sqwIntervalSpanStartWindowCount;
  sqwIntervalSpanEndPpmSum=v.sqwIntervalSpanEndPpmSum;
  sqwIntervalSpanEndWindowCount=v.sqwIntervalSpanEndWindowCount;
  sqwIntervalSpanStartValid=v.sqwIntervalSpanStartValid;
  rtcPhaseSamplesAccepted=v.rtcPhaseSamplesAccepted; rtcPhaseRejectedHighRtt=v.rtcPhaseRejectedHighRtt;
  rtcPhaseRejectedNoSqw=v.rtcPhaseRejectedNoSqw; rtcPhaseRejectedBadTimestamp=v.rtcPhaseRejectedBadTimestamp;
  rtcPhaseRejectedNonFinite=v.rtcPhaseRejectedNonFinite; rtcPhaseRejectedResidual=v.rtcPhaseRejectedResidual;
  rtcPhaseBaseRaw=v.rtcPhaseBaseRaw; rtcPhaseBaseNtp=v.rtcPhaseBaseNtp;
  rtcPhaseFirstRaw=v.rtcPhaseFirstRaw; rtcPhaseLastRaw=v.rtcPhaseLastRaw;
  rtcPhaseMeanX=v.rtcPhaseMeanX; rtcPhaseMeanY=v.rtcPhaseMeanY; rtcPhaseSxx=v.rtcPhaseSxx;
  rtcPhaseSxy=v.rtcPhaseSxy; rtcPhaseSyy=v.rtcPhaseSyy;
  rtcPhaseSlopeNtpPerSqw=v.rtcPhaseSlopeNtpPerSqw; rtcDriftVsNtpPPM=v.rtcDriftVsNtpPPM;
  rtcPhaseResidualSigmaUs=v.rtcPhaseResidualSigmaUs; rtcMaxPriorFitResidualUs=v.rtcMaxPriorFitResidualUs;
  rtcMaxObservedResidualUs=v.rtcMaxObservedResidualUs; rtcMaxRejectedResidualUs=v.rtcMaxRejectedResidualUs;
  rtcMaxRejectedResidualSample=v.rtcMaxRejectedResidualSample;
  ntpResumeCheckPending=v.resumeCheckPending;
}

void switchActiveNtpServer(uint8_t newIndex, bool validateResume=true) {
  if (newIndex >= NTP_SERVER_COUNT || newIndex == ntpServerIndex) return;
  uint8_t oldIndex=ntpServerIndex;
  saveServerCalibrationState(oldIndex);
  bool hadSaved=ntpCalibrationStateInitialized[newIndex];
  ntpServerIndex=newIndex;
  restoreServerCalibrationState(newIndex);
  if (validateResume && hadSaved) ntpResumeCheckPending=true;
}

void resetEspTimerStabilityForResume() {
  espEstimateValid=false; espDriftStable=false;
  espDriftStabilityReferencePPM=NAN; espDriftStabilityReferenceLocalSeconds=NAN;
  espDriftLastCheckpointPPM=NAN; espDriftLastCheckpointLocalSeconds=NAN;
}

uint32_t methodASqwSpanWindowCount() {
  if (!sqwIntervalSpanStartValid || sqwIntervalSpanEndWindowCount < sqwIntervalSpanStartWindowCount) return 0;
  return sqwIntervalSpanEndWindowCount - sqwIntervalSpanStartWindowCount;
}

double methodASqwSpanMeanPPM() {
  uint32_t count=methodASqwSpanWindowCount();
  if (!count) return NAN;
  double sum=sqwIntervalSpanEndPpmSum-sqwIntervalSpanStartPpmSum;
  if (!isfinite(sum)) return NAN;
  double mean=sum/(double)count;
  return isfinite(mean) ? mean : NAN;
}

double timerCorrectedSqwIntervalDriftPPM() {
  uint32_t count=methodASqwSpanWindowCount();
  double meanS=methodASqwSpanMeanPPM();
  if (!espEstimateValid || !isfinite(espTimerDriftPPM) ||
      count < MIN_SQW_CROSSCHECK_WINDOWS || !isfinite(meanS)) return NAN;
  double timerRate=1.0+espTimerDriftPPM/1000000.0;
  double measuredRate=1.0+meanS/1000000.0;
  if (!isfinite(timerRate) || !isfinite(measuredRate) || timerRate<=0.0 || measuredRate<=0.0 ||
      fabs(espTimerDriftPPM)>1000.0 || fabs(meanS)>1000.0) return NAN;
  double result=(timerRate/measuredRate-1.0)*1000000.0;
  return isfinite(result) ? result : NAN;
}

void calculateDht24HourStats() {
  if (dhtRollingCount == 0) {
    return;
  }

  float minTemp = 999.0;
  float maxTemp = -999.0;
  float minHum = 999.0;
  float maxHum = -999.0;


  for (uint8_t i = 0; i < dhtRollingCount; i++) {
    if (dhtRolling[i].tempF < minTemp)
      minTemp = dhtRolling[i].tempF;

    if (dhtRolling[i].tempF > maxTemp)
      maxTemp = dhtRolling[i].tempF;


    if (dhtRolling[i].humidity < minHum)
      minHum = dhtRolling[i].humidity;

    if (dhtRolling[i].humidity > maxHum)
      maxHum = dhtRolling[i].humidity;
  }


  dht24HourMinTempF = minTemp;
  dht24HourMaxTempF = maxTemp;
  dht24HourMinHumid = minHum;
  dht24HourMaxHumid = maxHum;
}
// FOR DEBUGGING ONLY. WARNING: This is a function to clear the file system!!!
void clearStatisticsFiles() {
  Serial.println(F("Deleting statistics files..."));

  //LittleFS.remove("/dht_lifetime.dat");
  //LittleFS.remove("/dht_rolling.dat");
  //LittleFS.remove("/stats.dat");
  //LittleFS.remove("/write_stats.dat");

  Serial.println(F("Statistics files deleted"));
}

void updateWifiRssiStatistics() {
  if (WiFi.status() != WL_CONNECTED)
    return;

  wifiRssiCurrent = WiFi.RSSI();

  // First reading initialization
  if (wifiRssiSamples == 0) {
    wifiRssiMin = wifiRssiCurrent;
    wifiRssiMax = wifiRssiCurrent;
  }

  if (wifiRssiCurrent < wifiRssiMin)
    wifiRssiMin = wifiRssiCurrent;

  if (wifiRssiCurrent > wifiRssiMax)
    wifiRssiMax = wifiRssiCurrent;


  wifiRssiTotal += wifiRssiCurrent;
  wifiRssiSamples++;

  wifiRssiAverage =
    (float)wifiRssiTotal / wifiRssiSamples;
}

const __FlashStringHelper* getRssiQuality(int rssi) {
  if (rssi > -50)
    return F("Excellent");

  if (rssi > -60)
    return F("Very Good");

  if (rssi > -70)
    return F("Good");

  if (rssi > -80)
    return F("Weak");

  if (rssi > -90)
    return F("Very Weak");

  return F("Unusable");
}

void loadOtaTimestamp() {
  File file = LittleFS.open("/ota.dat", "r");

  if (file) {
    lastOtaUpdate = file.readString();
    lastOtaUpdate.trim();
    file.close();
  }
}

void saveOtaTimestamp() {
  if (!rtcAvailable)
    return;

  DateTime now = rtc.now();

  char buffer[32];

  snprintf(buffer, sizeof(buffer),
           "%04d-%02d-%02d %02d:%02d:%02d",
           now.year(),
           now.month(),
           now.day(),
           now.hour(),
           now.minute(),
           now.second());

  File file = LittleFS.open("/ota.dat", "w");

  if (file) {
    file.print(buffer);
    file.close();
    lastOtaUpdate = String(buffer);
  }
}

void handleStatusPage() {
  if (!requireWebAuthentication()) return;
  const __FlashStringHelper* rssiQuality = getRssiQuality(wifiRssiCurrent);

  unsigned long uptime = millis() / 1000;
  unsigned long days = uptime / 86400;
  unsigned long hours = (uptime % 86400) / 3600;
  unsigned long minutes = (uptime % 3600) / 60;
  unsigned long seconds = uptime % 60;

  String page;
  page.reserve(3500);

  page += htmlHeader("Matrix Clock Status");

  page += F("<h1 style='text-align:center;'>ESP8266 RTC/NTP MATRIX CLOCK</h1>");

  page += F(
    "<script>"
    "setTimeout(function(){location.reload();},5000);"
    "</script>");

  page += F("<h2>SYSTEM</h2><div class='box'><pre>");

  page += F("\nFirmware Version : ");
  page += FIRMWARE_VERSION;

  page += F("\nLast OTA Update  : ");
  page += lastOtaUpdate;

  page += F("\nCPU Frequency    : ");
  page += String(ESP.getCpuFreqMHz());
  page += F(" MHz");

  page += F("\nChip ID          : ");
  page += String(ESP.getChipId(), HEX);
  page += F("\n");

  page += F("Core Version     : ");
  page += ESP.getCoreVersion();
  page += F("\n");

  page += F("ESP SDK Version  : ");
  page += ESP.getSdkVersion();
  page += F("\n");

  page += F("Uptime           : ");
  page += String(days);
  page += F(" days ");
  page += String(hours);
  page += F(":");
  if (minutes < 10) page += "0";
  page += String(minutes);
  page += F(":");
  if (seconds < 10) page += "0";
  page += String(seconds);

  page += F("\nReset Reason     : ");
  page += ESP.getResetReason();

  // Sample heap after the status-page header and system fields have been built.
  // These ESP8266 Core APIs report the current largest block and fragmentation.
  uint32_t currentFreeHeap = ESP.getFreeHeap();
  uint32_t maxFreeHeapBlock = ESP.getMaxFreeBlockSize();
  uint8_t currentHeapFragmentation = ESP.getHeapFragmentation();

  page += F("\nHeap Free        : ");
  page += String(currentFreeHeap);
  page += F(" bytes");

  page += F("\nHeap Min         : ");
  page += String(lowestFreeHeap);
  page += F(" bytes");

  page += F("\nHeap Max Block   : ");
  page += String(maxFreeHeapBlock);
  page += F(" bytes");

  page += F("\nHeap Fragment.   : ");
  page += String(currentHeapFragmentation);
  page += F(" %");

  page += F("\nLittleFS         : ");
  page += (littleFSAvailable ? "Mounted OK" : "Mounted FAILED");


  page += F("</pre></div>");


  page += F("</div><h2>TIME</h2><div class='box'><pre>");


  uint32_t utcEpoch = rtc.now().unixtime();

  page += F("\nUTC Time   : ");
  page += formatEpochTime(utcEpoch);

  page += F("\nLocal Time : ");
  page += formatLocalEpochTime(utcEpoch);

  // FOR DEBUGGING ONLY.
  // Serial.print(F("RTC RAW = "));
  // Serial.println(formatEpochTime(rtc.now().unixtime()));

  page += F("\nTimezone   : ");
  page += configTimezoneIana;

  page += F("\nTimezone Data : IANA ");
  page += MATRIXCLOCK_TZDB_RELEASE;

  time_t statusEpoch = (time_t)utcEpoch;
  refreshSpecialTimezoneRule((uint32_t)statusEpoch);
  struct tm statusLocalTime;
  bool statusLocalTimeValid = (localtime_r(&statusEpoch, &statusLocalTime) != nullptr);
  page += F("\nDaylight Saving : ");
  if (statusLocalTimeValid) {
    page += (statusLocalTime.tm_isdst > 0) ? "ACTIVE" : "INACTIVE";
  } else {
    page += F("UNAVAILABLE");
  }
  
  page += F("</pre></div><h2>NETWORK</h2><div class='box'><pre>Status   : ");

  page += (WiFi.isConnected() ? "CONNECTED" : "DISCONNECTED");

  page += F("\nSSID     : ");
  page += WiFi.SSID();

  page += F("\nHostname : ");
  page += WiFi.hostname();
  if (mdnsStarted) {
    page += F("\nmDNS URL : http://");
    page += configHostname;
    page += F(".local:");
    page += String(WEBSERVER_PORT);
    page += F("/");
  }

  page += F("\nMAC      : ");
  page += WiFi.macAddress();

  page += F("\nIP       : ");
  page += WiFi.localIP().toString();

  page += F("<br>RSSI     : ");
  page += String(wifiRssiCurrent);
  page += F(" dBm (");
  page += getRssiQuality(wifiRssiCurrent);
  page += F(")");

  page += F("<br>RSSI MIN : ");
  page += String(wifiRssiMin);
  page += F(" dBm");

  page += F("<br>RSSI MAX : ");
  page += String(wifiRssiMax);
  page += F(" dBm");

  page += F("<br>RSSI AVG : ");
  page += String(wifiRssiAverage, 1);
  page += F(" dBm (");
  page += getRssiQuality((int)wifiRssiAverage);
  page += F(")");

  page += F("\nReconnects : ");
  page += String(wifiReconnectCount);

  page += F("</pre>");

  page += F("</pre></div><h2>TEMPERATURE/HUMIDITY</h2><div class='box'><pre>");

  // Current
  page += F("CURRENT CONDITIONS\n");

  page += F("Temperature : ");
  page += String(tempF, 1);
  page += F(" F");

  page += F("\nHumidity    : ");
  page += String(humid, 1);
  page += F(" %");


  // 24-hour low/high
  page += F("\n\n24-HOUR LOW/HIGH\n");
  page += F("Samples  : ");
  page += String(dhtRollingCount);
  page += F(" / ");
  page += String(DHT_ROLLING_SAMPLES);

  page += F("\nInterval : 15 minutes");

  page += F("\nTemp MIN : ");
  page += String(dht24HourMinTempF, 1);
  page += F(" F");

  page += F("\nTemp MAX : ");
  page += String(dht24HourMaxTempF, 1);
  page += F(" F");

  page += F("\nHum MIN  : ");
  page += String(dht24HourMinHumid, 1);
  page += F(" %");

  page += F("\nHum MAX  : ");
  page += String(dht24HourMaxHumid, 1);
  page += F(" %");


  // All time
  page += F("\n\nLIFETIME RECORD LOW/HIGH\n");

  page += F("Temp MIN : ");
  page += String(minTempF, 1);
  page += F(" F ");
  page += formatLocalEpochTime(minTempFTime);

  page += F("\nTemp MAX : ");
  page += String(maxTempF, 1);
  page += F(" F ");
  page += formatLocalEpochTime(maxTempFTime);

  page += F("\nHum MIN  : ");
  page += String(minHumid, 1);
  page += F(" % ");
  page += formatLocalEpochTime(minHumidTime);

  page += F("\nHum MAX  : ");
  page += String(maxHumid, 1);
  page += F(" % ");
  page += formatLocalEpochTime(maxHumidTime);

  page += F("</pre></div>");

  page += F(
"<div class='button-row'>"
"<form action='/' method='get'>"
"<button type='submit'>CONFIGURATION PAGE</button>"
"</form>"

 "<form action='/advanced-status' method='get'>"
  "<button type='submit'>ADVANCED STATUS</button>"
  "</form>"
"</div>"

);

  page += "</body></html>";

  addWebSecurityResponseHeaders();
  server.send(200, "text/html", page);
}


void handleRtcCorrectionThresholdSave() {
  if (!requireWebAuthentication()) return;
  if (!requirePostCsrfToken()) return;
  if (!server.hasArg("rtc_correction_threshold_seconds")) {
    server.send(400, "text/plain", "Missing RTC correction threshold");
    return;
  }

  String submittedValue = server.arg("rtc_correction_threshold_seconds");
  submittedValue.trim();
  long requestedThreshold = submittedValue.toInt();

  if (submittedValue.length() == 0 || requestedThreshold < 0 || requestedThreshold > 10 ||
      String(requestedThreshold) != submittedValue) {
    server.send(400, "text/plain", "RTC correction threshold must be between 0 and 10 seconds");
    return;
  }

  uint8_t previousThreshold = configRtcCorrectionThresholdSeconds;
  configRtcCorrectionThresholdSeconds = (uint8_t)requestedThreshold;

  if (!saveConfig()) {
    configRtcCorrectionThresholdSeconds = previousThreshold;
    server.send(500, "text/plain", "Failed to save RTC correction threshold");
    return;
  }

  Serial.print(F("RTC correction threshold updated to: "));
  Serial.print((unsigned)configRtcCorrectionThresholdSeconds);
  Serial.println(F(" seconds (0 = every successful NTP sync)"));

  server.sendHeader("Location", "/advanced-status");
  server.send(303, "text/plain", "RTC correction threshold saved");
}

void handleAgingRegisterSave() {
  if (!requireWebAuthentication()) return;
  if (!requirePostCsrfToken()) return;
  if (!rtcDetected || !rtcAvailable) {
    server.send(409, "text/plain", "RTC is not detected; aging-register adjustment is unavailable");
    return;
  }

  if (!server.hasArg("aging_register_value")) {
    server.send(400, "text/plain", "Missing aging-register value");
    return;
  }

  String submittedValue = server.arg("aging_register_value");
  submittedValue.trim();
  if (submittedValue.length() == 0) {
    server.send(400, "text/plain", "Enter an aging-register value from -127 to +127");
    return;
  }

  // Accept an optional sign, but require every remaining character to be a digit.
  uint16_t digitStart = (submittedValue[0] == '-' || submittedValue[0] == '+') ? 1 : 0;
  if (digitStart >= submittedValue.length()) {
    server.send(400, "text/plain", "Aging-register value must be a whole number from -127 to +127");
    return;
  }
  for (uint16_t i = digitStart; i < submittedValue.length(); i++) {
    if (submittedValue[i] < '0' || submittedValue[i] > '9') {
      server.send(400, "text/plain", "Aging-register value must be a whole number from -127 to +127");
      return;
    }
  }

  long requestedValue = submittedValue.toInt();
  if (requestedValue < -127 || requestedValue > 127) {
    server.send(400, "text/plain", "Aging-register value must be between -127 and +127");
    return;
  }

  const bool previousValueValid = ds3231MAgingOffsetValid;
  const int8_t previousValue = ds3231MAgingOffsetValue;
  const bool writeVerified = setDS3231MAgingOffset((int8_t)requestedValue);

  if (!writeVerified) {
    server.sendHeader("Location", "/advanced-status?aging_result=failed");
    server.send(303, "text/plain", "Aging-register write could not be verified");
    return;
  }

  const bool valueChanged = !previousValueValid || previousValue != (int8_t)requestedValue;
  server.sendHeader("Location", valueChanged
      ? "/advanced-status?aging_result=verified"
      : "/advanced-status?aging_result=unchanged");
  server.send(303, "text/plain", valueChanged
      ? "Aging-register write verified; calibration data restarted"
      : "Aging-register value verified; no change was needed");
}

// Queue a one-shot RTC correction using a fully validated response from the
// server that was active when the request was made. If an NTP request is
// already in flight, that response is used; otherwise, the selected server's
// own interval and RATE backoff are respected without failover.
void handleForceRtcCorrection() {
  if (!requireWebAuthentication()) return;
  if (!requirePostCsrfToken()) return;
  if (!rtcDetected) {
    server.send(409, "text/plain", "RTC is not detected; force correction is unavailable");
    return;
  }

  if (!WiFi.isConnected()) {
    server.send(503, "text/plain", "Wi-Fi is not connected; force correction was not queued");
    return;
  }

  if (!anyNtpServerConfigured()) {
    server.send(503, "text/plain", "No NTP server is configured; force correction was not queued");
    return;
  }

  const bool alreadyPending = forceRtcCorrectionPending;
  if (!alreadyPending) {
    // The currently active server is the target. If the active slot is empty
    // (for example, only server 2 is configured), use the first configured slot.
    uint8_t targetIndex = ntpServerIndex;
    if (targetIndex >= NTP_SERVER_COUNT || !ntpServerSlotConfigured(targetIndex)) {
      targetIndex = 0;
      while (targetIndex < NTP_SERVER_COUNT && !ntpServerSlotConfigured(targetIndex)) {
        targetIndex++;
      }
    }
    if (targetIndex >= NTP_SERVER_COUNT) {
      server.send(503, "text/plain", "No configured NTP server is available");
      return;
    }
    forceRtcCorrectionServerIndex = targetIndex;
    forceRtcCorrectionPending = true;
    forceRtcCorrectionWaitingReported = false;
    lastForceRtcCorrectionScanMs = millis() - NTP_FAILOVER_RESCAN_MS;
    Serial.printf("Manual force RTC correction requested; pinned to current server %u/3: %s\n",
                  (unsigned)(targetIndex + 1),
                  (targetIndex == 0) ? ntpServer1 : (targetIndex == 1) ? ntpServer2 : ntpServer3);
  } else {
    Serial.printf("Manual force RTC correction is already pending on server %u/3; keeping that server selected.\n",
                  (unsigned)(forceRtcCorrectionServerIndex + 1));
  }

  if (ntpSyncPending) {
    Serial.println(F("An NTP request is already in progress; its validated response will apply the forced correction."));
  } else {
    ntpFailoverPending = false;
    ntpPrimaryProbePending = false;
    serviceForceRtcCorrectionRequest();
    if (!ntpSyncPending) {
      Serial.println(F("Force correction remains queued for the selected server; no other server will be used."));
    }
  }

  server.sendHeader("Location", "/advanced-status");
  server.send(303, "text/plain", "Force RTC correction queued for the selected NTP server");
}

void handleAdvancedStatusPage() {
  if (!requireWebAuthentication()) return;

  String page;
  page.reserve(6200);

  page += htmlHeader("Advanced Status");

  page += F("<h1 style='text-align:center;'>ESP8266 RTC/NTP MATRIX CLOCK</h1>");

  if (server.hasArg("aging_result")) {
    String agingResult = server.arg("aging_result");
    if (agingResult == "verified") {
      page += F("<div class='note'>Aging-register write verified. Method A and Method B calibration data have been restarted; new measurements are being collected. Cumulative RTC drift history was retained.</div>");
    } else if (agingResult == "unchanged") {
      page += F("<div class='note'>Aging-register value verified. It was already set to that value, so calibration data was not reset.</div>");
    } else if (agingResult == "failed") {
      page += F("<div class='note'>Aging-register write could not be verified. Check the serial output and read the register again before trying another value.</div>");
    }
  }

  page += F(
    "<script>"
    "window.advancedStatusReloadTimer = setTimeout(function(){location.reload();},5000);"
    "</script>");

page += F("</div><h2>DISPLAY</h2><div class='box'><pre>");

  page += F("CURRENT");
  page += F("\n");
  page += F("\nBrightness     : ");
  page += String(configBrightness);
  page += F(" / 15 (min/max)");

  page += F("\nClock Format   : ");

  if (configClockFormat == "24") {
    page += F("24 Hour");
  } else {
    page += F("12 Hour");
  }


  page += F("\nLeading Zero   : ");

  if (configLeadingZero == "ON") {
    page += F("ON");
  } else {
    page += F("OFF");
  }

  page += F("\nDays Language  : ");
  page += configSpanishDays ? F("Spanish") : F("English");

  page += F("\nCurrent Mode   : ");

  switch (mode) {
    case 0:
      page += F("Time");
      break;

    case 1:
      page += F("Day");
      break;

    case 2:
      page += F("Date");
      break;

    case 3:
      page += F("Temperature");
      break;

    case 4:
      page += F("Humidity");
      break;

    default:
      page += F("Unknown");
      break;
  }

  page += F("\nMode Duration  : ");
  page += String(getModeDuration(mode) / 1000);
  page += F(" sec<br>");

  unsigned long elapsed =
    millis() - lastModeSwitch;

  unsigned long remaining = 0;

  unsigned long duration =
    getModeDuration(mode);

  if (elapsed < duration) {
    remaining = (duration - elapsed) / 1000;
  }


  page += F("Mode Remaining : ");

  page += String(remaining);

  page += F(" sec<br>");

  page += F("Enabled Modes  : ");


  bool firstMode = true;

  const char* displayModeNames[5] = {
    "Time",
    "Day",
    "Date",
    "T",
    "H"
  };

  for (uint8_t i = 0; i < 5; i++) {
    if (configModeEnabled[i]) {
      if (!firstMode) {
        page += F(", ");
      }

      page += displayModeNames[i];

      firstMode = false;
    }
  }

  page += F("<br>");

  uint8_t nextMode = mode;

  do {
    nextMode++;

    if (nextMode >= 5) {
      nextMode = 0;
    }

  } while (!configModeEnabled[nextMode] && nextMode != mode);


  page += F("Next Mode      : ");

  switch (nextMode) {
    case 0:
      page += F("Time");
      break;

    case 1:
      page += F("Day");
      break;

    case 2:
      page += F("Date");
      break;

    case 3:
      page += F("Temperature");
      break;

    case 4:
      page += F("Humidity");
      break;
  }

  page += F("<br>");

  page += F("\n");

  page += F("NIGHT MODE\n\n");

page += F("Night Mode (A)   : ");
page += configNMA;
page += F("\n");

page += F("Behavior         : ");

if (configNMABehavior == "DIM") {
  page += F("DIM");
} else {
  page += F("Display OFF");
}

page += F("\n");

page += F("Night Brightness : ");
page += String(configNMABrightness);
page += F(" / 7\n");

page += F("Schedule         : ");
page += configNMAStart;
page += F(" - ");
page += configNMAEnd;
page += F("\n");

page += F("State            : ");

if (NMA_Active) {
  page += F("ACTIVE");
} else {
  page += F("Inactive");
}


page += F("\n\n");


page += F("Night Mode (M)   : ");

if (configNMBGpio0)
{
  page += F("ON");
}
else
{
  page += F("OFF");
}

page += F("\n");


page += F("Behavior         : ");

if (!NMB_Active)
{
  page += F("NORMAL");
}
else
{
  switch (configNMBBehavior)
  {
    case MANUAL_NIGHT_NORMAL:
      page += F("NORMAL");
      break;

    case MANUAL_NIGHT_DIM:
      page += F("DIM");
      break;

    case MANUAL_NIGHT_DARK:
      page += F("DISPLAY OFF");
      break;
  }
}

page += F("\n");


page += F("Night Brightness : ");
page += String(configNMBBrightness);
page += F(" / 7\n");


if (NMB_Active)
{
  page += F("Timeout          : ");
  page += String(configNMBTimeout);
  page += F(" hours\n");
}


page += F("State            : ");

if (NMB_Active)
{
  page += F("ACTIVE");
}
else
{
  page += F("Inactive");
}

page += F("\n");

page += F("</pre></div>");

page += F("</pre></div><h2>NTP</h2><div class='box'><pre>Status         : ");
  page += (ntpTimeValid ? "SYNCHRONIZED" : "NOT SYNCHRONIZED");

  page += F("\nSync server    : ");
  if (ntpTimeValid && ntpLastSuccessfulServerIndex < NTP_SERVER_COUNT) {
    const char *lastSyncHost = getNtpServerHost(ntpLastSuccessfulServerIndex);
    if (lastSyncHost && lastSyncHost[0] != '\0') {
      page += lastSyncHost;
      page += F(" (");
      page += String((unsigned)ntpLastSuccessfulServerIndex + 1);
      page += F("/");
      page += String(NTP_SERVER_COUNT);
      page += F(")");
    } else {
      page += F("N/A");
    }
  } else {
    page += F("N/A");
  }

  page += F("\nRTT average    : ");
  page += String(ntpRttAverage / 1000.0, 2);

  page += F(" ms\nDelay average  : ");
  page += String(ntpDelayAverage * 1000.0, 2);

  page += F(" ms\nOffset average : ");
  page += String(ntpOffsetAverage * 1000.0, 3);

  page += F(" ms\nOffset current : ");
  page += String(ntpCorrectionSeconds * 1000.0, 3);

  page += F(" ms\nJitter current : ");
  page += String(ntpDelayJitter * 1000.0, 2);
  page += F(" ms");

  page += F("\n\nESP TIMER DRIFT ESTIMATE\n");
  page += F("  NTP samples     : ");
  page += String(ntpSamplesAccepted);
  page += F("\n  Elapsed         : ");
  if (ntpSamplesAccepted >= 2 && isfinite(firstNtpLocalSeconds) && isfinite(lastNtpLocalSeconds))
    page += String((lastNtpLocalSeconds-firstNtpLocalSeconds)/3600.0, 2);
  else page += F("N/A");
  page += F(" hours\n  Timer drift     : ");
  if (isfinite(espTimerDriftPPM)) {
    page += String(espTimerDriftPPM, 5);
    page += F(" ppm\n  Rate            : ");
    page += String(espTimerDriftPPM*0.0864, 5);
    page += F(" sec/day");
  } else page += F("N/A");
  page += F("\n  Timer Condition : ");
  if (!isfinite(espTimerDriftPPM)) page += F("N/A");
  else if (espTimerDriftPPM > 0.0) page += F("timer is fast");
  else if (espTimerDriftPPM < 0.0) page += F("timer is slow");
  else page += F("no measured drift");
  page += F("\n  Stability       : ");
  page += (espEstimateValid ? "VALIDATED" : "WAITING");

  page += F("</pre></div>");

  page += F("</pre></div><h2>RTC</h2><div class='box'><pre>Status : ");
  page += (rtcAvailable ? "OK" : "NOT AVAILABLE");
  page += F("\nOSF    : ");
  page += (!rtcAvailable ? "UNKNOWN" : (rtcOSFSet() ? "SET" : "CLEAR"));


  page += F("</pre></div><div class='box'>");
  page += F("<form action='/save-rtc-correction-threshold' method='post'>");
  appendCsrfTokenField(page);
  page += F("<label>RTC Correction Threshold (0-10 secs)</label>");
  page += F("<select name='rtc_correction_threshold_seconds' onfocus='clearTimeout(window.advancedStatusReloadTimer)'>");
  for (uint8_t thresholdOption = 0; thresholdOption <= 10; thresholdOption++) {
    page += F("<option value='");
    page += String(thresholdOption);
    page += F("'");
    if (thresholdOption == configRtcCorrectionThresholdSeconds) page += F(" selected");
    page += F(">");
    if (thresholdOption == 0) {
      page += F("0 - Always sync at each NTP sync");
    } else {
      page += String(thresholdOption);
      page += F(" secs");
    }
    page += F("</option>");
  }
  page += F("</select>");
  page += F("<div class='note'>NTP continues to synchronize at its configured interval. At 0, the RTC is rewritten at every successful NTP sync. At 1-10, the RTC is rewritten only when the measured whole-second difference reaches the selected threshold.</div>");
  page += F("<button class='save-btn' type='submit'>SAVE RTC THRESHOLD</button>");
  page += F("</form></div>");
  
  page += F("<div class='box'><h3>MANUAL RTC CORRECTION</h3>");
  page += F("<form action='/force-rtc-correction' method='post' ");
  page += F("onsubmit=\"clearTimeout(window.advancedStatusReloadTimer); return confirm('Force the RTC to the time in the next validated NTP response? This bypasses the normal correction threshold once.');\">");
  appendCsrfTokenField(page);

  page += F("<div class='note'>One-shot action: requests NTP and forces the RTC to be corrected from the next fully validated NTP response. It does not change anything else. The request may remain pending until a server is eligible.</div>");

  page += F("<div style='display:flex; align-items:center; flex-wrap:nowrap; gap:10px; width:100%;'>");

  if (rtcDetected && WiFi.isConnected() && anyNtpServerConfigured()) {
    page += F("<button class='save-btn' type='submit' style='white-space:nowrap; min-height:44px; flex:0 1 auto; min-width:0; font-size:clamp(10px, 3.2vw, 14px); padding:10px clamp(6px, 2vw, 14px);'>FORCE RTC CORRECTION</button>");
  } else {
    page += F("<button class='save-btn' type='submit' disabled style='white-space:nowrap; min-height:44px; flex:0 1 auto; min-width:0; font-size:clamp(10px, 3.2vw, 14px); padding:10px clamp(6px, 2vw, 14px);'>FORCE RTC CORRECTION</button>");
  }

  page += F("<span style='display:inline-flex; align-items:center; justify-content:center; min-height:44px; line-height:1; white-space:nowrap; flex:0 0 auto; font-weight:bold; color:");
  page += (forceRtcCorrectionPending ? "#d97706" : "#16a34a");
  page += F(";'>");
  page += (forceRtcCorrectionPending ? "PENDING" : "NOT PENDING");
  page += F("</span>");

  page += F("</div>");

  if (!(rtcDetected && WiFi.isConnected() && anyNtpServerConfigured())) {
    page += F("<div class='note'>Unavailable until an RTC is detected, Wi-Fi is connected, and at least one NTP server is configured.</div>");
  }

  page += F("</form></div><div class='box'><h3>MANUAL RTC AGING REGISTER</h3>");
  page += F("<form action='/set-aging-register' method='post' ");
  page += F("onsubmit=\"clearTimeout(window.advancedStatusReloadTimer); return confirm('Apply this DS3231M aging-register value? A confirmed change restarts Method A and Method B calibration data. Cumulative drift history is retained.');\">");
  appendCsrfTokenField(page);
  page += F("<label>Set DS3231M aging register (-127 to +127)</label>");
  page += F("<input type='number' name='aging_register_value' min='-127' max='127' step='1' required value='");
  if (ds3231MAgingOffsetValid) page += String((int)ds3231MAgingOffsetValue);
  page += F("' onfocus='clearTimeout(window.advancedStatusReloadTimer)'>");
  page += F("<div class='note'>Enter the Proposed register value already shown in the Method A or Method B recommendation below. This control does not calculate or apply recommendations automatically; it writes only the value you enter.</div>");

  if (rtcDetected && rtcAvailable) {
    page += F("<button class='save-btn' type='submit'>APPLY AGING REGISTER</button>");
    if (!ds3231MAgingOffsetValid) {
      page += F("<div class='note'>The current register value could not be read or was outside the supported range. Enter a valid value; the firmware will verify the write before reporting success.</div>");
    }
  } else {
    page += F("<button class='save-btn' type='submit' disabled>APPLY AGING REGISTER</button>");
    page += F("<div class='note'>Unavailable until the RTC is detected.</div>");
  }
  page += F("</form></div><div class='box'><pre>");

  uint32_t sqwWebEdges, sqwWebIntervals, sqwWebPeriod;
  bool sqwWebHaveEdge, sqwWebDiagStarted;
  noInterrupts();
  sqwWebEdges = sqwEdgeCount;
  sqwWebIntervals = sqwDiagIntervals;
  sqwWebPeriod = sqwPeriodEstimateMicros;
  sqwWebHaveEdge = sqwHaveEdge;
  sqwWebDiagStarted = sqwDiagStarted;
  interrupts();

  page += F("\n\nSQW CURRENT STATUS\n");
  page += F("  GPIO12 edges  : ");
  page += String(sqwWebEdges);
  page += F("\n  SQW state     : ");
  page += (digitalRead(DS3231_SQW_PIN) ? "HIGH" : "LOW");
  page += F("\n  Phase capture : ");
  page += (sqwWebHaveEdge ? "ACTIVE" : "WAITING FOR FIRST EDGE");
  page += F("\n  10s intervals : ");
  page += String(sqwWebIntervals);
  page += F(" / 10\n  Window state  : ");
  page += (sqwWebDiagStarted ? "RUNNING" : "WAITING");
  page += F("\n  Period est.   : ");
  page += String(sqwWebPeriod);
  page += F(" us\n  Accepted S    : ");
  page += String(sqwIntervalWindowCount);
  page += F("\n  Rejected S    : ");
  page += String(sqwIntervalRejectedWindowCount);
  page += F("\n  Latest S      : ");
  page += isfinite(sqwIntervalLatestPPM) ? String(sqwIntervalLatestPPM, 5) : String("N/A");
  page += F(" ppm\n  Lifetime mean : ");
  page += isfinite(sqwIntervalErrorMeanPPM) ? String(sqwIntervalErrorMeanPPM, 5) : String("N/A");
  page += F(" ppm");
  
  page += F("\n\nRTC CUMULATIVE OSCILLATOR DRIFT");
  if (cumulativeRtcDriftStarted) {
    page += F("\n  Started        : ");
    if (isfinite(cumulativeRtcStartNtpEpoch)) {
      page += formatLocalEpochTime((uint32_t)cumulativeRtcStartNtpEpoch);
    } else {
      page += F("N/A");
    }

    // Match serial: elapsed duration is independent of NTP/SQW sample arrival.
    double cumulativeElapsedWeb = fmax(0.0, cumulativeRtcElapsedSeconds);
    unsigned long elapsedWholeWeb = (unsigned long)cumulativeElapsedWeb;
    unsigned long elapsedDaysWeb = elapsedWholeWeb / 86400UL;
    unsigned long elapsedHoursWeb = (elapsedWholeWeb % 86400UL) / 3600UL;
    unsigned long elapsedMinutesWeb = (elapsedWholeWeb % 3600UL) / 60UL;
    unsigned long elapsedSecondsWeb = elapsedWholeWeb % 60UL;

    page += F("\n  Elapsed        : ");
    page += String(elapsedDaysWeb);
    page += F("d ");
    page += String(elapsedHoursWeb);
    page += F("h ");
    page += String(elapsedMinutesWeb);
    page += F("m ");
    page += String(elapsedSecondsWeb);
    page += F("s");

    double cumulativeIntegratedElapsedWeb =
      isfinite(cumulativeRtcIntegratedElapsedSeconds)
        ? fmax(0.0, cumulativeRtcIntegratedElapsedSeconds)
        : 0.0;
    unsigned long integratedWholeWeb =
      (unsigned long)cumulativeIntegratedElapsedWeb;
    unsigned long integratedDaysWeb = integratedWholeWeb / 86400UL;
    unsigned long integratedHoursWeb = (integratedWholeWeb % 86400UL) / 3600UL;
    unsigned long integratedMinutesWeb = (integratedWholeWeb % 3600UL) / 60UL;
    unsigned long integratedSecondsWeb = integratedWholeWeb % 60UL;
    page += F("\n  Elapsed valid  : ");
    page += String(integratedDaysWeb);
    page += F("d ");
    page += String(integratedHoursWeb);
    page += F("h ");
    page += String(integratedMinutesWeb);
    page += F("m ");
    page += String(integratedSecondsWeb);
    page += F("s");
    const bool cumulativeSlopeReadyWeb =
      !cumulativeRtcAwaitingFreshSlope &&
      isfinite(cumulativeRtcLastGoodSlope) &&
      cumulativeRtcLastGoodSlope > 0.0;
    const bool cumulativeMeasurementStaleWeb =
      cumulativeRtcHasAcceptedPhase &&
      (uint32_t)(millis() - cumulativeRtcLastAcceptedMillis) >=
          CUMULATIVE_RTC_STALE_TIMEOUT_MS;
    page += F("\n  Accumulation   : ");
    if (cumulativeMeasurementStaleWeb) {
      page += F("STALE");
    } else {
      page += cumulativeSlopeReadyWeb ? F("ACTIVE") : F("WAITING FOR 30 SAMPLES + 30 MIN");
    }

    if (cumulativeRtcIntegratedIntervals > 0 &&
        cumulativeIntegratedElapsedWeb > 0.0) {
      double cumulativeAveragePPMWeb =
          (cumulativeRtcDriftSeconds / cumulativeIntegratedElapsedWeb) * 1000000.0;

    page += F("\n  Cumulative avg : ");
    if (cumulativeAveragePPMWeb >= 0.0) page += F("+");
    page += String(cumulativeAveragePPMWeb, 6);
    page += F(" ppm");
    } else {
      page += F("\n  Cumulative avg : N/A");
    }

    page += F("\n  Cumulative drift: ");
    if (cumulativeRtcIntegratedIntervals > 0) {
      if (cumulativeRtcDriftSeconds >= 0.0) page += F("+");
      page += String(cumulativeRtcDriftSeconds, 6);
      page += F(" secs ");
    } else {
      page += F("N/A");
    }

    double driftPerDay, driftPerMonth, driftPerYear;
    if (calculateCumulativeRtcDriftRates(driftPerDay, driftPerMonth, driftPerYear)) {
      page += F("\n  Drift (day)   : ");
      if (driftPerDay >= 0.0) page += F("+");
      page += String(driftPerDay, 6);
      page += F(" secs");

      page += F("\n  Drift (month) : ");
      if (driftPerMonth >= 0.0) page += F("+");
      page += String(driftPerMonth, 6);
      page += F(" secs");

      page += F("\n  Drift (year)  : ");
      if (driftPerYear >= 0.0) page += F("+");
      page += String(driftPerYear, 6);
      page += F(" secs");
    } else {
      page += F("\n  Drift (day)   : N/A");
      page += F("\n  Drift (month) : N/A");
      page += F("\n  Drift (year)  : N/A");
    }
  } else {
    page += F("\n  Started        : N/A");
    page += F("\n  Elapsed        : 0d 0h 0m 0s");
    page += F("\n\n  Cumulative drift: N/A");
    page += F("\n  Drift (day)   : N/A");
    page += F("\n  Drift (month) : N/A");
    page += F("\n  Drift (year)  : N/A");
  }



  double methodADriftWeb = timerCorrectedSqwIntervalDriftPPM();
  double methodASWeb = methodASqwSpanMeanPPM();
  uint32_t methodAWindowsWeb = methodASqwSpanWindowCount();
  page += F("\n\nAGING OFFSET RECOMMENDATION - METHOD A");
  page += F("\n  ESP timer E    : ");
  page += isfinite(espTimerDriftPPM) ? String(espTimerDriftPPM, 5) : String("N/A");
  page += F(" ppm (");
  page += (espEstimateValid ? "validated" : "waiting");
  page += F(")\n  SQW interval S : ");
  page += isfinite(methodASWeb) ? String(methodASWeb, 5) : String("N/A");
  page += F(" ppm\n  SQW windows    : ");
  page += String(methodAWindowsWeb);
  page += F(" / ");
  page += String(MIN_SQW_CROSSCHECK_WINDOWS);
  page += F("\n  RTC drift R    : ");
  if (isfinite(methodADriftWeb)) {
    page += String(methodADriftWeb, 5);
    page += F(" ppm");
  } else {
    page += F("N/A");
  }
  page += F("\n  Current aging value: ");
  if (ds3231MAgingOffsetValid) {
    if (ds3231MAgingOffsetValue >= 0) page += F("+");
    page += String((int)ds3231MAgingOffsetValue);
  } else {
    page += F("N/A (not read)");
  }
  if (isfinite(methodADriftWeb)) {
    long methodASteps = lround(methodADriftWeb / AGING_PPM_PER_STEP);
    page += F("\n  Suggested adjustment: ");
    if (methodASteps >= 0) page += F("+");
    page += String(methodASteps);
    page += F(" steps\n  Proposed register value: ");
    if (ds3231MAgingOffsetValid) {
      long proposed = (long)ds3231MAgingOffsetValue + methodASteps;
      if (proposed < -127) proposed = -127;
      if (proposed > 127) proposed = 127;
      if (proposed >= 0) page += F("+");
      page += String(proposed);
    } else {
      page += F("N/A (aging register not read)");
    }
  } else {
    page += F("\n  Suggested adjustment: WAITING");
    page += F("\n  Proposed register value: N/A");
  }

  double methodBSpanWeb = (isfinite(rtcPhaseFirstRaw) && isfinite(rtcPhaseLastRaw)) ?
                          fmax(0.0, rtcPhaseLastRaw-rtcPhaseFirstRaw) : 0.0;
  bool methodBReadyWeb = rtcPhaseSamplesAccepted >= MIN_RTC_RECOMMENDATION_SAMPLES &&
                         methodBSpanWeb >= MIN_RTC_RECOMMENDATION_SPAN_SECONDS &&
                         isfinite(rtcDriftVsNtpPPM);
  page += F("\n\nAGING OFFSET RECOMMENDATION - METHOD B");
  page += F("\n  Phase samples  : ");
  page += String(rtcPhaseSamplesAccepted);
  page += F(" / ");
  page += String(MIN_RTC_RECOMMENDATION_SAMPLES);
  page += F("\n  Phase span     : ");
  page += String(methodBSpanWeb/3600.0, 2);
  page += F(" / 0.50 hours\n  Rejected RTT   : ");
  page += String(rtcPhaseRejectedHighRtt);
  page += F("\n  Rejected resid.: ");
  page += String(rtcPhaseRejectedResidual);
  double residualSigmaSecWeb = currentRtcPhaseResidualSigmaSeconds();
  if (!isfinite(residualSigmaSecWeb) || residualSigmaSecWeb < 0.0) residualSigmaSecWeb = 0.0;
  double residualLimitMsWeb = fmax(RTC_PHASE_OUTLIER_FLOOR_SEC,
                                   RTC_PHASE_OUTLIER_SIGMA_MULTIPLIER * residualSigmaSecWeb) * 1000.0;
  if (rtcPhaseSamplesAccepted >= RTC_PHASE_OUTLIER_MIN_SAMPLES && isfinite(rtcPhaseBaseNtp)) {
    page += F("\n  Residual sigma : ");
    page += String(residualSigmaSecWeb * 1000.0, 3);
    page += F(" ms\n  Residual limit : ");
    page += String(residualLimitMsWeb, 3);
    page += F(" ms\n  Max residual   : ");
    page += String(rtcMaxObservedResidualUs / 1000.0, 3);
    page += F(" ms\n  Max rejected   : ");
    if (rtcMaxRejectedResidualSample > 0) {
      page += String(rtcMaxRejectedResidualUs / 1000.0, 3);
      page += F(" ms at measurement ");
      page += String(rtcMaxRejectedResidualSample);
    } else {
      page += F("none");
    }
  } else {
    page += F("\n  Residual diagnostics: gate not yet active");
  }
  page += F("\n  RTC drift      : ");
  if (isfinite(rtcDriftVsNtpPPM)) page += String(rtcDriftVsNtpPPM, 5);
  else page += F("N/A");
  page += F(" ppm");
  page += F("\n  Current aging value: ");
  if (ds3231MAgingOffsetValid) {
    if (ds3231MAgingOffsetValue >= 0) page += F("+");
    page += String((int)ds3231MAgingOffsetValue);
  } else {
    page += F("N/A (not read)");
  }
  if (methodBReadyWeb) {
    long methodBSteps = lround(rtcDriftVsNtpPPM / AGING_PPM_PER_STEP);
    page += F("\n  Suggested adjustment: ");
    if (methodBSteps >= 0) page += F("+");
    page += String(methodBSteps);
    page += F(" steps\n  Proposed register value: ");
    if (ds3231MAgingOffsetValid) {
      long proposed = (long)ds3231MAgingOffsetValue + methodBSteps;
      if (proposed < -127) proposed = -127;
      if (proposed > 127) proposed = 127;
      if (proposed >= 0) page += F("+");
      page += String(proposed);
    } else {
      page += F("N/A (aging register not read)");
    }
  } else {
    page += F("\n  Suggested adjustment: WAITING");
    page += F("\n  Proposed register value: N/A");
  }

    page += F("\n\nMETHOD A vs METHOD B");

  if (isfinite(methodADriftWeb) &&
      rtcPhaseSamplesAccepted >= 3 &&
      isfinite(rtcDriftVsNtpPPM)) {

    double methodABDifferencePPMWeb =
        methodADriftWeb - rtcDriftVsNtpPPM;

    page += F("\n  Method A          : ");
    page += String(methodADriftWeb, 5);
    page += F(" ppm");

    page += F("\n  Method B          : ");
    page += String(rtcDriftVsNtpPPM, 5);
    page += F(" ppm");

    page += F("\n  A - B difference  : ");
    if (methodABDifferencePPMWeb >= 0) page += "+";
    page += String(methodABDifferencePPMWeb, 5);
    page += F(" ppm");


  } else {
    page += F("\n  Difference : WAITING FOR BOTH METHODS");
  }

  page += F("\n\nRTC DISCIPLINE");
  page += "<br>";

  page += "  Learned PPM : ";
  if (rtcLearnedPPM >= 0) page += "+";
  page += String(rtcLearnedPPM, 4);
  page += "<br>";

  page += "  Rate        : ";

  float rtcSecPerDay = rtcLearnedPPM * 0.0864;

  if (rtcSecPerDay >= 0) page += "+";
  page += String(rtcSecPerDay, 4);
  page += " sec/day<br>";

  page += "  Samples     : ";
  page += String(rtcDisciplineSamples);
  page += "<br>";

  page += "  Ready       : ";
  page += (rtcDisciplineReady ? "YES" : "NO");


  page += F("\n\nNTP --> RTC CORRECTIONS\n");

  page += F("  Count                  : ");
  page += String(ntpRtcCorrectionCount);

  page += F("\n  Latest offset          : ");
  if (ntpRtcLatestMeasuredOffsetValid) {
    if (ntpRtcLatestMeasuredOffsetSeconds >= 0.0) page += F("+");
    page += String(ntpRtcLatestMeasuredOffsetSeconds, 0);
    page += F(" secs (");
    page += formatLocalEpochTime(ntpRtcLatestMeasuredAt);
    page += F(")");
  } else {
    page += F("N/A");
  }

  for (uint8_t i = 0; i < NTP_RTC_CORRECTION_HISTORY_SIZE; ++i) {
    page += F("\n  ");
    page += String((unsigned)(i + 1));
    page += F(". ");
    if (i < ntpRtcCorrectionHistoryCount &&
        ntpRtcCorrectionHistory[i].correctionEpoch != 0) {
      page += formatLocalEpochTime(ntpRtcCorrectionHistory[i].correctionEpoch);
      page += F("  ");
      if (ntpRtcCorrectionHistory[i].adjustmentSeconds >= 0) page += F("+");
      page += String((long)ntpRtcCorrectionHistory[i].adjustmentSeconds);
      page += F(" secs");
    } else {
      page += F("None");
    }
  }

  int64_t recentNetAdjustment = getNtpRtcRecentNetAdjustmentSeconds();
  page += F("\n  Total (last 6)         : ");
  if (recentNetAdjustment >= 0) page += F("+");
  page += formatSignedInt64(recentNetAdjustment);
  page += F(" secs");

  page += F("\n  Lifetime               : ");
  if (ntpRtcLifetimeNetAdjustmentSeconds >= 0) page += F("+");
  page += formatSignedInt64(ntpRtcLifetimeNetAdjustmentSeconds);
  page += F(" secs\n");

  page += F("</pre></div>");
  
  page += F(
  "<div class='button-row'>"
  "<form action='/' method='get'>"
  "<button type='submit'>CONFIGURATION PAGE</button>"
  "</form>"
  
  "<form action='/status' method='get'>"
  "<button type='submit'>STATUS PAGE</button>"
  "</form>"
  
  "</div>"
);

page += "</body></html>";

addWebSecurityResponseHeaders();
  server.send(200, "text/html", page);
}

void handleFirmwareUpdatePage() {
  if (!requireWebAuthentication()) return;
  if (!csrfTokenReady) {
    server.send(503, "text/plain", "Firmware updates are disabled because a secure CSRF token could not be generated.");
    return;
  }

  String page;
  page.reserve(3000);
  page += htmlHeader("Firmware Update");
  page += F("<h1 style='text-align:center;'>ESP8266 RTC/NTP MATRIX CLOCK</h1>");
  page += F("<h2>FIRMWARE UPDATE</h2><div class='box'>");
  page += F("<form id='firmwareForm' enctype='multipart/form-data'>"
            "<label>Firmware (.bin or .bin.gz)</label>"
            "<input type='file' name='firmware' accept='.bin,.bin.gz' required>"
            "<button class='save-btn' type='submit'>UPDATE FIRMWARE</button>"
            "</form></div>");
  page += F("<div class='box'><form id='filesystemForm' enctype='multipart/form-data'>"
            "<label>LittleFS image (.bin or .bin.gz)</label>"
            "<input type='file' name='filesystem' accept='.bin,.bin.gz' required>"
            "<button class='save-btn' type='submit'>UPDATE FILESYSTEM</button>"
            "</form></div>");
  page += F("<div class='box'><pre id='updateStatus'>Choose an image file to begin.</pre></div>");
  page += F("<div class='button-row'><form action='/' method='get'><button type='submit'>CONFIGURATION PAGE</button></form></div>");

  page += F("<script>"
            "const csrfToken='");
  page += csrfTokenHex;
  page += F("';"
            "async function sendImage(form){"
            "const input=form.querySelector('input[type=file]');"
            "const status=document.getElementById('updateStatus');"
            "if(!input.files.length){status.textContent='Select an image file first.';return;}"
            "const data=new FormData();"
            "data.append(input.name,input.files[0],input.files[0].name);"
            "status.textContent='Uploading '+input.files[0].name+' ... Do not disconnect power.';"
            "form.querySelector('button').disabled=true;"
            "try{const response=await fetch('/update',{method:'POST',credentials:'same-origin',headers:{'X-CSRF-Token':csrfToken},body:data});"
            "const result=await response.text();status.textContent=result;"
            "if(!response.ok){form.querySelector('button').disabled=false;}"
            "}catch(error){status.textContent='Upload connection ended. The clock may be restarting; check its status before power-cycling.';}"
            "}"
            "document.getElementById('firmwareForm').addEventListener('submit',function(e){e.preventDefault();sendImage(this);});"
            "document.getElementById('filesystemForm').addEventListener('submit',function(e){e.preventDefault();sendImage(this);});"
            "</script>");
  page += F("</body></html>");
  addWebSecurityResponseHeaders();
  server.send(200, "text/html", page);
}

void handleFirmwareUpdateUpload() {
  HTTPUpload& upload = server.upload();

  if (upload.status == UPLOAD_FILE_START) {
    otaUploadStarted = true;
    otaUploadAuthOk = isWebRequestAuthenticated();
    otaUploadCsrfOk = validateFirmwareCsrfHeaders();
    otaUploadSucceeded = false;
    otaUploadError = "";

    if (!otaUploadAuthOk || !otaUploadCsrfOk) return;

    if (upload.name != "firmware" && upload.name != "filesystem") {
      otaUploadError = F("Unexpected upload field. Use the firmware or filesystem form.");
      return;
    }

    Serial.printf("OTA upload started: %s (%s)\n", upload.filename.c_str(), upload.name.c_str());

    if (upload.name == "filesystem") {
      const size_t fsSize = ((size_t)FS_end - (size_t)FS_start);
      close_all_fs();
      if (!Update.begin(fsSize, U_FS)) {
        captureOtaUpdateError();
        return;
      }
    } else {
      const uint32_t maxSketchSpace = (ESP.getFreeSketchSpace() - 0x1000) & 0xFFFFF000;
      if (!Update.begin(maxSketchSpace, U_FLASH)) {
        captureOtaUpdateError();
        return;
      }
    }
  } else if (upload.status == UPLOAD_FILE_WRITE) {
    if (otaUploadAuthOk && otaUploadCsrfOk && otaUploadError.length() == 0) {
      if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
        captureOtaUpdateError();
      }
    }
  } else if (upload.status == UPLOAD_FILE_END) {
    if (otaUploadAuthOk && otaUploadCsrfOk && otaUploadError.length() == 0) {
      if (Update.end(true)) {
        otaUploadSucceeded = true;
        saveOtaTimestamp();
        Serial.printf("OTA upload completed: %u bytes\n", (unsigned)upload.totalSize);
      } else {
        captureOtaUpdateError();
      }
    }
  } else if (upload.status == UPLOAD_FILE_ABORTED) {
    if (otaUploadAuthOk && otaUploadCsrfOk) Update.end();
    otaUploadError = F("Upload was aborted before completion.");
    otaUploadSucceeded = false;
    otaUpdateInProgress = false;
    Serial.println(F("OTA upload aborted"));
  }

  yield();
}

void handleFirmwareUpdatePost() {
  if (!requireWebAuthentication()) return;

  if (!otaUploadAuthOk) {
    server.send(400, "text/plain", "No authorized upload was received.");
    return;
  }

  if (!otaUploadCsrfOk) {
    server.send(403, "text/plain", "Firmware upload rejected: missing/invalid CSRF token or cross-origin request.");
    return;
  }

  if (!otaUploadStarted) {
    server.send(400, "text/plain", "No firmware/filesystem image was received.");
    return;
  }

  if (!otaUploadSucceeded || otaUploadError.length() > 0 || Update.hasError()) {
    otaUpdateInProgress = false;
    String message = F("Update failed: ");
    message += otaUploadError.length() ? otaUploadError : String(F("updater did not complete successfully"));
    server.send(500, "text/plain", message);
    return;
  }

  server.sendHeader("Connection", "close");
  server.send(200, "text/plain", "Update successful. The clock is restarting. Do not disconnect power.");
  delay(150);
  server.client().stop();
  delay(150);
  ESP.restart();
}

bool isNightScheduleActive() {
  
  DateTime scheduleNow = getLocalDateTime(now);

  int currentMinutes = scheduleNow.hour() * 60 + scheduleNow.minute();

  int startHour = configNMAStart.substring(0, 2).toInt();
  int startMinute = configNMAStart.substring(3, 5).toInt();

  int endHour = configNMAEnd.substring(0, 2).toInt();
  int endMinute = configNMAEnd.substring(3, 5).toInt();

  int startMinutes = startHour * 60 + startMinute;
  int endMinutes = endHour * 60 + endMinute;


  // Night period crosses midnight
  if (startMinutes > endMinutes) {
    return (currentMinutes >= startMinutes || currentMinutes < endMinutes);
  }

  // Normal daytime range
  else {
    return (currentMinutes >= startMinutes && currentMinutes < endMinutes);
  }
}

void applyNightMode() {
  if (configNMABehavior == "OFF") {
    P.displayClear();

    P.getGraphicObject()->clear();


  } else if (configNMABehavior == "DIM") {
  
   P.setIntensity(autoNightBrightness);
  }
}

void showManualNightMessage(const char *msg)
{
  manualNightMessage = msg;

  manualNightMessageActive = true;
  manualNightMessageShown = false;
  manualNightMessageStart = millis();

  Serial.print(F("Manual Night Message: "));
  Serial.println(msg);
}

void updateManualNightTimeout()
{
  if (configNMBTimeout == 0)
  {
    manualNightTimeoutMillis = 0;
  }
  else
  {
    manualNightTimeoutMillis =
      (unsigned long)configNMBTimeout *
      60UL *
      60UL *
      1000UL;
  }
}

void updateParolaDisplay()
{
   P.displayAnimate();
}

void updateDayNameLanguage() {

  if (configSpanishDays) {
    dayName = dayNameSpanish;
  } else {
    dayName = dayNameEnglish;
  }
}

// Tilt-switch functions are grouped in the FUTURE TILT SWITCH FEATURE section at the end of this file.



void readDS3231MAgingOffset()
{
  // Mark the reading invalid until a successful read completes.
  ds3231MAgingOffsetValid = false;

  Wire.beginTransmission(0x68);
  Wire.write(0x10);  // DS3231M Aging Offset register
  Wire.endTransmission();

  Wire.requestFrom(0x68, 1);

  if (Wire.available()) {
    uint8_t raw = Wire.read();
    if (raw == 0x80) {
      Serial.println(F("ERROR: Aging register contains -128, outside the supported -127 to +127 range"));
      return;
    }
    int8_t agingOffset = (int8_t)raw;

    // Save the current register value for the webpage and Serial output.
    ds3231MAgingOffsetValue = agingOffset;
    ds3231MAgingOffsetValid = true;

    Serial.println();
    Serial.println(F("DS3231M AGING OFFSET"));
    Serial.printf("Raw   : 0x%02X\n", raw);
    Serial.printf("Value : %d\n", agingOffset);
  }
  else {
    Serial.println(F("ERROR: Could not read DS3231M aging register"));
  }
}

// Manually writes the DS3231M Aging Offset register (0x10), verifies the
// readback, and resets calibration data if the effective value has changed.
// This is called only by the explicit webpage action; never automatically.
bool setDS3231MAgingOffset(int8_t value)
{
  if (value < -127) {
    Serial.println(F("AGING REGISTER WRITE REJECTED: value must be -127 through +127"));
    return false;
  }

  const bool previousValueValid = ds3231MAgingOffsetValid;
  const int8_t previousValue = ds3231MAgingOffsetValue;

  Wire.beginTransmission(DS3231_ADDRESS);
  Wire.write(0x10);                  // Aging Offset register
  Wire.write((uint8_t)value);        // Two's-complement value
  uint8_t writeError = Wire.endTransmission();

  Serial.println();
  Serial.println(F("DS3231M AGING OFFSET WRITE"));

  if (writeError != 0) {
    Serial.printf("I2C WRITE ERROR : %u\n", writeError);
    return false;
  }

  // Verify the value that was actually stored by reading register 0x10 back.
  bool readbackValid = false;
  int8_t readbackValue = 0;
  Wire.beginTransmission(DS3231_ADDRESS);
  Wire.write(0x10);
  uint8_t addressError = Wire.endTransmission();
  if (addressError == 0) {
    uint8_t bytesRequested = Wire.requestFrom((uint8_t)DS3231_ADDRESS, (uint8_t)1);
    if (bytesRequested == 1 && Wire.available()) {
      readbackValue = (int8_t)Wire.read();
      readbackValid = true;
    }
  }

  if (readbackValid) {
    ds3231MAgingOffsetValue = readbackValue;
    ds3231MAgingOffsetValid = true;
    Serial.printf("Requested : %d\n", (int)value);
    Serial.printf("Readback  : %d\n", (int)readbackValue);

    if (readbackValue == value) {
      Serial.println(F("Write verified"));
    } else {
      Serial.println(F("WARNING: Readback does not match requested value"));
    }

    if (!previousValueValid || readbackValue != previousValue) {
      handleRtcAgingRegisterChange();
    } else {
      Serial.println(F("Aging register unchanged; calibration data was not reset."));
    }
    return readbackValue == value;
  } else {
    // The I2C write was acknowledged, but its final value could not be
    // verified. Conservatively invalidate old-rate fits if a change was
    // possible, so they cannot be reused as though the old trim still applied.
    ds3231MAgingOffsetValid = false;
    Serial.println(F("WARNING: Write was acknowledged, but aging-register readback failed."));
    if (!previousValueValid || previousValue != value) {
      handleRtcAgingRegisterChange();
    }
    return false;
  }
}


// Complete one-time setup after the station has actually connected.
// This is called both during startup and after credentials are entered through
// the non-blocking WiFiManager portal. webServerStarted prevents duplicate
// route registration or repeated server initialization on reconnects.
void initializeWifiConnection() {
  if (!WiFi.isConnected() || webServerStarted) return;

  updateWifiRssiStatistics();

  Serial.println(F("================================"));
  Serial.println(F("Wi-Fi connected."));
  Serial.print(F("Hostname : "));
  Serial.println(WiFi.hostname());

  Serial.print(F("Gateway  : "));
  Serial.println(WiFi.gatewayIP());

  Serial.print(F("Subnet   : "));
  Serial.println(WiFi.subnetMask());

  Serial.print(F("DNS      : "));
  Serial.println(WiFi.dnsIP());

  Serial.print(F("ESP MAC  : "));
  Serial.println(WiFi.macAddress());

  Serial.print(F("AP BSSID : "));
  Serial.println(WiFi.BSSIDstr());

  Serial.print("RSSI     : ");
  Serial.print(wifiRssiCurrent);
  Serial.print(" dBm (");
  Serial.print(getRssiQuality(wifiRssiCurrent));
  Serial.println(")");

  Serial.print(F("Channel  : "));
  Serial.println(WiFi.channel());

  Serial.print("PHY mode : ");
  switch (WiFi.getPhyMode()) {
    case WIFI_PHY_MODE_11B:
      Serial.println("802.11b");
      break;
    case WIFI_PHY_MODE_11G:
      Serial.println("802.11g");
      break;
    case WIFI_PHY_MODE_11N:
      Serial.println("802.11n");
      break;
  }

  // Show the existing connection announcement on the matrix.
  showWifiNotification = true;

  const char* securityHeaderKeys[] = { "Origin", "Host", "X-CSRF-Token" };
  server.collectHeaders(securityHeaderKeys, sizeof(securityHeaderKeys) / sizeof(securityHeaderKeys[0]));

  csrfTokenReady = initializeCsrfToken();
  if (!csrfTokenReady) {
    Serial.println(F("WARNING: secure CSRF token generation failed; all POST actions and firmware uploads will be rejected."));
  }

  server.on("/", HTTP_GET, handleConfigPage);
  server.on("/timezone-search", HTTP_GET, handleTimezoneSearch);
  server.on("/timezone-search.js", HTTP_GET, handleTimezoneSearchScript);
  server.on("/status", HTTP_GET, handleStatusPage);
  server.on("/advanced-status", HTTP_GET, handleAdvancedStatusPage);
  server.on("/save-rtc-correction-threshold", HTTP_POST, handleRtcCorrectionThresholdSave);
  server.on("/set-aging-register", HTTP_POST, handleAgingRegisterSave);
  server.on("/force-rtc-correction", HTTP_POST, handleForceRtcCorrection);
  server.on("/save", HTTP_POST, handleConfigSave);
  server.on("/update", HTTP_GET, handleFirmwareUpdatePage);
  server.on("/update", HTTP_POST, handleFirmwareUpdatePost, handleFirmwareUpdateUpload);
  server.onNotFound([]() {
    if (!requireWebAuthentication()) return;
    server.send(404, "text/plain", "Not found");
  });

  Update.onStart([]() {
    otaUpdateInProgress = true;

    P.displayClear();
    P.displayReset();

    P.displayText(
      "UPGRD",
      PA_CENTER,
      0,
      0,
      PA_PRINT,
      PA_NO_EFFECT
    );

    updateParolaDisplay();

    Serial.println(F("================================"));
    Serial.println(F("OTA UPDATE STARTED"));
    Serial.println(F("DISPLAY: UPGRD"));
    Serial.println(F("================================"));
  });

  Update.onEnd([]() {
    Serial.println(F("OTA update operation finalized"));
  });

  // The custom /update handlers above apply the same optional authentication
  // setting as every other web route, plus mandatory CSRF/origin validation.
  server.begin();
  webServerStarted = true;
  startMdnsService();

  Serial.println(F("================================"));
  Serial.println(F("HTTP SERVER STARTED"));

  Serial.print(F("Configuration page: http://"));
  Serial.print(WiFi.localIP());
  Serial.print(F(":"));
  Serial.print(WEBSERVER_PORT);
  Serial.println(F("/"));

  Serial.print(F("Status page: http://"));
  Serial.print(WiFi.localIP());
  Serial.print(F(":"));
  Serial.print(WEBSERVER_PORT);
  Serial.println(F("/status"));

  Serial.print(F("Adv Status page: http://"));
  Serial.print(WiFi.localIP());
  Serial.print(F(":"));
  Serial.print(WEBSERVER_PORT);
  Serial.println(F("/advanced-status"));

  Serial.print(F("Firmware page: http://"));
  Serial.print(WiFi.localIP());
  Serial.print(F(":"));
  Serial.print(WEBSERVER_PORT);
  Serial.println(F("/update"));
}


void setup() {

  // pinMode(16, INPUT); FOR FUTURE USE OF THE TILT SWITCH FEATURE

  pinMode(0, INPUT_PULLUP);
  bootMillis = millis();
  Serial.begin(115200);
  delay(2000);

  Serial.println();
  Serial.println(F("================================"));
  Serial.println(F("ESP8266 RTC MATRIX CLOCK"));
  Serial.print("Firmware version: ");
  Serial.println(FIRMWARE_VERSION);
  Serial.print(F("Timezone data: IANA "));
  Serial.println(MATRIXCLOCK_TZDB_RELEASE);
  Serial.print("Build date: ");
  Serial.println(__DATE__);
  Serial.print("Build time: ");
  Serial.println(__TIME__);
  Serial.println(F("================================"));

 rst_info *resetInfo = system_get_rst_info();

Serial.println(F("--------------------------------"));
Serial.println(F("ESP8266 RESET INFORMATION"));

Serial.print(F("Reset reason code : "));
Serial.println(resetInfo->reason);

Serial.print(F("Reset reason      : "));
Serial.println(ESP.getResetReason());

switch (resetInfo->reason) {

  case 0:
    Serial.println(F("Meaning           : Power On"));
    break;

  case 1:
    Serial.println(F("Meaning           : Hardware Watchdog"));
    break;

  case 2:
    Serial.println(F("Meaning           : Exception"));
    break;

  case 3:
    Serial.println(F("Meaning           : Software Watchdog"));
    break;

  case 4:
    Serial.println(F("Meaning           : Software/System Restart"));
    break;

  case 5:
    Serial.println(F("Meaning           : Deep-Sleep Wake"));
    break;

  case 6:
    Serial.println(F("Meaning           : External System Reset"));
    break;

  default:
    Serial.println(F("Meaning           : Unknown"));
    break;
}

if (resetInfo->reason >= 1 && resetInfo->reason <= 3) {

  Serial.print(F("Reset details     : "));
  Serial.println(ESP.getResetInfo());

}

Serial.println(F("--------------------------------"));
  // LittleFS info at boot
  if (LittleFS.begin()) {

    Serial.println(F("LITTLEFS STORAGE"));
    littleFSAvailable = true;
    Serial.println(F("LittleFS: mounted"));
    loadOtaTimestamp();

    NTP_SYNC_INTERVAL = configNtpSyncMinutes * 60000UL;

    // FOR DEBUGGING ONLY. WARNING: COMMENT IT OUT AFTER CLEARING THE FILESYSTEM AND RE-FLASH!!!!!
    //clearStatisticsFiles();

    FSInfo littleFsInfo;

    if (LittleFS.info(littleFsInfo)) {
      size_t littleFsTotal = littleFsInfo.totalBytes;
      size_t littleFsUsed = littleFsInfo.usedBytes;
      size_t littleFsFree = littleFsTotal - littleFsUsed;

      Serial.println(F("--------------------------------"));

      Serial.printf(
        "Total space = %lu bytes\n",
        (unsigned long)littleFsTotal);

      Serial.printf(
        "Used space  = %lu bytes\n",
        (unsigned long)littleFsUsed);

      Serial.printf(
        "Free space  = %lu bytes\n",
        (unsigned long)littleFsFree);

      if (littleFsTotal > 0) {
        Serial.printf(
          "Used        = %.2f %%\n",
          ((double)littleFsUsed / (double)littleFsTotal) * 100.0);
        Serial.println("--------------------------------");
      }

    } else {
      Serial.println(F("LittleFS: unable to read filesystem information"));
    }

    loadPersistentStatistics();
    loadDhtLifetime();
    loadDhtRolling();
    loadHeapStatistics();
    loadWriteStats();
    calculateDht24HourStats();

  
  } else {
    Serial.println(F("LittleFS: mount failed - statistics will not persist"));
  }

  WiFi.mode(WIFI_STA);
  initializeWifiPortalPassword();

  wifiPortalSsid = getDefaultHostname();
  configHostname = wifiPortalSsid;
  Serial.print(F("Default hostname: "));
  Serial.println(configHostname);

  loadConfig();  // reads config.json into String variables, including hostname
  applyConfiguredTimezone();  // sets localtime/DST rules without changing UTC/NTP time
  updateDayNameLanguage();
  updateManualNightTimeout();

  // Make sure startup mode is enabled
  if (!configModeEnabled[mode]) {
    do {
      mode++;

      if (mode >= 5) {
        mode = 0;
      }

    } while (!configModeEnabled[mode]);
  }

  NTP_SYNC_INTERVAL = configNtpSyncMinutes * 60000UL;

  // Exactly three configurable slots; polling policy is determined from each
  // hostname, so changing server order does not change its provider safeguards.
  ntpServer1 = configNtpServer1.c_str();
  ntpServer2 = configNtpServer2.c_str();
  ntpServer3 = configNtpServer3.c_str();

  Serial.print(F("NTP sync interval setting: "));
  Serial.print(configNtpSyncMinutes);
  Serial.println(F(" minutes (provider minimums and RATE backoff can extend it)"));
  Serial.println(F("NTP provider-based minimum intervals:"));
  for (uint8_t i = 0; i < NTP_SERVER_COUNT; i++) {
    if (ntpServerSlotConfigured(i)) {
      Serial.printf("  Server %u: %s -> %s\n", (unsigned)(i + 1),
                    getNtpServerHost(i), ntpIntervalDescription(i));
    } else {
      Serial.printf("  Server %u: (empty - skipped)\n", (unsigned)(i + 1));
    }
  }

  /* FOR DEBUGGING ONLY. Code to read CONFIGURATION files
  Serial.println(F("--------------------------------"));
  Serial.println(F("FILESYSTEM READ"));

  File f = LittleFS.open("/config.json", "r");

  if (f) {
    Serial.println(F("--------- config.json ----------"));

    while (f.available()) {
      Serial.write(f.read());
    }

    f.close();
  } else {
    Serial.println(F("Cannot open config.json"));
  }

  f = LittleFS.open("/heap.json", "r");

  if (f) {
    Serial.println(F("--------- heap.json ----------"));

    while (f.available()) {
      Serial.write(f.read());
    }

    Serial.println(F("--------------------------------"));

    f.close();
  } else {
    Serial.println(F("Cannot open heap.json"));
  }*/

  // I2C
  Wire.begin(I2C_SDA, I2C_SCL);

  // Watchdog
  ESP.wdtEnable(8000);

  // DHT11
  dht11.begin();

  // Matrix
  P.begin();
  P.setIntensity(configBrightness);
  P.setZoneEffect(0, true, PA_FLIP_LR);
  P.setTextAlignment(PA_CENTER);




// FOR DEBUGGING ONLY
// MANUAL AR WRITE: uncomment and change the value only when you intend to set it.
// Supported DS3231M aging-register values are -127 through +127.
//setDS3231MAgingOffset(0);

readDS3231MAgingOffset();

  bool rtcFound = initializeRTC();

  if (!rtcFound) {
    Serial.println(F("RTC not found"));

    rtcAvailable = false;
    rtcDetected = false;
  }

  // DS3231M SQW is an open-drain 1 Hz output. Use the ESP8266 internal
  // pull-up so the signal is defined when the RTC output is released.
  pinMode(DS3231_SQW_PIN, INPUT_PULLUP);

  if (rtcFound) {
    rtc.writeSqwPinMode(DS3231_SquareWave1Hz);
  }

  attachInterrupt(digitalPinToInterrupt(DS3231_SQW_PIN), ds3231SqwISR, FALLING);
  

  Serial.println(F("================================"));


  // FOR DEBUGGING ONLY. Uncomment ONLY if you want to erase saved credentials. Do not leave it on, comment it and reflash!
  //wifimanager.resetSettings();

  wifimanager.setConfigPortalBlocking(false);

  WiFi.setAutoReconnect(true);
  WiFi.persistent(true);

  // Use the configured hostname (custom value or MAC-derived default).
  // This must be set before WiFiManager starts the station connection.
  WiFi.hostname(configHostname);

  bool res = wifimanager.autoConnect(wifiPortalSsid.c_str(), wifiPortalPassword.c_str());
  portalStarted = (WiFi.softAPIP() != IPAddress(0, 0, 0, 0));

  if (WiFi.isConnected()) {
    initializeWifiConnection();
  } else if (!res) {
    Serial.println(F("WiFi Failed - AP portal active"));
  }

  // Initial NTP Sync
  startInitialNtpSync();
}

void updateClockDisplay()
{
  if (wifiPortalDisplayActive) {
    skipDisplayEngine = true;
    displayWifiPortalPassword();
    return;
  }

// MANUAL NIGHT NOTIFICATION

if (manualNightMessageActive)
{

    // Stop all normal display modes
    skipDisplayEngine = true;


    // Show message only once
    if (!manualNightMessageShown)
    {
        P.displayClear();


        P.displayText(
            manualNightMessage.c_str(),
            PA_CENTER,
            0,
            0,
            PA_PRINT,
            PA_NO_EFFECT
        );

        updateParolaDisplay();

        manualNightMessageShown = true;

        Serial.println(F("Manual Night message displayed"));
    }


    // Hold message time
    if (millis() - manualNightMessageStart >= MANUAL_NIGHT_MESSAGE_TIME)
    {
        manualNightMessageActive = false;
        manualNightMessageShown = false;

        P.displayClear();
        P.displayReset();

        skipDisplayEngine = false;

        if (pendingManualDark)
  {
    configNMBBehavior = MANUAL_NIGHT_DARK;
    pendingManualDark = false;

    // Force dark mode to re-apply
    nightDisplayApplied = false;

    Serial.println(F("Manual DARK activated"));
  }

        if (pendingManualDim)
  {
    configNMBBehavior = MANUAL_NIGHT_DIM;
    pendingManualDim = false;

    // Do not inherit dark state
    nightDisplayApplied = false;

    Serial.println(F("Manual DIM activated"));
    }

    Serial.println(F("Manual Night Message ended"));

    }
    }

    // MANUAL NIGHT TIMEOUT
    if (NMB_Active &&
    manualNightTimeoutMillis > 0 &&
    millis() - NMBStartTimer >= manualNightTimeoutMillis)

  {
    NMB_Active = false;
    configNMBBehavior = MANUAL_NIGHT_NORMAL;

    nightDisplayApplied = false;

    showManualNightMessage("EXIT");

    Serial.println(F("Manual Night timeout - returning to NORMAL operation"));
  
    return;
  }

// Display engine
    // if (!skipDisplayEngine && !displayInverted) FOR FUTURE USE IN TILT SWITCH FEATURE
    if (!skipDisplayEngine)
     {
        switch (mode)
        {
        case 0:
          {  
            // Display update engine
            DateTime displayTime = getLocalDateTime(now);

            if (configClockFormat == "24") {
              if (configLeadingZero == "ON") {
                snprintf(
                  newText,
                  sizeof(newText),
                  "%02d:%02d",
                  displayTime.hour(),
                  displayTime.minute());
              } else {
                snprintf(
                  newText,
                  sizeof(newText),
                  "%d:%02d",
                  displayTime.hour(),
                  displayTime.minute());
              }

            } else {

int hour12 = displayTime.hour() % 12;

if (hour12 == 0) {
    hour12 = 12;
}

char ap = (displayTime.hour() >= 12) ? 'P' : 'A';

if (configShowAmPm) {

    if (configLeadingZero == "ON") {
        snprintf(
          newText,
          sizeof(newText),
          "%02d:%02d%c",
          hour12,
          displayTime.minute(),
          ap);
    } else {
        snprintf(
          newText,
          sizeof(newText),
          "%d:%02d%c",
          hour12,
          displayTime.minute(),
          ap);
    }

} else {

    if (configLeadingZero == "ON") {
        snprintf(
          newText,
          sizeof(newText),
          "%02d:%02d",
          hour12,
          displayTime.minute());
    } else {
        snprintf(
          newText,
          sizeof(newText),
          "%d:%02d",
          hour12,
          displayTime.minute());
    }
} 
}

}
          break;

        case 1:
          {
            DateTime displayTime = getLocalDateTime(now);

            snprintf(
              newText,
              sizeof(newText),
              "%s",
              dayName[displayTime.dayOfTheWeek()]);
          }
          break;

        case 2:
          {
            DateTime displayTime = getLocalDateTime(now);

            snprintf(
              newText,
              sizeof(newText),
              "%02d/%02d",
              displayTime.month(),
              displayTime.day());
          }
          break;

        case 3:
          {

            if (isnan(tempF)) {
              strcpy(newText, "TEMP");
            } else {
              snprintf(
                newText,
                sizeof(newText),
                "%.0fF",
                tempF);
            }
          }
          break;

        case 4:
          {
            if (isnan(humid)) {
              strcpy(newText, "HUM");
            } else {
              snprintf(
                newText,
                sizeof(newText),
                "%.0f%%",
                humid);
            }
          }
          break;
      }
    }
}






// Extend the uptime clock continuously so cumulative elapsed time remains
// correct even after millis() wraps (approximately every 49.7 days).
void updateCumulativeRtcElapsedClock() {
  if (!cumulativeRtcDriftStarted) return;
  uint32_t nowMs = millis();
  uint32_t deltaMs = (uint32_t)(nowMs - cumulativeRtcLastElapsedUpdateMillis);
  cumulativeRtcElapsedSeconds += (double)deltaMs / 1000.0;
  cumulativeRtcLastElapsedUpdateMillis = nowMs;
}

void loop() {

  updateCumulativeRtcElapsedClock();
  ESP.wdtFeed();

  updateExtendedLocalMicros();
  processDS3231SQWDrift();

  if (millis() - lastDhtRollingSave >= DHT_ROLLING_SAVE_INTERVAL) {
    lastDhtRollingSave = millis();
    saveDhtRolling();
  }

  // WiFi Manager
  wifimanager.process();
  updateWifiPortalDisplayState();

  // In non-blocking mode autoConnect() returns before credentials are entered.
  // Complete connection setup once the station really reaches WL_CONNECTED.
  if (WiFi.isConnected() && !webServerStarted) {
    initializeWifiConnection();
  }

  if (WiFi.isConnected()) {
    if (webServerStarted && !mdnsStarted) startMdnsService();
    if (mdnsStarted) MDNS.update();
    server.handleClient();
  } else if (mdnsStarted) {
    MDNS.close();
    mdnsStarted = false;
  }

  // ========================================================
//                       OTA DISPLAY
// ========================================================

if (otaUpdateInProgress)
{
  updateParolaDisplay();
  return;
}

  // Initial NTP Sync
  startInitialNtpSync();

  unsigned long currentMs = millis();

  // WiFi State
  if (currentMs - lastWifiCheck >= WIFI_RECONNECT_INTERVAL) {
    lastWifiCheck = currentMs;

    if (!WiFi.isConnected()) {
      if (!wifiWasDisconnected) {
        Serial.println(F("WiFi lost"));

        wifiWasDisconnected = true;
        wifiFailStart = millis();

        if (ntpSyncPending) {
          ntpSyncPending = false;
          stopNtpClient();
          ntpRequestSqwPhaseValid = false;
          ntpRequestTransmitTimestampValid = false;

          if (startupNtpPending) {
            startupNtpRequested = false;
            Serial.println(F("Initial NTP interrupted - will retry"));
          }

          if (forceRtcCorrectionPending) {
            ntpFailoverPending = false;
            ntpPrimaryProbePending = false;
            lastForceRtcCorrectionScanMs = millis();
            Serial.printf("Manual force RTC correction remains pinned to server %u/3 while Wi-Fi reconnects.\n",
                          (unsigned)(forceRtcCorrectionServerIndex + 1));
          } else if (ntpPrimaryProbePending) {
            returnFromPrimaryProbeFailure("WiFi lost during preferred-server probe");
          } else {
            switchActiveNtpServer(0, true);
            ntpFailoverPending = true;
            lastFailoverScanMs = millis();
          }
        }
      }

      WiFi.reconnect();

      // Start portal if WiFi remains unavailable.
      if (!portalStarted && millis() - wifiFailStart >= WIFI_PORTAL_TIMEOUT) {
        Serial.println(F("Starting WiFi setup portal"));

        portalStarted = true;

        wifimanager.setConfigPortalTimeout(180);
        wifimanager.startConfigPortal(wifiPortalSsid.c_str(), wifiPortalPassword.c_str());
      }
    } else {
      // A successful station connection ends the setup-portal session.
      portalStarted = false;

      if (wifiWasDisconnected) {
        Serial.println(F("WiFi restored"));

        wifiReconnectCount++;

        Serial.print(F("WiFi reconnect count = "));
        Serial.println(wifiReconnectCount);

        wifiWasDisconnected = false;
        portalStarted = false;

        updateWifiRssiStatistics();
      }
    }
  }


  if (millis() - lastWifiRssiUpdate >= WIFI_RSSI_INTERVAL) {
    lastWifiRssiUpdate = millis();

    updateWifiRssiStatistics();
  }

  // Lowest free heap call
  if (millis() - lastHeapCheck >= HEAP_CHECK_INTERVAL) {
    lastHeapCheck = millis();
    updateLowestFreeHeap();
  }

  // WiFi Notification
  if (showWifiNotification) {
    displayWifiNotification();

    // Still allow NTP to complete.
    checkNtpSync();

    return;
  }

  checkNtpSync();

  probeRTC();

  // RTC Health
  runRTCHealthCheck();

  // NTP Scheduler
  runNtpScheduler();

  // Persistent NTP/RTC Statistics
  runPersistentStatisticsSave();

  // RTC Update
  updateRTC();

  // Serial Clock
  if ((rtcAvailable || ntpTimeValid) && currentMs - lastSerialTime >= SERIAL_TIME_INTERVAL) {
    lastSerialTime = currentMs;

    DateTime localTime = getLocalDateTime(now);

    Serial.printf(
      "%04d-%02d-%02d %02d:%02d:%02d\n",
      localTime.year(),
      localTime.month(),
      localTime.day(),
      localTime.hour(),
      localTime.minute(),
      localTime.second());
  }

  // DHT11
  if (currentMs - lastDhtRead >= DHT_READ_INTERVAL) {
    lastDhtRead = currentMs;
    updateDHT();
  }

  // Timed Serial measurement presentations
  presentNtpMeasurement();
  presentDs3231Measurement();

  // Statistics Presentation
  presentStatistics();

  // Persistent DHT11 Lifetime data
  runDhtLifetimeSave();

  if (!hasValidTime()) {
    strcpy(newText, "--:--");
  }
  else 
  {

// Night mode check
if (NMB_Active)
{
    // Manual Night Mode overrides Auto Night
    NMA_Active = false;
}
else if (configNMA == "ON")
{
    // Automatic Night Mode
    NMA_Active = isNightScheduleActive();
}
else
{
    NMA_Active = false;
}

    // Mode switching
    if (!(NMA_Active && configNMABehavior == "OFF") &&
    millis() - lastModeSwitch >= getModeDuration(mode))
    {
      lastModeSwitch = millis();

      // Advance to next enabled display mode

      do {
        mode++;

        if (mode >= 5) {
          mode = 0;
        }

      }

      while (!configModeEnabled[mode]);
    }

// Calculate effective Night Mode brightness
autoNightBrightness =
    min(configNMABrightness, min(configBrightness, (uint8_t)7));

manualNightBrightness =
    min(configNMBBrightness, min(configBrightness, (uint8_t)7));


// Mode display
// MANUAL NIGHT MODE HAS PRIORITY

if (NMB_Active)
{

    if (configNMBBehavior == MANUAL_NIGHT_DARK)
    {
        if (!nightDisplayApplied)
        {
            P.displayClear();

            MD_MAX72XX *mx = P.getGraphicObject();

            mx->clear();
            mx->setPoint(7, 16, true);
            mx->update();

            nightDisplayApplied = true;

            Serial.println(F("Manual Night DARK applied"));
        }

        skipDisplayEngine = true;
    }


    else if (configNMBBehavior == MANUAL_NIGHT_DIM)
    {
        
        P.setIntensity(manualNightBrightness);

        skipDisplayEngine = false;
    }

}

// AUTOMATIC NIGHT MODE
else if (NMA_Active)
{

    if (configNMABehavior == "OFF")
    {

        if (!nightDisplayApplied)
        {
            applyNightMode();

            MD_MAX72XX *mx = P.getGraphicObject();

            mx->clear();
            mx->setPoint(7, 16, true);
            mx->update();

            nightDisplayApplied = true;

            Serial.println(F("Auto Night OFF applied"));
        }

        skipDisplayEngine = true;

    }
    else if (configNMABehavior == "DIM")
    {

        if (!nightDisplayApplied)
        {
            applyNightMode();
            nightDisplayApplied = true;
        }

        skipDisplayEngine = false;
    }

}

// NORMAL OPERATION

else
{

    skipDisplayEngine = false;

    if (nightDisplayApplied)
    {
        nightDisplayApplied = false;

        strcpy(lastText, "");
        lastMode = -1;

    }

    P.setIntensity(configBrightness);
}

// GPIO0 MANUAL DISPLAY OVERRIDE BUTTON

if (configNMBGpio0) {

  bool gpio0State = digitalRead(0);


  // Button pressed
  if (gpio0State == LOW && gpio0LastState == HIGH) {

    gpio0PressStart = millis();
    gpio0ButtonActive = true;

  }


  // Button released
  if (gpio0State == HIGH && gpio0LastState == LOW) {

    if (gpio0ButtonActive) {

      unsigned long pressTime = millis() - gpio0PressStart;


      // 5 second hold = return to normal
      if (pressTime >= GPIO0_HOLD_TIME) {

      NMB_Active = false;
      configNMBBehavior = MANUAL_NIGHT_NORMAL;
      NMBStartTimer = 0;
      nightDisplayApplied = false;
      showManualNightMessage("EXIT");
      skipDisplayEngine = false;
      P.displayClear();

      Serial.println(F("Returning to normal operation"));

      gpio0ClickCount = 0;

      Serial.println(F("GPIO0 held for 4 seconds"));

}


      // short press = count clicks
      else {

        gpio0ClickCount++;
        gpio0LastRelease = millis();

      }

      gpio0ButtonActive = false;
    }
  }


  // Evaluate clicks after window expires
  if (gpio0ClickCount > 0 &&
      millis() - gpio0LastRelease > GPIO0_CLICK_WINDOW) {


    if (gpio0ClickCount == 2) {

  NMB_Active = true;
  NMBStartTimer = millis();
  pendingManualDim = true;
  showManualNightMessage("DIM");

  Serial.println(F("GPIO0 pressed 2 times"));

}


    else if (gpio0ClickCount >= 3) {

  NMB_Active = true;
  NMBStartTimer = millis();
  pendingManualDark = true;
  showManualNightMessage("DARK");

  Serial.println(F("GPIO0 pressed 3 times"));

}


    gpio0ClickCount = 0;

  }


  gpio0LastState = gpio0State;

}


// updateDisplayOrientation(); FOR FUTURE USE IN TILT SWITCH FEATURE

updateClockDisplay();

}

// Update Display If Changed
if (!skipDisplayEngine)
{

    if (strcmp(newText, lastText) != 0 || mode != lastMode) // Redraw filter
    {
        strcpy(lastText, newText);
        lastMode = mode;

        P.displayClear();  

        P.displayText(
          newText,
          PA_CENTER,
          0,
          0,
          PA_PRINT,
          PA_NO_EFFECT);
    }

    updateParolaDisplay();

}
}


// =====================================================
// FUTURE DEVELOPMENT: TILT SWITCH FEATURE
// =====================================================
// THIS CODE IS FOR A FUTURE TILT SWITCH FEATURE
/*bool isClockUpright() {
  static int stableState = HIGH;
  static int lastReading = HIGH;
  static unsigned long lastChangeTime = 0;

  int reading = digitalRead(16);

  if (reading != lastReading) {
    lastChangeTime = millis();
    lastReading = reading;
  }

  if (millis() - lastChangeTime >= 500) {
    stableState = reading;
  }

  return stableState == HIGH;
}

void updateDisplayOrientation()
{
  static bool lastOrientation = true;

  bool upright = isClockUpright();

  displayInverted = !upright;

  if (upright == lastOrientation)
  {
    return;
  }

  lastOrientation = upright;

  if (displayInverted)
  {
    Serial.println(F("DISPLAY ORIENTATION: INVERTED"));

    skipDisplayEngine = true;
  }
  else
  {
    Serial.println(F("DISPLAY ORIENTATION: UPRIGHT"));

    skipDisplayEngine = false;

    P.displayClear();
  }
}*/
