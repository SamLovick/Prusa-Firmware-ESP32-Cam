/**
   @file prusalink.cpp

   @brief PrusaLink (v1) print-state poller. See prusalink.h.

   @bug: no known bug
*/

#include "prusalink.h"

#if (defined(ENABLE_PRUSALINK) && (true == ENABLE_PRUSALINK))

#include <WiFi.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>

#include "log.h"
#include "camera.h"
#include "avi.h"
#include "ov5640_af.h"
#include "cfg.h"

static String currentState = F("unknown");
static bool wasPrinting = false;
static bool autoStartedRecording = false;
static uint32_t lastPollMs = 0;
static bool autoTimelapseEnabled = PRUSALINK_AUTO_TIMELAPSE;  ///< runtime toggle (default from mcu_cfg.h)
static String plIp = "";           ///< printer IP (from config)
static String plKey = "";          ///< API key (from config)
static bool plCfgLoaded = false;   ///< config loaded from EEPROM

/* load the printer IP + API key from EEPROM */
void PrusaLink_LoadCfg() {
  plIp = SystemConfig.LoadPrusaLinkIp();
  plKey = SystemConfig.LoadPrusaLinkApiKey();
  plCfgLoaded = true;
}

/* update the printer IP + API key and persist them (blank key = keep current) */
void PrusaLink_SetConfig(String i_ip, String i_key) {
  if (i_ip.length() > 0) {
    plIp = i_ip;
    SystemConfig.SavePrusaLinkIp(i_ip);
  }
  if (i_key.length() > 0) {
    plKey = i_key;
    SystemConfig.SavePrusaLinkApiKey(i_key);
  }
  plCfgLoaded = true;
  lastPollMs = 0;  /* poll again promptly with the new config */
}

String PrusaLink_GetIp() {
  if (false == plCfgLoaded) { PrusaLink_LoadCfg(); }
  return plIp;
}

bool PrusaLink_IsKeySet() {
  if (false == plCfgLoaded) { PrusaLink_LoadCfg(); }
  return (plKey.length() > 0);
}

/* Consider these states as "a print is active" (recording should run) */
static bool StateIsActive(const String &s) {
  return (s == F("PRINTING")) || (s == F("PAUSED"));
}

#if (defined(ENABLE_TIMELAPSE_VIDEO) && (true == ENABLE_TIMELAPSE_VIDEO))
/**
   @brief Start a timelapse video for the current print (auto).
*/
static void PrusaLink_StartTimelapse() {
  if (false == SystemLog.GetCardDetectedStatus()) {
    SystemLog.AddEvent(LogLevel_Warning, F("[PrusaLink] Print started but no SD card - timelapse skipped"));
    return;
  }
  if (true == TimelapseAvi.IsRecording()) {
    return;  /* already recording (e.g. started manually) */
  }
  if (false == SystemLog.CheckDir(SD_MMC, TIMELAPS_PHOTO_FOLDER)) {
    SystemLog.CreateDir(SD_MMC, TIMELAPS_PHOTO_FOLDER);
  }
  String fn = String(TIMELAPS_PHOTO_FOLDER) + "/" + TIMELAPS_VIDEO_PREFIX + SystemLog.GetSystemTime() + TIMELAPS_VIDEO_SUFFIX;
  if (true == TimelapseAvi.Begin(fn, SystemCamera.GetFrameSizeWidth(), SystemCamera.GetFrameSizeHeight(), TIMELAPS_VIDEO_FPS)) {
    autoStartedRecording = true;
    SystemLog.AddEvent(LogLevel_Info, F("[PrusaLink] Print started - timelapse recording: "), fn);
  }
}

/**
   @brief Stop the auto-started timelapse video when the print ends.
*/
static void PrusaLink_StopTimelapse() {
  if ((true == TimelapseAvi.IsRecording()) && (true == autoStartedRecording)) {
    TimelapseAvi.End();
    SystemLog.AddEvent(LogLevel_Info, F("[PrusaLink] Print ended - timelapse stopped"));
  }
  autoStartedRecording = false;
}
#endif

/**
   @brief Handle a printer-state transition.
*/
static void PrusaLink_HandleState(const String &state) {
  bool printing = StateIsActive(state);

  if ((true == printing) && (false == wasPrinting)) {
    SystemLog.AddEvent(LogLevel_Info, F("[PrusaLink] Printer state -> "), state);
#if (false == PRUSALINK_TIMELAPSE_WAIT) && (defined(ENABLE_TIMELAPSE_VIDEO) && (true == ENABLE_TIMELAPSE_VIDEO))
    if (true == autoTimelapseEnabled) {
      PrusaLink_StartTimelapse();
    }
#endif
  } else if ((false == printing) && (true == wasPrinting)) {
    SystemLog.AddEvent(LogLevel_Info, F("[PrusaLink] Printer state -> "), state);
#if (defined(ENABLE_TIMELAPSE_VIDEO) && (true == ENABLE_TIMELAPSE_VIDEO))
    PrusaLink_StopTimelapse();  /* always finalize an auto-started recording, even if just disabled */
#endif
  }

  wasPrinting = printing;
}

/**
   @brief Work out when the printer has really started printing, then focus the
          camera and start the timelapse. PrusaLink reports PRINTING from the
          moment a job starts, but during homing, heat soaking, bed levelling
          and heating the X beam can be right in front of the camera.
          The signal is the nozzle target. A Core One job sets the levelling
          temperature, an idle temperature while the bed soaks, the levelling
          temperature again, and then the printing temperature: the first target
          above all the earlier ones. Both delays count from the moment the
          nozzle reaches it. The levelling temperature itself doesn't matter
          (170 C for PLA and PETG, 25 C below printing for PC and PA).
          If the camera restarts in the middle of a print, there is no rise to
          see: then a hot nozzle is enough.
*/
static void PrusaLink_HandlePrintStart(const String &state, float temp, float target) {
  static bool seenIdle = false;       /* false until the printer was seen not printing: camera restarted during a print */
  static bool active = false;
  static uint32_t activeSinceMs = 0;
  static float maxTarget = 0;         /* highest nozzle target seen in this job */
  static bool heatingForPrint = false;
  static bool timing = false;
  static uint32_t hotSinceMs = 0;
  static bool focusDone = false;
  static bool recordDone = false;

  if (false == StateIsActive(state)) {  /* no print: get ready for the next one */
    seenIdle = true;
    active = false;
    maxTarget = 0;
    heatingForPrint = false;
    timing = false;
    focusDone = false;
    recordDone = false;
    return;
  }
  if (false == active) {
    active = true;
    activeSinceMs = millis();
    heatingForPrint = (false == seenIdle) && (target >= PRINT_START_MIN_NOZZLE_TEMP);
  }

  /* The first seconds are skipped: the target can still be the one from preheating by hand. */
  if (((millis() - activeSinceMs) >= PRINT_START_IGNORE_MS) && (target > maxTarget)) {
    if (maxTarget >= PRINT_START_MIN_LEVEL_TEMP) {  /* from levelling to printing, or a hotter later layer */
      heatingForPrint = true;
      timing = false;
      focusDone = false;
    }
    maxTarget = target;
    SystemLog.AddEvent(LogLevel_Info, F("[PrusaLink] Highest nozzle target in this job: "), String(target, 0));
  }

  const bool hot = (true == heatingForPrint) && (state == F("PRINTING")) && (target > 0) && (temp >= (target - 5.0f));
  if (false == hot) {
    timing = false;
  } else if (false == timing) {
    timing = true;
    hotSinceMs = millis();
  }
  const uint32_t hotMs = (true == timing) ? (millis() - hotSinceMs) : 0;
  /* for printers or filaments without such a target */
  const bool waitedLong = ((millis() - activeSinceMs) >= PRINT_START_MAX_WAIT_MS);

#if (true == ENABLE_AUTOFOCUS_ON_PRINT) && (defined(ENABLE_OV5640_AUTOFOCUS) && (true == ENABLE_OV5640_AUTOFOCUS))
  if ((false == focusDone) && ((hotMs >= PRINT_START_FOCUS_DELAY_MS) || ((true == waitedLong) && (false == heatingForPrint)))) {
    focusDone = true;
    if (true == OV5640_AfAvailable()) {
      SystemLog.AddEvent(LogLevel_Info, F("[PrusaLink] Printing under way - focusing the camera"));
      if (false == OV5640_AfSingle()) {
        SystemLog.AddEvent(LogLevel_Warning, F("[PrusaLink] Autofocus command failed"));
      }
    }
  }
#endif

#if (true == PRUSALINK_TIMELAPSE_WAIT) && (defined(ENABLE_TIMELAPSE_VIDEO) && (true == ENABLE_TIMELAPSE_VIDEO))
  if ((false == recordDone) && ((hotMs >= PRINT_START_RECORD_DELAY_MS) || (true == waitedLong))) {
    recordDone = true;
    if (true == autoTimelapseEnabled) {
      PrusaLink_StartTimelapse();
    }
  }
#endif
}

/**
   @brief Poll the PrusaLink API for the current printer state.
*/
void PrusaLink_Poll() {
  /* rate limit */
  if ((lastPollMs != 0) && ((millis() - lastPollMs) < (PRUSALINK_POLL_INTERVAL_S * 1000UL))) {
    return;
  }
  lastPollMs = millis();

  if (false == plCfgLoaded) {
    PrusaLink_LoadCfg();
  }

  if (WL_CONNECTED != WiFi.status()) {
    currentState = F("no wifi");
    return;
  }
  if (plKey.length() == 0) {
    currentState = F("no api key");
    return;
  }

  String url = "http://" + plIp + "/api/v1/status";

  WiFiClient client;
  HTTPClient http;
  http.setConnectTimeout(PRUSALINK_HTTP_TIMEOUT_MS);
  http.setTimeout(PRUSALINK_HTTP_TIMEOUT_MS);

  if (false == http.begin(client, url)) {
    currentState = F("http error");
    return;
  }
  http.addHeader("X-Api-Key", plKey);

  int code = http.GET();
  if (code == 200) {
    String payload = http.getString();
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, payload);
    if (err) {
      currentState = F("bad json");
    } else {
      const char *st = doc["printer"]["state"] | "UNKNOWN";
      currentState = String(st);
      PrusaLink_HandleState(currentState);
      PrusaLink_HandlePrintStart(currentState, doc["printer"]["temp_nozzle"] | 0.0f, doc["printer"]["target_nozzle"] | 0.0f);
    }
  } else if (code == 401 || code == 403) {
    currentState = F("auth failed");
  } else {
    currentState = "offline (" + String(code) + ")";
  }

  http.end();
}

String PrusaLink_GetState() {
  return currentState;
}

bool PrusaLink_IsPrinting() {
  return StateIsActive(currentState);
}

void PrusaLink_SetAutoTimelapse(bool i_data) {
  autoTimelapseEnabled = i_data;
  SystemLog.AddEvent(LogLevel_Info, F("[PrusaLink] Auto timelapse: "), String(i_data ? "enabled" : "disabled"));
}

bool PrusaLink_GetAutoTimelapse() {
  return autoTimelapseEnabled;
}

#endif // ENABLE_PRUSALINK
/* EOF */
