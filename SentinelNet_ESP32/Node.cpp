#include "Node.h"
#include "Packet.h"
#include <LoRa.h>
#include <algorithm>
#include <stdlib.h>
#include <limits.h>
#include <Preferences.h>

#ifndef SENTINELNET_NODE_FRIENDLY_NAME
#define SENTINELNET_NODE_FRIENDLY_NAME "Node"
#endif

// Invalid-packet diagnostics: independent 30-second summaries per field-family.
#include <vector>
struct InvalidLogState { String family; unsigned long lastPrintedAt; uint32_t repeats; size_t latestBytes; String latestRaw; };
static std::vector<InvalidLogState> invalidLogStates;
static const unsigned long INVALID_LOG_SUMMARY_MS = 30000UL;

static void appendFamilyKey(String& family, const String& field) {
    int eq = field.indexOf('=');
    String key = eq > 0 ? field.substring(0, eq) : field;
    key.trim();
    if (!key.length()) key = "?";
    if (family.length()) family += ",";
    family += key;
}

static String invalidPacketPreview(const String& packet, size_t maxBytes = 48) {
    static const char* hx = "0123456789ABCDEF";
    String out;
    const size_t count = packet.length() < maxBytes ? packet.length() : maxBytes;
    out.reserve(count * 2 + 8);
    for (size_t i = 0; i < count; ++i) {
        uint8_t c = (uint8_t)packet[(int)i];
        if (c >= 32 && c <= 126) {
            out += (char)c;
        } else {
            out += "\\x";
            out += hx[(c >> 4) & 0x0F];
            out += hx[c & 0x0F];
        }
    }
    if (packet.length() > count) out += "...";
    return out;
}

static String invalidPacketFamily(const String& packet) {
    // Do not derive a signature from arbitrary binary garbage. Random RF noise
    // otherwise produces a different "family" for every packet and defeats the
    // intended log throttling. Valid-looking v2 packets get a compact schema key;
    // everything else is intentionally grouped into one RF-noise family.
    if (!packet.startsWith("V=2|")) return "NON_V2_RF";

    String family;
    int start = 0;
    while (start < (int)packet.length()) {
        int end = packet.indexOf('|', start);
        if (end < 0) end = (int)packet.length();
        String field = packet.substring(start, end);
        appendFamilyKey(family, field);
        start = end + 1;
    }
    return family.length() ? family : String("V2_EMPTY");
}

static void logInvalidPacketThrottled(const String& packet) {
    String family = invalidPacketFamily(packet);
    unsigned long now = millis();
    size_t i = 0;
    for (; i < invalidLogStates.size(); ++i) if (invalidLogStates[i].family == family) break;
    if (i == invalidLogStates.size()) {
        // Bound diagnostic memory if malformed senders produce many schemas.
        const size_t MAX_INVALID_FAMILIES = 32;
        if (invalidLogStates.size() >= MAX_INVALID_FAMILIES) invalidLogStates.erase(invalidLogStates.begin());
        InvalidLogState state; state.family = family; state.lastPrintedAt = now;
        state.repeats = 0; state.latestBytes = packet.length(); state.latestRaw = packet;
        invalidLogStates.push_back(state);
        Serial.println("[RADIO][INVALID] family=" + family +
                       " | bytes=" + String(packet.length()) +
                       " | preview=" + invalidPacketPreview(packet));
        return;
    }
    InvalidLogState& state = invalidLogStates[i];
    ++state.repeats; state.latestBytes = packet.length(); state.latestRaw = packet;
    if ((unsigned long)(now - state.lastPrintedAt) >= INVALID_LOG_SUMMARY_MS) {
        Serial.println("[RADIO][INVALID-SUMMARY] family=" + family +
                       " | repeats=" + String(state.repeats) +
                       " | latest_bytes=" + String(state.latestBytes) +
                       " | preview=" + invalidPacketPreview(state.latestRaw));
        state.repeats = 0; state.lastPrintedAt = now;
    }
}

// Serial control-plane log throttling. HELLO/TOPO packets continue on their
// normal mesh cadence; only repeated Serial lines are throttled. Each neighbor
// or topology origin prints immediately on first sight, then refreshes at most
// once per minute.
struct ControlLogState {
    String nodeId;
    unsigned long lastPrintedAt;
};

static std::vector<ControlLogState> helloLogStates;
static std::vector<ControlLogState> topologyLogStates;
static const unsigned long CONTROL_LOG_REFRESH_MS = 60000UL;
static const unsigned long RECENT_RECEIVED_WINDOW_MS = 30UL * 60UL * 1000UL;

static String formatKnownNodeCountdown(unsigned long seconds) {
    const unsigned long minutes = seconds / 60UL;
    const unsigned long remainder = seconds % 60UL;
    String out;
    if (minutes < 10UL) out += "0";
    out += String(minutes);
    out += ":";
    if (remainder < 10UL) out += "0";
    out += String(remainder);
    return out;
}

static bool shouldPrintControlLog(std::vector<ControlLogState>& states, const String& nodeId) {
    const unsigned long now = millis();
    for (ControlLogState& state : states) {
        if (state.nodeId == nodeId) {
            if ((unsigned long)(now - state.lastPrintedAt) >= CONTROL_LOG_REFRESH_MS) {
                state.lastPrintedAt = now;
                return true;
            }
            return false;
        }
    }

    if (states.size() >= 32) states.erase(states.begin());
    ControlLogState state;
    state.nodeId = nodeId;
    state.lastPrintedAt = now;
    states.push_back(state);
    return true;
}

// Non-blocking receiver alert state machine. MARK SEEN is handled
// through the OLED message-actions menu and SELECT/BACK controls.
#ifndef SENTINELNET_BUZZER_PIN
#define SENTINELNET_BUZZER_PIN 4
#endif
#ifndef SENTINELNET_STATUS_LED_PIN
#define SENTINELNET_STATUS_LED_PIN 2
#endif

static int routeMetric(const std::vector<String>& route) {
    return route.size() > 0 ? (int)route.size() - 1 : 9999;
}

static String routePathText(const std::vector<String>& route) {
    String out;
    for (size_t i = 0; i < route.size(); ++i) {
        if (i) out += " -> ";
        String id = route[i];
        if (id.length() > 11) id = id.substring(id.length() - 11);
        out += id;
    }
    return out;
}

static String topologyHex32(uint32_t value) {
    char buffer[9];
    snprintf(buffer, sizeof(buffer), "%08lX", (unsigned long)value);
    return String(buffer);
}

// Sequence numbers use serial-number arithmetic so uint32_t wrap-around does
// not permanently freeze topology learning.
static bool topologySequenceNewer(uint32_t incoming, uint32_t current) {
    return (int32_t)(incoming - current) > 0;
}

// Lower cost means a more usable path. Hop count is the base cost, while
// weaker RSSI/SNR progressively add penalty so the topology learned in Part 1
// can guide routing without requiring geographic coordinates.
static int topologyLinkCost(int rssi, float snr) {
    int cost = 100;

    if (rssi < -50) {
        int penalty = (-rssi - 50) * 4;
        if (penalty > 400) penalty = 400;
        cost += penalty;
    }

    if (snr < 5.0f) {
        int penalty = (int)((5.0f - snr) * 20.0f);
        if (penalty > 400) penalty = 400;
        cost += penalty;
    }

    return cost;
}

static String nextSemicolonField(const String& text, int& cursor) {
    if (cursor < 0 || cursor >= (int)text.length()) return "";
    int end = text.indexOf(';', cursor);
    if (end < 0) end = (int)text.length();
    String field = text.substring(cursor, end);
    cursor = end + 1;
    return field;
}

static std::vector<String> splitTopologyRecords(const String& text) {
    std::vector<String> records;
    int at = 0;
    while (at < (int)text.length()) {
        int end = text.indexOf(';', at);
        if (end < 0) end = (int)text.length();
        if (end > at) records.push_back(text.substring(at, end));
        at = end + 1;
    }
    return records;
}

static bool sameFragmentGroup(const Message& message, const String& groupId) {
    return message.fragmented && message.fragmentGroupId == groupId;
}

static void syncFragmentSessionRoute(Node::FragmentSendSession* session,
                                     const std::vector<String>& route) {
    if (session == nullptr || route.size() < 2) return;
    session->route = route;
}


static String utf8CodepointSlice(const String& text, size_t startCodepoint, size_t count) {
    String out;
    if (count == 0) return out;

    size_t codepoint = 0;
    size_t byteIndex = 0;
    size_t startByte = (size_t)-1;
    while (byteIndex < text.length()) {
        if (codepoint == startCodepoint) {
            startByte = byteIndex;
            break;
        }
        uint8_t c = (uint8_t)text[byteIndex];
        size_t width = 1;
        if ((c & 0x80) == 0) width = 1;
        else if ((c & 0xE0) == 0xC0) width = 2;
        else if ((c & 0xF0) == 0xE0) width = 3;
        else if ((c & 0xF8) == 0xF0) width = 4;
        if (byteIndex + width > text.length()) width = 1;
        byteIndex += width;
        ++codepoint;
    }

    if (startCodepoint == codepoint && byteIndex >= text.length()) return out;
    if (startByte == (size_t)-1) startByte = byteIndex;

    byteIndex = startByte;
    size_t taken = 0;
    while (byteIndex < text.length() && taken < count) {
        uint8_t c = (uint8_t)text[byteIndex];
        size_t width = 1;
        if ((c & 0x80) == 0) width = 1;
        else if ((c & 0xE0) == 0xC0) width = 2;
        else if ((c & 0xF0) == 0xE0) width = 3;
        else if ((c & 0xF8) == 0xF0) width = 4;
        if (byteIndex + width > text.length()) width = 1;
        out += text.substring(byteIndex, byteIndex + width);
        byteIndex += width;
        ++taken;
    }
    return out;
}

static size_t utf8CodepointCount(const String& text) {
    size_t count = 0;
    for (size_t i = 0; i < text.length();) {
        uint8_t c = (uint8_t)text[i];
        size_t width = 1;
        if ((c & 0x80) == 0) width = 1;
        else if ((c & 0xE0) == 0xC0) width = 2;
        else if ((c & 0xF0) == 0xE0) width = 3;
        else if ((c & 0xF8) == 0xF0) width = 4;
        if (i + width > text.length()) width = 1;
        i += width;
        ++count;
    }
    return count;
}


Node::Node() {
    nodeId = "";
    friendlyName = SENTINELNET_NODE_FRIENDLY_NAME;
    isOnline = false;
    radioFrequency = 433E6;
    radioSs = 5;
    radioRst = 14;
    radioDio0 = 26;
    lastHelloAt = 0;
    nextHelloAt = 0;
    lastTopologyAt = 0;
    nextTopologyAt = 0;
    topologyBootId = 0;
    topologySequence = 1;
    topologyPartIndex = 0;
    lastMaintenanceAt = 0;
    lastBatteryReadAt = 0;
    batteryVoltage = 0.0f;
    batteryPercent = 255;
    batteryReadingValid = false;
    lastFragmentTxAt = 0;
    activeFragmentTxMessageId = "";
    lastLocalMessageAt = 0;
    localMessageCooldownActive = false;
    radioQuietUntil = 0;
    alertActive = false;
    alertToneOn = false;
    pendingSeenAck = Message();
    pendingSeenAckActive = false;
    pendingSeenAckCreatedAt = 0;
    pendingSeenAckNextAttemptAt = 0;
    pendingSeenAckAttempts = 0;
    alertStartedAt = 0;
    alertPhaseAt = 0;
    alertDurationMs = 0;
    alertPulsePeriodMs = 0;
    alertFrequencyHz = 0;
    lastDisplayAt = 0;
    uiCommittedDestination = "";
    uiHighlightIndex = 0;
    uiMenuActive = false;
    uiReturnToMessageAfterTarget = false;
    uiMessageViewActive = false;
    uiMessagePage = 0;
    uiMessagePageCount = 1;
    uiMessageViewStartedAt = 0;
    uiMessageNextPageAt = 0;
    uiNetworkStatusActive = false;
    uiNetworkState = "";
    uiNetworkDestination = "";
    uiNetworkRoute = "";
    uiNetworkDetail = "";
    uiNetworkStatusUntil = 0;
    uiNoticeActive = false;
    uiNoticeTitle = "";
    uiNoticeLine1 = "";
    uiNoticeLine2 = "";
    uiNoticeLine3 = "";
    uiNoticeUntil = 0;
    uiExpiryMessageId = "";
    uiExpiryLastSecond = ULONG_MAX;
    uiMode = UI_HOME;
    uiMenuIndex = 0;
    uiPriorityIndex = 0;
    uiMessageChoiceIndex = 0;
    uiActionIndex = 0;
    uiConfirmIndex = 0;
    uiViewMessagesIndex = 0;
    uiHistoryIndex = -1;
    uiSelectedHistoryMessageId = "";
    uiViewingSentHistory = false;
    uiViewingReceivedHistory = false;
    uiOpenedFromRecentReceived = false;
    uiPendingContent = "";
    uiPendingPriority = "";
    uiPendingDestination = "";
    uiPendingBroadcast = false;
    uiReturnToMessageAfterTarget = false;
    uiDestinationFromMainMenu = false;
    uiNetworkMenuIndex = 0;
    uiNetworkListIndex = 0;
    uiSettingsSectionIndex = 0;
    uiSettingsItemIndex = 0;
    settingsAutoName = true;
    settingsCustomName = "";
    settingsBuzzerEnabled = true;
    settingsLedEnabled = true;
    settingsAlertRepeatEnabled = true;
    settingsDisplayContrast = 0xCF;
    settingsBatteryDisplayStyle = 2;
    settingsAutoPageEnabled = true;
    settingsPageSeconds = 7;
    settingsShowExpiryEnabled = true;
    settingsSendDelaySeconds = 10;
    settingsTestAlertActive = false;
    settingsTestAlertUntil = 0;
    knownNodeRosterDirty = false;
    knownNodeRosterSaveAt = 0;
    pendingBroadcasts.clear();
}

void Node::setFriendlyName(const String& name) {
    String cleaned = name;
    cleaned.trim();
    cleaned.replace(";", " ");
    cleaned.replace("\r", " ");
    cleaned.replace("\n", " ");
    while (cleaned.indexOf("  ") >= 0) cleaned.replace("  ", " ");

    if ((cleaned == "AUTO" || cleaned == "auto") || cleaned.length() == 0) {
        settingsAutoName = true;
        settingsCustomName = "";
        refreshAutomaticFriendlyName();
        saveSettings();
        nextHelloAt = millis();
        Serial.println("[NAME] automatic network node naming enabled | name=" + friendlyName);
        return;
    }

    if (cleaned.length() > 12) cleaned = cleaned.substring(0, 12);
    settingsAutoName = false;
    settingsCustomName = cleaned;
    friendlyName = cleaned;
    saveSettings();
    learnNodeLabel(nodeId, friendlyName);
    nextHelloAt = millis();
    Serial.println("[NAME] local custom friendly name -> " + friendlyName + " | id=" + nodeId);
}

void Node::loadSettings() {
    Preferences prefs;
    prefs.begin("sentinelnet", true);
    settingsAutoName = prefs.getBool("autoName", true);
    settingsCustomName = prefs.getString("customName", "");
    settingsBuzzerEnabled = prefs.getBool("buzzer", true);
    settingsLedEnabled = prefs.getBool("led", true);
    settingsAlertRepeatEnabled = prefs.getBool("alertRep", true);
    settingsDisplayContrast = (uint8_t)prefs.getUChar("contrast", 0xCF);
    settingsBatteryDisplayStyle = (uint8_t)prefs.getUChar("batStyle", 2);
    settingsAutoPageEnabled = prefs.getBool("autoPage", true);
    settingsPageSeconds = prefs.getUChar("pageSecs", 7);
    settingsShowExpiryEnabled = prefs.getBool("showExpiry", true);
    settingsSendDelaySeconds = prefs.getUChar("sendDelay", (uint8_t)(DEFAULT_LOCAL_MESSAGE_COOLDOWN_MS / 1000UL));
    String roster = prefs.getString("roster", "");
    prefs.end();

    if (settingsPageSeconds != 3 && settingsPageSeconds != 5 &&
        settingsPageSeconds != 7 && settingsPageSeconds != 10) {
        settingsPageSeconds = 7;
    }
    const uint8_t validContrasts[] = {0x20, 0x60, 0xA0, 0xCF, 0xFF};
    bool validContrast = false;
    for (uint8_t value : validContrasts) {
        if (settingsDisplayContrast == value) { validContrast = true; break; }
    }
    if (!validContrast) settingsDisplayContrast = 0xCF;
    if (settingsBatteryDisplayStyle > 6) settingsBatteryDisplayStyle = 2;
    const uint8_t validSendDelays[] = {0, 5, 10, 15, 30, 60};
    bool validSendDelay = false;
    for (uint8_t value : validSendDelays) {
        if (settingsSendDelaySeconds == value) { validSendDelay = true; break; }
    }
    if (!validSendDelay) settingsSendDelaySeconds = (uint8_t)(DEFAULT_LOCAL_MESSAGE_COOLDOWN_MS / 1000UL);

    knownNodeRoster.clear();
    knownNodeRosterDirty = false;
    knownNodeRosterSaveAt = 0;
    int cursor = 0;
    while (cursor < (int)roster.length()) {
        int end = roster.indexOf(',', cursor);
        if (end < 0) end = roster.length();
        String id = roster.substring(cursor, end);
        id.trim();
        if (id.length()) {
            bool exists = false;
            for (const String& existing : knownNodeRoster) if (existing == id) { exists = true; break; }
            if (!exists && knownNodeRoster.size() < MAX_NODE_LABELS) knownNodeRoster.push_back(id);
        }
        cursor = end + 1;
    }

    if (!settingsAutoName && settingsCustomName.length()) {
        friendlyName = settingsCustomName;
    } else {
        settingsAutoName = true;
        settingsCustomName = "";
        refreshAutomaticFriendlyName();
    }
}

void Node::saveSettings() const {
    Preferences prefs;
    prefs.begin("sentinelnet", false);
    prefs.putBool("autoName", settingsAutoName);
    prefs.putString("customName", settingsCustomName);
    prefs.putBool("buzzer", settingsBuzzerEnabled);
    prefs.putBool("led", settingsLedEnabled);
    prefs.putBool("alertRep", settingsAlertRepeatEnabled);
    prefs.putUChar("contrast", settingsDisplayContrast);
    prefs.putUChar("batStyle", settingsBatteryDisplayStyle);
    prefs.putBool("autoPage", settingsAutoPageEnabled);
    prefs.putUChar("pageSecs", settingsPageSeconds);
    prefs.putBool("showExpiry", settingsShowExpiryEnabled);
    prefs.putUChar("sendDelay", settingsSendDelaySeconds);

    String roster;
    for (size_t i = 0; i < knownNodeRoster.size(); ++i) {
        if (i) roster += ',';
        roster += knownNodeRoster[i];
    }
    prefs.putString("roster", roster);
    prefs.end();
}

void Node::resetSettingsToDefaults() {
    Preferences prefs;
    prefs.begin("sentinelnet", false);
    prefs.clear();
    prefs.end();

    settingsAutoName = true;
    settingsCustomName = "";
    settingsBuzzerEnabled = true;
    settingsLedEnabled = true;
    settingsAlertRepeatEnabled = true;
    settingsDisplayContrast = 0xCF;
    settingsBatteryDisplayStyle = 2;
    settingsAutoPageEnabled = true;
    settingsPageSeconds = 7;
    settingsShowExpiryEnabled = true;
    settingsSendDelaySeconds = (uint8_t)(DEFAULT_LOCAL_MESSAGE_COOLDOWN_MS / 1000UL);
    knownNodeRoster.clear();
    knownNodeRosterDirty = false;
    knownNodeRosterSaveAt = 0;
    friendlyName = "Node";
    refreshAutomaticFriendlyName();
    applySettingsToDisplay();
    nextHelloAt = millis();
}

void Node::applySettingsToDisplay() {
    if (display.isReady()) display.setContrast(settingsDisplayContrast);
}

unsigned long Node::messagePageIntervalMs() const {
    return (unsigned long)settingsPageSeconds * 1000UL;
}

unsigned long Node::messageSendDelayMs() const {
    return (unsigned long)settingsSendDelaySeconds * 1000UL;
}

void Node::runSettingsAlertTest() {
    settingsTestAlertActive = true;
    settingsTestAlertUntil = millis() + 450UL;
    if (settingsBuzzerEnabled) tone(SENTINELNET_BUZZER_PIN, 1500, 350UL);
    else noTone(SENTINELNET_BUZZER_PIN);
    digitalWrite(SENTINELNET_STATUS_LED_PIN, settingsLedEnabled ? HIGH : LOW);
    setUiNotice("ALERT TEST", settingsBuzzerEnabled ? "BUZZER: ON" : "BUZZER: OFF",
                settingsLedEnabled ? "LED: ON" : "LED: OFF", "450ms TEST", 900UL);
}

void Node::updateSettingsTestAlert() {
    if (!settingsTestAlertActive) return;
    if ((long)(millis() - settingsTestAlertUntil) >= 0) {
        noTone(SENTINELNET_BUZZER_PIN);
        if (!alertActive) digitalWrite(SENTINELNET_STATUS_LED_PIN, LOW);
        settingsTestAlertActive = false;
        settingsTestAlertUntil = 0;
    }
}

static float sentinelBatteryPercentFromCurve(float voltage) {
    struct Point { float voltage; float percent; };
    static const Point curve[] = {
        {4.20f, 100.0f},
        {4.15f,  95.0f},
        {4.10f,  90.0f},
        {4.05f,  80.0f},
        {4.00f,  70.0f},
        {3.95f,  60.0f},
        {3.90f,  50.0f},
        {3.85f,  40.0f},
        {3.80f,  30.0f},
        {3.75f,  20.0f},
        {3.70f,  15.0f},
        {3.65f,  10.0f},
        {3.60f,   5.0f},
        {3.50f,   0.0f}
    };
    constexpr size_t count = sizeof(curve) / sizeof(curve[0]);

    if (voltage >= curve[0].voltage) return 100.0f;
    if (voltage <= curve[count - 1].voltage) return 0.0f;

    for (size_t i = 0; i + 1 < count; ++i) {
        const float highV = curve[i].voltage;
        const float highP = curve[i].percent;
        const float lowV = curve[i + 1].voltage;
        const float lowP = curve[i + 1].percent;
        if (voltage <= highV && voltage >= lowV) {
            const float ratio = (voltage - lowV) / (highV - lowV);
            return lowP + ratio * (highP - lowP);
        }
    }
    return 0.0f;
}

float Node::batteryPercentFromVoltage(float voltage) const {
    return sentinelBatteryPercentFromCurve(voltage);
}

void Node::updateBatteryMonitor(bool force) {
    if (!force && lastBatteryReadAt != 0 &&
        (unsigned long)(millis() - lastBatteryReadAt) < BATTERY_UPDATE_INTERVAL_MS) {
        return;
    }

    lastBatteryReadAt = millis();

    uint32_t millivoltTotal = 0;
    uint32_t rawTotal = 0;
    for (uint8_t i = 0; i < BATTERY_ADC_SAMPLES; ++i) {
        rawTotal += (uint32_t)analogRead(BATTERY_ADC_PIN);
        millivoltTotal += (uint32_t)analogReadMilliVolts(BATTERY_ADC_PIN);
        delay(2);
    }

    const float rawAverage = rawTotal / (float)BATTERY_ADC_SAMPLES;
    const float adcVoltage = (millivoltTotal / (float)BATTERY_ADC_SAMPLES) / 1000.0f;

    // A raw near-zero reading means the battery/divider is disconnected.
    // An implausibly high ADC voltage is treated as invalid instead of
    // publishing a false full-battery reading.
    if (rawAverage < 20.0f || adcVoltage <= 0.02f) {
        batteryVoltage = 0.0f;
        batteryPercent = 255;
        batteryReadingValid = false;
        return;
    }

    if (adcVoltage > 2.20f) {
        batteryReadingValid = false;
        batteryPercent = 255;
        return;
    }

    batteryVoltage = adcVoltage * BATTERY_VOLTAGE_CAL_FACTOR;
    float percent = batteryPercentFromVoltage(batteryVoltage);
    if (percent < 0.0f) percent = 0.0f;
    if (percent > 100.0f) percent = 100.0f;
    batteryPercent = (uint8_t)(percent + 0.5f);
    batteryReadingValid = true;
}

void Node::rememberKnownNode(const String& id) {
    if (id.length() == 0 || id == nodeId) return;
    for (const String& known : knownNodeRoster) if (known == id) return;
    if (knownNodeRoster.size() >= MAX_NODE_LABELS) {
        // Keep the roster stable rather than evicting an old identity just because
        // the local topology cache has churned. The Settings reset can clear it.
        return;
    }
    knownNodeRoster.push_back(id);
    knownNodeRosterDirty = true;
    knownNodeRosterSaveAt = millis() + 1500UL;
    refreshAutomaticFriendlyName();
}

int Node::nodeNumberForId(const String& id) const {
    // Automatic Node N labels are derived from the CURRENT network view, not the
    // persistent historical roster. This prevents a one-node network from being
    // called Node 2/Node 3 simply because those IDs were seen in the past.
    const unsigned long now = millis();
    std::vector<String> current;

    auto addUnique = [&](const String& candidate) {
        if (candidate.length() == 0) return;
        for (const String& existing : current) {
            if (existing == candidate) return;
        }
        current.push_back(candidate);
    };

    addUnique(nodeId);

    for (const NeighborInfo& neighbor : neighbors) {
        if (neighbor.online && now - neighbor.lastSeen <= NEIGHBOR_TIMEOUT) {
            addUnique(neighbor.nodeId);
        }
    }

    for (const TopologyEdgeInfo& edge : topologyEdges) {
        if (now - edge.lastUpdatedAt <= TOPOLOGY_EDGE_TIMEOUT) {
            addUnique(edge.sourceNodeId);
            addUnique(edge.neighborNodeId);
        }
    }

    for (const TopologyOriginInfo& origin : topologyOrigins) {
        if (now - origin.lastUpdatedAt <= TOPOLOGY_EDGE_TIMEOUT) {
            addUnique(origin.nodeId);
        }
    }

    for (const RouteEntry& route : routes) {
        if (route.route.size() < 2) continue;
        if (now - route.learnedAt > TOPOLOGY_ROUTE_MAX_AGE) continue;
        if (!hasLiveNeighbor(route.route[1])) continue;
        addUnique(route.destination);
    }

    // If this ID is being formatted from a currently valid UI/network record it
    // should already be present. Keep a deterministic fallback for logging or a
    // transient detail view rather than resurrecting the persistent roster.
    addUnique(id);

    std::sort(current.begin(), current.end(), [](const String& a, const String& b) {
        return a < b;
    });
    current.erase(std::unique(current.begin(), current.end()), current.end());

    for (size_t i = 0; i < current.size(); ++i) {
        if (current[i] == id) return (int)i + 1;
    }
    return 1;
}

String Node::autoNodeLabelForId(const String& id) const {
    return "Node " + String(nodeNumberForId(id));
}

void Node::refreshAutomaticFriendlyName() {
    if (!settingsAutoName || nodeId.length() == 0) return;
    const String newName = autoNodeLabelForId(nodeId);
    if (friendlyName != newName) {
        friendlyName = newName;
        learnNodeLabel(nodeId, friendlyName);
        nextHelloAt = millis();
    }
}

std::vector<String> Node::knownNodeIdsForUi() const {
    const unsigned long now = millis();
    std::vector<String> current;

    auto addUnique = [&](const String& id) {
        if (id.length() == 0 || id == nodeId) return;
        for (const String& existing : current) {
            if (existing == id) return;
        }
        current.push_back(id);
    };

    bool hasLiveDirect = false;
    for (const NeighborInfo& neighbor : neighbors) {
        const bool live = (unsigned long)(now - neighbor.lastSeen) <= NEIGHBOR_TIMEOUT;
        if (live) {
            hasLiveDirect = true;
            addUnique(neighbor.nodeId);
            continue;
        }

        // Keep a previously direct peer visible for five minutes after the
        // link transitions offline. The countdown is based on offlineSince,
        // not lastSeen, so the peer gets the full retention window after the
        // normal 45-second direct-link timeout has elapsed.
        if (neighbor.offlineSinceValid &&
            (unsigned long)(now - neighbor.offlineSince) < KNOWN_OFFLINE_RETENTION_MS) {
            addUnique(neighbor.nodeId);
        }
    }

    // Multi-hop topology is only considered current while at least one direct
    // link is live. Offline direct peers above are retained independently, so
    // they remain visible even if every neighbor has powered off.
    if (hasLiveDirect) {
        for (const TopologyEdgeInfo& edge : topologyEdges) {
            if ((unsigned long)(now - edge.lastUpdatedAt) <= TOPOLOGY_EDGE_TIMEOUT) {
                addUnique(edge.sourceNodeId);
                addUnique(edge.neighborNodeId);
            }
        }

        for (const TopologyOriginInfo& origin : topologyOrigins) {
            if ((unsigned long)(now - origin.lastUpdatedAt) <= TOPOLOGY_EDGE_TIMEOUT) {
                addUnique(origin.nodeId);
            }
        }

        for (const RouteEntry& route : routes) {
            if (route.route.size() < 2) continue;
            if ((unsigned long)(now - route.learnedAt) > TOPOLOGY_ROUTE_MAX_AGE) continue;
            if (!hasLiveNeighbor(route.route[1])) continue;
            addUnique(route.destination);
        }
    }

    std::sort(current.begin(), current.end(), [](const String& a, const String& b) {
        return a < b;
    });
    current.erase(std::unique(current.begin(), current.end()), current.end());
    return current;
}

unsigned long Node::offlineNeighborRemainingSeconds(const String& id) const {
    const unsigned long now = millis();
    for (const NeighborInfo& neighbor : neighbors) {
        if (neighbor.nodeId != id ||
            (unsigned long)(now - neighbor.lastSeen) <= NEIGHBOR_TIMEOUT ||
            !neighbor.offlineSinceValid) {
            continue;
        }

        const unsigned long elapsed = (unsigned long)(now - neighbor.offlineSince);
        if (elapsed >= KNOWN_OFFLINE_RETENTION_MS) return 0;
        const unsigned long remainingMs = KNOWN_OFFLINE_RETENTION_MS - elapsed;
        // Ceiling division keeps the display at 00:01 until the entry expires.
        return (remainingMs + 999UL) / 1000UL;
    }
    return 0;
}

int Node::knownNodeCountForUi() const {
    return (int)knownNodeIdsForUi().size();
}

String Node::getFriendlyName() const {
    return friendlyName;
}

void Node::learnNodeLabel(const String& id, const String& name) {
    if (id.length() == 0 || id == nodeId || name.length() == 0) return;

    for (NodeLabelInfo& entry : nodeLabels) {
        if (entry.nodeId == id) {
            entry.friendlyName = name;
            entry.lastSeen = millis();
            return;
        }
    }

    if (nodeLabels.size() >= MAX_NODE_LABELS) {
        size_t oldest = 0;
        for (size_t i = 1; i < nodeLabels.size(); ++i) {
            if ((unsigned long)(millis() - nodeLabels[i].lastSeen) >
                (unsigned long)(millis() - nodeLabels[oldest].lastSeen)) {
                oldest = i;
            }
        }
        nodeLabels.erase(nodeLabels.begin() + oldest);
    }

    NodeLabelInfo entry;
    entry.nodeId = id;
    entry.friendlyName = name;
    entry.lastSeen = millis();
    nodeLabels.push_back(entry);
}

String Node::displayNodeLabel(const String& id) const {
    if (id.length() == 0) return "-";
    if (id == "ALL NODES") return id;

    // Automatic names are derived from the persistent known-node roster so a
    // returning offline node keeps its number. Custom names remain user-owned.
    if (id == nodeId) {
        if (settingsAutoName) return autoNodeLabelForId(id);
        return friendlyName;
    }

    for (const NodeLabelInfo& entry : nodeLabels) {
        if (entry.nodeId != id || !entry.friendlyName.length()) continue;
        if (settingsAutoName && entry.friendlyName.startsWith("Node ")) {
            return autoNodeLabelForId(id);
        }
        return entry.friendlyName;
    }

    if (settingsAutoName) return autoNodeLabelForId(id);
    return id;
}

String Node::displayRouteLabels(const String& route) const {
    if (route.length() == 0) {
        if (uiNetworkState == "RREQ" || uiNetworkState == "ROUTING") return "PATH: SEARCHING";
        return "PATH: -";
    }
    String out;
    int start = 0;
    while (start < (int)route.length()) {
        int sep = route.indexOf(" -> ", start);
        String id = sep < 0 ? route.substring(start) : route.substring(start, sep);
        id.trim();
        if (out.length()) out += " -> ";
        String label = id;
        for (const NodeLabelInfo& entry : nodeLabels) {
            // Route strings used by older/logging helpers may contain the
            // compact shortId() form. Accept both the full ID and the short
            // form so friendly names remain visible everywhere on the OLED.
            if ((entry.nodeId == id || shortId(entry.nodeId) == id) &&
                entry.friendlyName.length()) {
                label = entry.friendlyName;
                break;
            }
        }
        if ((id == nodeId || shortId(nodeId) == id) && friendlyName.length()) {
            label = friendlyName;
        }
        out += label;
        if (sep < 0) break;
        start = sep + 4;
    }
    return out;
}

String Node::buildAutomaticNodeId() const {
#if defined(ESP_ARDUINO_VERSION_MAJOR)
    uint64_t chip = ESP.getEfuseMac();
#else
    uint64_t chip = ESP.getEfuseMac();
#endif
    char buffer[24];
    snprintf(buffer, sizeof(buffer), "SN-%04lX-%04lX",
             (unsigned long)((chip >> 32) & 0xFFFF),
             (unsigned long)(chip & 0xFFFF));
    return String(buffer);
}

String Node::shortId(const String& id) const {
    // Keep the full compact ESP32 node-id shape (SN-XXXX-XXXX) readable.
    if (id.length() <= 12) return id;
    return id.substring(id.length() - 12);
}

void Node::beginRadio(long frequency, int ss, int rst, int dio0) {
    radioFrequency = frequency;
    radioSs = ss;
    radioRst = rst;
    radioDio0 = dio0;

    nodeId = buildAutomaticNodeId();
    loadSettings();
    refreshAutomaticFriendlyName();

    const bool oledReady = display.begin();
    analogReadResolution(12);
    analogSetPinAttenuation(BATTERY_ADC_PIN, ADC_11db);
    updateBatteryMonitor(true);

    if (!oledReady) {
        Serial.println("[OLED] initialization failed | expected SSD1306 128x64 at 0x3C | SDA=21 SCL=22");
    } else {
        applySettingsToDisplay();
        display.showBoot(nodeId, false);
    }

    LoRa.setPins(ss, rst, dio0);

    if (!LoRa.begin(frequency)) {
        Serial.println("LoRa initialization failed!");
        isOnline = false;
        if (oledReady) display.showBoot(nodeId, false);
        return;
    }

    LoRa.setTxPower(17);
    LoRa.enableCrc();
    // Keep the SX1278 in RX whenever it is not transmitting. This materially
    // improves ACK/FRAG_DONE capture on stop-and-wait delivery.
    LoRa.receive();
    randomSeed((unsigned long)micros() ^ (unsigned long)millis());

    topologyBootId = (uint32_t)(ESP.getEfuseMac() & 0xFFFFFFFFULL) ^
                     (uint32_t)micros() ^
                     (uint32_t)random(1, 0x7FFFFFFF);
    if (topologyBootId == 0) topologyBootId = 1;
    topologySequence = 1;
    topologyPartIndex = 0;
    lastTopologyAt = 0;

    // Do not make every node transmit its first HELLO at the exact same
    // millisecond after boot. A synchronized first beacon can collide on a
    // half-duplex SX1278, especially when two boards are powered together.
    // The normal 5-second HELLO cadence continues after this small startup
    // jitter.
    nextHelloAt = millis() + 500UL + (unsigned long)random(0, 1000);
    nextTopologyAt = millis() + TOPOLOGY_INTERVAL + (unsigned long)random(0, 2500);

    isOnline = true;

    Serial.println();
    Serial.println("+------------------------------------------------+");
    Serial.println("|              SENTINELNET MESH                 |");
    Serial.println("+------------------------------------------------+");
    Serial.println(" Node   : " + nodeId + " | name=" + friendlyName);
    Serial.println(" Radio  : 433 MHz | CRC=ON | TX=17 dBm");
    Serial.println(" Topo   : ON | hello=5s | share=12s | route=60s | custody=10m");
    Serial.println(" Route  : Dijkstra | hop + RSSI/SNR cost");
    Serial.println(" Store  : automatic | priority-aware | TTL protected");
    Serial.println(" Frag   : UTF-8 split | ACK | 350 ms guard");
    Serial.println(" Security: HMAC-SHA256-128");
    Serial.println(" OLED    : SSD1306 128x64 | I2C SDA=21 SCL=22 | ADDR=0x3C");
    Serial.println(" Battery : GPIO34 | 98k/98k divider | calibrated ADC | update=5s");
    Serial.println(" Buttons : PREV=16 NEXT=17 SELECT=13 BACK=27 SOS=25");
    Serial.println(" Nav     : hold PREV/NEXT 500ms -> auto-step every 170ms");
    Serial.println(" Serial  : type HELP for the log legend and commands");
    Serial.println("------------------------------------------------");
    if (display.isReady()) display.showBoot(displayNodeLabel(nodeId), true);
}

void Node::tick() {
    if (!isOnline) return;

    int packetSize = LoRa.parsePacket();
    if (packetSize) {
        String packet;
        packet.reserve(packetSize + 1);

        while (LoRa.available()) {
            packet += (char)LoRa.read();
        }

        Message message = packetToMessage(packet);
        if (isValidPacket(message, packet)) {
            receiveMessage(message);
        } else {
            logInvalidPacketThrottled(packet);
        }
    }

    updateReceiverAlert();
    updateSettingsTestAlert();
    if (settingsAutoPageEnabled && uiMode == UI_MESSAGE_VIEW && uiMessageViewActive &&
        uiMessagePageCount > 1 && (long)(millis() - uiMessageNextPageAt) >= 0) {
        uiMessagePage = (uiMessagePage + 1) % uiMessagePageCount;
        uiMessageViewStartedAt = millis();
        uiMessageNextPageAt = uiMessageViewStartedAt + messagePageIntervalMs();
        renderUiMessagePage();
    }
    processPendingControlTx();
    processPendingSeenAck();
    processPendingFragmentCompletions();
    processPendingBroadcasts();
    unsigned long now = millis();

    if (display.isReady() && (lastDisplayAt == 0 || now - lastDisplayAt >= 1000UL)) {
        renderUiMode();
        lastDisplayAt = now;
    }

    if (nextHelloAt == 0 || (long)(now - nextHelloAt) >= 0) {
        if (fragmentTrafficActive() || radioBackgroundTxQuiet()) {
            // Do not inject a periodic HELLO into the middle of a fragmented
            // DATA/ACK exchange. The exchange is already serialized; retry the
            // HELLO shortly after the active fragment transaction finishes.
            nextHelloAt = now + 250UL;
        } else {
            sendHello();
            lastHelloAt = now;
            nextHelloAt = now + HELLO_INTERVAL + (unsigned long)random(0, 1500);
        }
    }

    if (nextTopologyAt == 0 || (long)(now - nextTopologyAt) >= 0) {
        if (fragmentTrafficActive() || radioBackgroundTxQuiet()) {
            // Topology advertisements are background control traffic. Never
            // insert one into the middle of a fragmented DATA/ACK exchange.
            nextTopologyAt = now + 500UL;
        } else {
            sendTopology();
            lastTopologyAt = now;
            nextTopologyAt = now + TOPOLOGY_INTERVAL + (unsigned long)random(0, 2500);
        }
    }

    if (lastBatteryReadAt == 0 || now - lastBatteryReadAt >= BATTERY_UPDATE_INTERVAL_MS) {
        updateBatteryMonitor();
    }

    if (lastMaintenanceAt == 0 || now - lastMaintenanceAt >= MAINTENANCE_INTERVAL) {
        maintenance();
        lastMaintenanceAt = now;
    }
}


void Node::rebuildUiDestinations() {
    std::vector<String> candidates;
    const unsigned long now = millis();

    auto addCandidate = [&](const String& id) {
        if (id.length() == 0 || id == nodeId) return;
        for (const String& existing : candidates) {
            if (existing == id) return;
        }
        rememberKnownNode(id);
        if (candidates.size() < MAX_UI_DESTINATIONS - 1) {
            candidates.push_back(id);
        }
    };

    // Direct nodes are always current network participants.
    for (const NeighborInfo& neighbor : neighbors) {
        if (neighbor.online && now - neighbor.lastSeen <= NEIGHBOR_TIMEOUT) {
            addCandidate(neighbor.nodeId);
        }
    }

    // Fresh topology is allowed to contribute multi-hop destinations, but stale
    // topology must not resurrect old nodes in the Send Message selector.
    for (const TopologyEdgeInfo& edge : topologyEdges) {
        if (now - edge.lastUpdatedAt > TOPOLOGY_EDGE_TIMEOUT) continue;
        addCandidate(edge.sourceNodeId);
        addCandidate(edge.neighborNodeId);
    }

    for (const TopologyOriginInfo& origin : topologyOrigins) {
        if (now - origin.lastUpdatedAt <= TOPOLOGY_EDGE_TIMEOUT) {
            addCandidate(origin.nodeId);
        }
    }

    // A cached route is only a current UI destination when its first hop is
    // currently live and the route itself has not gone stale.
    for (const RouteEntry& entry : routes) {
        if (entry.route.size() < 2) continue;
        if (now - entry.learnedAt > TOPOLOGY_ROUTE_MAX_AGE) continue;
        if (!hasLiveNeighbor(entry.route[1])) continue;
        addCandidate(entry.destination);
    }

    std::sort(candidates.begin(), candidates.end(), [](const String& a, const String& b) {
        return a < b;
    });

    uiDestinations = candidates;

    // Broadcast is meaningful only when there is at least one other node in the
    // current network view. A one-node device must not show a misleading
    // "ALL NODES" choice alongside ghost Node 2/Node 3 entries.
    if (!uiDestinations.empty()) {
        uiDestinations.push_back("ALL NODES");
    }

    // A previously selected target may have disappeared from the current mesh
    // view. Clear it instead of leaving a ghost target on the Home screen.
    if (uiCommittedDestination.length()) {
        bool committedStillValid = false;
        for (const String& destination : uiDestinations) {
            if (destination == uiCommittedDestination) {
                committedStillValid = true;
                break;
            }
        }
        if (!committedStillValid) {
            uiCommittedDestination = "";
        }
    }

    if (uiDestinations.empty()) {
        uiHighlightIndex = 0;
        return;
    }

    if (uiHighlightIndex < 0) uiHighlightIndex = 0;
    if (uiHighlightIndex >= (int)uiDestinations.size()) {
        uiHighlightIndex = (int)uiDestinations.size() - 1;
    }

    // When the selector is being opened from idle, restore the previously
    // committed target only if it is still in the current network view.
    if (!uiMenuActive && uiCommittedDestination.length()) {
        for (size_t i = 0; i < uiDestinations.size(); ++i) {
            if (uiDestinations[i] == uiCommittedDestination) {
                uiHighlightIndex = (int)i;
                return;
            }
        }
    }
}

void Node::renderUiDestinationMenu() {
    if (!display.isReady()) return;

    const size_t count = uiDestinations.size();
    if (count == 0) {
        display.showDestinationMenu("No nodes available", "", "", 0, 0);
        return;
    }

    if (uiHighlightIndex < 0) uiHighlightIndex = 0;
    if (uiHighlightIndex >= (int)count) uiHighlightIndex = (int)count - 1;

    const int highlight = uiHighlightIndex;

    // Keep the three visible rows stable. The arrow moves between rows; the
    // underlying node names only shift when the highlighted item reaches the
    // edge of the three-row viewport. This makes PREV/NEXT feel like a normal
    // list selector instead of reordering the list on every press.
    size_t start = 0;
    if (count > 3) {
        // Keep the selection arrow moving through row 0 -> row 1 -> row 2.
        // Only when it reaches an edge do we slide the 3-row viewport.
        if (highlight >= 2) {
            start = (size_t)(highlight - 2);
            const size_t maxStart = count - 3;
            if (start > maxStart) start = maxStart;
        }
    }

    String visible[3];
    for (int row = 0; row < 3; ++row) {
        const size_t index = start + (size_t)row;
        if (index < count) {
            const String id = uiDestinations[index];
            visible[row] = (id == "ALL NODES") ? id : displayNodeLabel(id);
        } else {
            visible[row] = "";
        }
    }

    const uint8_t selectedRow = (uint8_t)(highlight - (int)start);
    const size_t knownCount = (count > 0 && uiDestinations.back() == "ALL NODES") ? (count - 1) : count;
    display.showDestinationMenu(visible[0], visible[1], visible[2], knownCount, selectedRow);
}

void Node::renderUiMessagePage() {
    if (!display.isReady() || !uiMessageViewActive) return;

    if (uiMessagePageCount == 0) uiMessagePageCount = 1;
    if (uiMessagePage >= uiMessagePageCount) uiMessagePage = uiMessagePageCount - 1;

    if (uiViewingSentHistory) {
        if (uiSelectedHistoryMessageId.length()) {
            for (size_t i = 0; i < sentHistory.size(); ++i) {
                if (sentHistory[i].messageId == uiSelectedHistoryMessageId) {
                    uiHistoryIndex = (int)i;
                    break;
                }
            }
        }
        if (uiHistoryIndex < 0 || uiHistoryIndex >= (int)sentHistory.size()) {
            uiViewingSentHistory = false;
            uiSelectedHistoryMessageId = "";
            uiHistoryIndex = -1;
            uiMessageViewActive = false;
            uiMode = UI_VIEW_MESSAGES_MENU;
            renderUiViewMessagesMenu();
            return;
        }
        const SentHistoryEntry& entry = sentHistory[(size_t)uiHistoryIndex];
        display.showMessagePage(
            entry.broadcast ? String("ALL NODES") : displayNodeLabel(entry.destination),
            normalizePriority(entry.priority),
            entry.content,
            uiMessagePage,
            uiMessagePageCount,
            0,
            true,
            true
        );
        return;
    }

    if (uiViewingReceivedHistory) {
        if (uiSelectedHistoryMessageId.length()) {
            for (size_t i = 0; i < receivedHistory.size(); ++i) {
                if (receivedHistory[i].messageId == uiSelectedHistoryMessageId) {
                    uiHistoryIndex = (int)i;
                    break;
                }
            }
        }
        if (uiHistoryIndex < 0 || uiHistoryIndex >= (int)receivedHistory.size()) {
            uiViewingReceivedHistory = false;
            uiSelectedHistoryMessageId = "";
            uiHistoryIndex = -1;
            uiMessageViewActive = false;
            uiMode = UI_VIEW_MESSAGES_MENU;
            renderUiViewMessagesMenu();
            return;
        }
        const ReceivedHistoryEntry& entry = receivedHistory[(size_t)uiHistoryIndex];
        display.showMessagePage(
            displayNodeLabel(entry.sender),
            normalizePriority(entry.priority),
            entry.content,
            uiMessagePage,
            uiMessagePageCount,
            0,
            false,
            true
        );
        return;
    }

    const unsigned long now = millis();
    const unsigned long elapsed = now - alertStartedAt;
    const unsigned long remainingSeconds = elapsed >= alertDurationMs
        ? 0UL
        : (alertDurationMs - elapsed + 999UL) / 1000UL;

    display.showMessagePage(
        displayNodeLabel(alertMessage.sender),
        normalizePriority(alertMessage.priority),
        alertMessage.content,
        uiMessagePage,
        uiMessagePageCount,
        remainingSeconds,
        false,
        false,
        settingsShowExpiryEnabled
    );
}

bool Node::renderUiExpiryCountdown() {
    if (!display.isReady() || !settingsShowExpiryEnabled) return false;

    const unsigned long now = millis();
    bool found = false;
    unsigned long bestRemaining = ULONG_MAX;
    String bestState;
    String bestDestination;
    String bestPriority;

    auto consider = [&](const String& state, const String& destination,
                        const String& priority, unsigned long createdAt) {
        if (createdAt == 0) return;
        const String p = normalizePriority(priority);
        unsigned long timeout = NORMAL_MESSAGE_TIMEOUT;
        if (p == "SOS") timeout = SOS_MESSAGE_TIMEOUT;
        else if (p == "HIGH") timeout = HIGH_MESSAGE_TIMEOUT;
        const unsigned long elapsed = now - createdAt;
        const unsigned long remaining = elapsed >= timeout ? 0UL : (timeout - elapsed);
        if (!found || remaining < bestRemaining) {
            found = true;
            bestRemaining = remaining;
            bestState = state;
            bestDestination = destination;
            bestPriority = p;
        }
    };

    for (const Message& message : storedMessages) {
        consider(message.messageType == "CUSTODY" || message.status == "STORED_CUSTODY" ? "CUSTODY" : "STORED",
                 message.receiver, message.priority, message.createdAt);
    }
    for (const Message& message : pendingMessages) {
        consider("PENDING", message.receiver, message.priority, message.createdAt);
    }
    for (const FragmentSendSession& session : fragmentSessions) {
        consider("FRAG", session.receiver, session.priority, session.createdAt);
    }
    for (const Message& message : sentMessages) {
        if (message.acknowledged || message.status == "FAILED" || message.status == "DELIVERED") continue;
        consider(message.fragmented ? "FRAG" : "SENT", message.receiver, message.priority, message.createdAt);
    }

    if (!found) return false;

    const unsigned long remainingSeconds = bestRemaining == 0 ? 0UL : (bestRemaining + 999UL) / 1000UL;
    display.showExpiryCountdown(
        bestState,
        displayNodeLabel(bestDestination),
        bestPriority,
        remainingSeconds
    );

    if (uiExpiryMessageId != bestDestination + "|" + bestState || uiExpiryLastSecond != remainingSeconds) {
        const String key = bestDestination + "|" + bestState;
        const bool announce = (uiExpiryMessageId != key);
        if (announce || remainingSeconds <= 10UL) {
            log("[UI][EXPIRY] " + bestState +
                " | to=" + shortId(bestDestination) +
                " | left=" + String(remainingSeconds) + "s");
        }
        uiExpiryMessageId = key;
        uiExpiryLastSecond = remainingSeconds;
    }

    return true;
}

bool Node::renderUiNetworkStatus() {
    if (!display.isReady() || !uiNetworkStatusActive) return false;

    const unsigned long now = millis();
    if (uiNetworkStatusUntil != 0 && (long)(now - uiNetworkStatusUntil) >= 0) {
        uiNetworkStatusActive = false;
        return false;
    }

    display.showNetworkStatus(
        uiNetworkState,
        displayNodeLabel(uiNetworkDestination),
        displayRouteLabels(uiNetworkRoute),
        uiNetworkDetail
    );
    return true;
}

bool Node::renderUiNotice() {
    if (!display.isReady() || !uiNoticeActive) return false;

    display.showUiNotice(uiNoticeTitle, uiNoticeLine1, uiNoticeLine2, uiNoticeLine3);
    return true;
}

void Node::setUiNotice(const String& title,
                       const String& line1,
                       const String& line2,
                       const String& line3,
                       unsigned long durationMs) {
    uiNoticeTitle = title;
    uiNoticeLine1 = line1;
    uiNoticeLine2 = line2;
    uiNoticeLine3 = line3;
    uiNoticeActive = display.isReady();
    uiNoticeUntil = millis() + durationMs;

    // A human-facing notice is intentionally exclusive: do not let a lower
    // priority network status replace it on the next 1-second display tick.
    uiNetworkStatusActive = false;
    if (uiNoticeActive) {
        renderUiNotice();
    }
}

std::vector<String> Node::composeRouteViaCurrent(const std::vector<String>& existingRoute,
                                                  const std::vector<String>& tailRoute) const {
    std::vector<String> merged;
    if (tailRoute.empty()) return merged;

    const int currentInExisting = routeIndex(existingRoute, nodeId);
    if (currentInExisting >= 0) {
        merged.reserve((size_t)currentInExisting + tailRoute.size());
        for (int i = 0; i <= currentInExisting; ++i) {
            const String& id = existingRoute[(size_t)i];
            if (id.length() == 0) return {};
            // The preserved prefix itself must be simple. A loop here is already
            // evidence that the route should not be extended.
            for (const String& prior : merged) {
                if (prior == id) return {};
            }
            merged.push_back(id);
        }
    } else {
        if (tailRoute[0] == nodeId) {
            merged.push_back(nodeId);
        } else {
            // A route built from the current node is authoritative when the
            // existing route does not contain this node. Do not invent a prefix.
            merged.push_back(nodeId);
        }
    }

    if (tailRoute.empty() || tailRoute[0] != nodeId) return {};
    size_t tailStart = 1;

    for (size_t i = tailStart; i < tailRoute.size(); ++i) {
        const String& id = tailRoute[i];
        if (id.length() == 0) return {};
        // A tail that re-enters the preserved prefix would create a routing loop.
        // Reject the merge and let callers fall back to the fresh tail route.
        if (routeContains(merged, id)) return {};
        // The replacement/tail route itself must also be loop-free.
        for (size_t j = tailStart; j < i; ++j) {
            if (tailRoute[j] == id) return {};
        }
        merged.push_back(id);
    }

    if (merged.size() < 2 || (merged.front() != nodeId && currentInExisting < 0)) return {};
    if (merged.size() > MAX_ROUTE_NODES) merged.clear();
    return merged;
}

bool Node::isSafeRouteReplacement(const std::vector<String>& existingRoute,
                                   const std::vector<String>& candidateRoute) const {
    if (candidateRoute.size() < 2 || candidateRoute.front() != nodeId) return false;

    // The candidate itself must be simple. Dijkstra normally guarantees this,
    // but callers may also pass cached/rebuilt control routes.
    for (size_t i = 0; i < candidateRoute.size(); ++i) {
        if (candidateRoute[i].length() == 0) return false;
        for (size_t j = 0; j < i; ++j) {
            if (candidateRoute[i] == candidateRoute[j]) return false;
        }
    }

    // If the packet already travelled through a prefix before reaching this
    // node, the replacement must not send it back through that prefix. Otherwise
    // a caller that falls back to a fresh tail after a rejected merge could
    // silently recreate the very loop composeRouteViaCurrent rejected.
    const int currentIndex = routeIndex(existingRoute, nodeId);
    if (currentIndex >= 0) {
        for (size_t i = 1; i < candidateRoute.size(); ++i) {
            for (int j = 0; j < currentIndex; ++j) {
                if (candidateRoute[i] == existingRoute[(size_t)j]) return false;
            }
        }
    }

    return candidateRoute.size() <= MAX_ROUTE_NODES;
}

bool Node::buildReturnRoute(const std::vector<String>& forwardRoute,
                            const String& originalSender,
                            std::vector<String>& returnRoute) const {
    returnRoute.clear();
    if (originalSender.length() == 0 || originalSender == nodeId) return false;

    // Preferred path: preserve the authenticated end-to-end route that the
    // logical DATA packet carried. This is deterministic and avoids requiring
    // fresh topology just to return an ACK/SEEN_ACK/FRAG_DONE.
    if (!forwardRoute.empty() && routeContains(forwardRoute, nodeId) &&
        routeContains(forwardRoute, originalSender)) {
        reverseRoute(forwardRoute, returnRoute);
        if (returnRoute.size() >= 2 && returnRoute.front() == nodeId &&
            returnRoute.back() == originalSender) {
            return true;
        }
        returnRoute.clear();
    }

    // Fallback: construct a fresh return route only when the forward path is
    // unavailable/incomplete. This keeps control traffic useful after older
    // packets or legacy stored copies that lack a full path.
    int cost = 0;
    if (findTopologyRoute(originalSender, returnRoute, cost) &&
        returnRoute.size() >= 2 && returnRoute.front() == nodeId &&
        returnRoute.back() == originalSender) {
        return true;
    }

    // Last-resort direct delivery is safe only when the sender is a live RF peer.
    if (hasLiveNeighbor(originalSender)) {
        returnRoute.push_back(nodeId);
        returnRoute.push_back(originalSender);
        return true;
    }

    returnRoute.clear();
    return false;
}

void Node::setUiNetworkStatus(const String& state,
                              const String& destination,
                              const String& route,
                              const String& detail,
                              unsigned long durationMs) {
    uiNetworkState = state;
    uiNetworkDestination = destination;
    uiNetworkRoute = route;
    uiNetworkDetail = detail;
    uiNetworkStatusActive = display.isReady();
    uiNetworkStatusUntil = millis() + durationMs;

    if (uiNetworkStatusActive) {
        display.showNetworkStatus(
            uiNetworkState,
            displayNodeLabel(uiNetworkDestination),
            displayRouteLabels(uiNetworkRoute),
            uiNetworkDetail
        );
    }
}

String Node::uiQuickMessage(size_t index) const {
    switch (index) {
        case 0: return "Medical help needed";
        case 1: return "Need rescue";
        case 2: return "Fire emergency";
        case 3: return "I am injured";
        case 4: return "Need water";
        case 5: return "Need food";
        case 6: return "Trapped; need rescue";
        case 7: return "Custom via Serial";
        default: return "Medical help needed";
    }
}

size_t Node::uiQuickMessageCount() const {
    return 8;
}

void Node::renderUiList(const String& title, const std::vector<String>& items, int selected, const String& footer) {
    if (!display.isReady() || items.empty()) return;
    if (selected < 0) selected = 0;
    if (selected >= (int)items.size()) selected = (int)items.size() - 1;

    size_t start = 0;
    if (items.size() > 3 && selected >= 2) {
        start = (size_t)(selected - 2);
        const size_t maxStart = items.size() - 3;
        if (start > maxStart) start = maxStart;
    }

    String visible[3];
    for (int row = 0; row < 3; ++row) {
        size_t idx = start + (size_t)row;
        if (idx < items.size()) visible[row] = items[idx];
    }
    const uint8_t selectedRow = (uint8_t)((size_t)selected - start);
    display.showListMenu(title, visible[0], visible[1], visible[2], items.size(), selectedRow, (size_t)selected, footer);
}

void Node::recordSentHistory(const Message& message) {
    if (message.messageId.length() == 0 || message.content.length() == 0) return;

    // Replace/update an existing logical message rather than creating a duplicate.
    for (SentHistoryEntry& entry : sentHistory) {
        if (entry.messageId == message.messageId) {
            entry.destination = message.receiver.length() ? message.receiver : String("ALL NODES");
            entry.priority = normalizePriority(message.priority);
            entry.content = message.content;
            entry.status = message.status.length() ? message.status : String("QUEUED");
            entry.createdAt = message.createdAt;
            entry.broadcast = message.receiver.length() == 0 || message.messageType == "BROADCAST";
            return;
        }
    }

    SentHistoryEntry entry;
    entry.messageId = message.messageId;
    entry.destination = message.receiver.length() ? message.receiver : String("ALL NODES");
    entry.priority = normalizePriority(message.priority);
    entry.content = message.content;
    entry.status = message.status.length() ? message.status : String("QUEUED");
    entry.createdAt = message.createdAt;
    entry.broadcast = message.receiver.length() == 0 || message.messageType == "BROADCAST";

    if (sentHistory.size() >= MAX_SENT_HISTORY) sentHistory.pop_back();
    sentHistory.insert(sentHistory.begin(), entry);

}

void Node::recordRecentReceivedMessage(const String& messageId, unsigned long receivedAt) {
    if (messageId.length() == 0) return;

    // Drop entries that are already outside the rolling 30-minute window.
    // This keeps the tracker bounded while allowing the home count to remain
    // independent of the 8-entry user-facing history.
    for (size_t i = 0; i < recentReceivedMessages.size();) {
        if ((unsigned long)(receivedAt - recentReceivedMessages[i].receivedAt) > RECENT_RECEIVED_WINDOW_MS) {
            recentReceivedMessages.erase(recentReceivedMessages.begin() + (int)i);
        } else {
            ++i;
        }
    }

    for (RecentReceivedRecord& entry : recentReceivedMessages) {
        if (entry.messageId == messageId) {
            entry.receivedAt = receivedAt;
            return;
        }
    }

    if (recentReceivedMessages.size() >= MAX_RECENT_RECEIVED_TRACKED) {
        recentReceivedMessages.pop_back();
    }
    RecentReceivedRecord entry;
    entry.messageId = messageId;
    entry.receivedAt = receivedAt;
    recentReceivedMessages.insert(recentReceivedMessages.begin(), entry);
}

void Node::recordReceivedHistory(const Message& message) {
    if (message.content.length() == 0) return;

    const String historyId = message.fragmentGroupId.length()
        ? message.fragmentGroupId
        : message.messageId;
    if (historyId.length() == 0) return;

    const unsigned long receivedNow = millis();
    recordRecentReceivedMessage(historyId, receivedNow);

    for (ReceivedHistoryEntry& entry : receivedHistory) {
        if (entry.messageId == historyId) {
            const bool wasSeen = entry.seen;
            entry.sender = message.sender;
            entry.priority = normalizePriority(message.priority);
            entry.content = message.content;
            entry.createdAt = message.createdAt;
            entry.receivedAt = receivedNow;
            entry.fragmented = message.fragmented;
            entry.seen = wasSeen;
            return;
        }
    }

    ReceivedHistoryEntry entry;
    entry.messageId = historyId;
    entry.sender = message.sender;
    entry.priority = normalizePriority(message.priority);
    entry.content = message.content;
    entry.createdAt = message.createdAt;
    entry.receivedAt = receivedNow;
    entry.fragmented = message.fragmented;
    entry.seen = false;

    if (receivedHistory.size() >= MAX_RECEIVED_HISTORY) receivedHistory.pop_back();
    receivedHistory.insert(receivedHistory.begin(), entry);
}

bool Node::isActiveUnseenReceivedHistory(const ReceivedHistoryEntry& entry) const {
    if (entry.seen || !alertActive) return false;
    const String liveId = alertMessage.fragmentGroupId.length()
        ? alertMessage.fragmentGroupId
        : alertMessage.messageId;
    if (liveId.length() == 0 || entry.messageId != liveId) return false;

    // receivedHistory.createdAt intentionally remains the original transport time.
    // A currently active alert is governed by the local delivery clock instead.
    if (!alertActive) return false;
    return true;
}

void Node::markReceivedHistorySeen(const String& historyId) {
    if (historyId.length() == 0) return;
    for (ReceivedHistoryEntry& entry : receivedHistory) {
        if (entry.messageId == historyId) {
            entry.seen = true;
            return;
        }
    }
}

void Node::updateSentHistoryStatus(const Message& message, const String& status) {
    if (status.length() == 0) return;
    for (SentHistoryEntry& entry : sentHistory) {
        if (entry.messageId == message.messageId ||
            (message.fragmentGroupId.length() && entry.messageId == message.fragmentGroupId)) {
            entry.status = status;
            return;
        }
    }
}

void Node::renderUiViewMessagesMenu() {
    std::vector<String> items;
    items.push_back(String("RECEIVED ") + String((unsigned long)receivedHistory.size()) + "/" + String((unsigned long)MAX_RECEIVED_HISTORY));
    items.push_back(String("SENT     ") + String((unsigned long)sentHistory.size()) + "/" + String((unsigned long)MAX_SENT_HISTORY));

    uiViewMessagesIndex = (uiViewMessagesIndex < 0 || uiViewMessagesIndex > 1) ? 0 : uiViewMessagesIndex;
    renderUiList("MESSAGE HISTORY", items, uiViewMessagesIndex, "P/N MOVE  SEL OPEN  BACK");
}

int Node::recentReceivedCount() const {
    const unsigned long now = millis();
    int count = 0;
    for (const RecentReceivedRecord& entry : recentReceivedMessages) {
        if ((unsigned long)(now - entry.receivedAt) <= RECENT_RECEIVED_WINDOW_MS) ++count;
    }
    return count;
}

std::vector<size_t> Node::recentReceivedHistoryIndices() const {
    const unsigned long now = millis();
    std::vector<size_t> indices;
    indices.reserve(receivedHistory.size());
    for (size_t i = 0; i < receivedHistory.size(); ++i) {
        if ((unsigned long)(now - receivedHistory[i].receivedAt) <= RECENT_RECEIVED_WINDOW_MS) {
            indices.push_back(i);
        }
    }
    return indices;
}

void Node::renderUiRecentReceivedList() {
    const std::vector<size_t> indices = recentReceivedHistoryIndices();
    if (indices.empty()) {
        setUiNotice("NO RECENT RX", "Nothing received", "Last 30 minutes", "BACK = HOME", 2500UL);
        return;
    }

    if (uiViewMessagesIndex < 0) uiViewMessagesIndex = 0;
    if (uiViewMessagesIndex >= (int)indices.size()) uiViewMessagesIndex = (int)indices.size() - 1;

    std::vector<String> items;
    items.reserve(indices.size());
    const unsigned long now = millis();
    for (size_t displayIndex = 0; displayIndex < indices.size(); ++displayIndex) {
        const ReceivedHistoryEntry& entry = receivedHistory[indices[displayIndex]];
        const String priority = normalizePriority(entry.priority);
        const String shownPriority =
            (priority == "NORMAL") ? String("NORM") :
            (priority == "HIGH") ? String("HIGH") :
            (priority == "SOS") ? String("SOS") : String("MSG");
        const unsigned long ageSeconds = (unsigned long)((now - entry.receivedAt) / 1000UL);
        String age;
        if (ageSeconds < 60UL) age = String(ageSeconds) + "s";
        else age = String((unsigned long)(ageSeconds / 60UL)) + "m";
        const String state = (!entry.seen && isActiveUnseenReceivedHistory(entry)) ? "NEW" : (entry.seen ? "SEEN" : "RX");
        items.push_back(String("#") + String((unsigned long)(displayIndex + 1)) + " " + shownPriority + " " +
                        displayNodeLabel(entry.sender) + " " + age + " " + state);
    }

    renderUiList("RECENT RX 30M", items, uiViewMessagesIndex, "P/N MOVE  SEL OPEN  BACK");
}

void Node::renderUiReceivedHistoryList() {
    if (receivedHistory.empty()) {
        setUiNotice("NO RECEIVED", "No received history", "Older messages stay", "BACK = HISTORY", 2500UL);
        return;
    }

    if (uiSelectedHistoryMessageId.length()) {
        for (size_t i = 0; i < receivedHistory.size(); ++i) {
            if (receivedHistory[i].messageId == uiSelectedHistoryMessageId) {
                uiViewMessagesIndex = (int)i;
                break;
            }
        }
    }
    if (uiViewMessagesIndex < 0) uiViewMessagesIndex = 0;
    if (uiViewMessagesIndex >= (int)receivedHistory.size()) uiViewMessagesIndex = (int)receivedHistory.size() - 1;
    uiSelectedHistoryMessageId = receivedHistory[(size_t)uiViewMessagesIndex].messageId;

    std::vector<String> items;
    items.reserve(receivedHistory.size());
    for (size_t i = 0; i < receivedHistory.size(); ++i) {
        const ReceivedHistoryEntry& entry = receivedHistory[i];
        const String priority = normalizePriority(entry.priority);
        const String shownPriority =
            (priority == "NORMAL") ? String("NORM") :
            (priority == "HIGH") ? String("HIGH") :
            (priority == "SOS") ? String("SOS") : String("MSG");
        String state = entry.seen ? String("SEEN") : String("OLD");
        if (!entry.seen && isActiveUnseenReceivedHistory(entry)) state = String("NEW");
        items.push_back(String("#") + String((unsigned long)(i + 1)) + " " + shownPriority + " " + state);
    }

    const String title = String("RECEIVED ") + String((unsigned long)receivedHistory.size()) + "/" + String((unsigned long)MAX_RECEIVED_HISTORY);
    renderUiList(title, items, uiViewMessagesIndex, "P/N MOVE  SEL OPEN  BACK");
}

void Node::renderUiSentHistoryList() {
    if (sentHistory.empty()) {
        setUiNotice("NO SENT", "No sent history", "Older messages stay", "BACK = HISTORY", 2500UL);
        return;
    }

    if (uiSelectedHistoryMessageId.length()) {
        for (size_t i = 0; i < sentHistory.size(); ++i) {
            if (sentHistory[i].messageId == uiSelectedHistoryMessageId) {
                uiViewMessagesIndex = (int)i;
                break;
            }
        }
    }
    if (uiViewMessagesIndex < 0) uiViewMessagesIndex = 0;
    if (uiViewMessagesIndex >= (int)sentHistory.size()) uiViewMessagesIndex = (int)sentHistory.size() - 1;
    uiSelectedHistoryMessageId = sentHistory[(size_t)uiViewMessagesIndex].messageId;

    std::vector<String> items;
    items.reserve(sentHistory.size());
    for (size_t i = 0; i < sentHistory.size(); ++i) {
        const SentHistoryEntry& entry = sentHistory[i];
        const String priority = normalizePriority(entry.priority);
        const String shownPriority =
            (priority == "NORMAL") ? String("NORM") :
            (priority == "HIGH") ? String("HIGH") :
            (priority == "SOS") ? String("SOS") : String("MSG");
        const String destination = entry.broadcast ? String("ALL") : displayNodeLabel(entry.destination);
        items.push_back(String("#") + String((unsigned long)(i + 1)) + " " + shownPriority + " " + destination);
    }

    const String title = String("SENT ") + String((unsigned long)sentHistory.size()) + "/" + String((unsigned long)MAX_SENT_HISTORY);
    renderUiList(title, items, uiViewMessagesIndex, "P/N MOVE  SEL OPEN  BACK");
}

void Node::openUiHistoryMessage(size_t index) {
    uiOpenedFromRecentReceived = false;
    if (index >= sentHistory.size()) return;
    uiViewingSentHistory = true;
    uiViewingReceivedHistory = false;
    uiHistoryIndex = (int)index;
    uiSelectedHistoryMessageId = sentHistory[index].messageId;
    uiMessageViewActive = true;
    uiMessagePage = 0;
    uiMessagePageCount = display.messagePageCount(sentHistory[index].content);
    if (uiMessagePageCount == 0) uiMessagePageCount = 1;
    uiMessageViewStartedAt = millis();
    uiMessageNextPageAt = uiMessageViewStartedAt + messagePageIntervalMs();
    uiMode = UI_MESSAGE_VIEW;
    renderUiMessagePage();
}

void Node::openUiReceivedHistoryMessage(size_t index) {
    uiOpenedFromRecentReceived = false;
    if (index >= receivedHistory.size()) return;
    uiViewingSentHistory = false;
    uiViewingReceivedHistory = true;
    uiHistoryIndex = (int)index;
    uiSelectedHistoryMessageId = receivedHistory[index].messageId;
    uiMessageViewActive = true;
    uiMessagePage = 0;
    uiMessagePageCount = display.messagePageCount(receivedHistory[index].content);
    if (uiMessagePageCount == 0) uiMessagePageCount = 1;
    uiMessageViewStartedAt = millis();
    uiMessageNextPageAt = uiMessageViewStartedAt + messagePageIntervalMs();
    uiMode = UI_MESSAGE_VIEW;
    renderUiMessagePage();
}

void Node::openUiRecentReceivedMessage(size_t recentIndex) {
    const std::vector<size_t> indices = recentReceivedHistoryIndices();
    if (recentIndex >= indices.size()) return;
    const size_t historyIndex = indices[recentIndex];
    uiViewingSentHistory = false;
    uiViewingReceivedHistory = true;
    uiOpenedFromRecentReceived = true;
    uiHistoryIndex = (int)historyIndex;
    uiSelectedHistoryMessageId = receivedHistory[historyIndex].messageId;
    uiMessageViewActive = true;
    uiMessagePage = 0;
    uiMessagePageCount = display.messagePageCount(receivedHistory[historyIndex].content);
    if (uiMessagePageCount == 0) uiMessagePageCount = 1;
    uiMessageViewStartedAt = millis();
    uiMessageNextPageAt = uiMessageViewStartedAt + messagePageIntervalMs();
    uiMode = UI_MESSAGE_VIEW;
    renderUiMessagePage();
}

void Node::renderUiMainMenu() {
    String viewLabel = "View Messages";
    if (alertActive) viewLabel = "View Messages *NEW*";
    std::vector<String> items = {"Send Message", viewLabel, "Broadcast", "Network", "Settings"};
    renderUiList("MAIN MENU", items, uiMenuIndex, "P/N MOVE  SEL OPEN  BACK");
}

void Node::renderUiNetworkScreen() {
    const unsigned long now = millis();
    size_t direct = 0;
    for (const NeighborInfo& neighbor : neighbors) {
        if (neighbor.online && now - neighbor.lastSeen <= NEIGHBOR_TIMEOUT) ++direct;
    }
    rebuildUiDestinations();
    size_t known = (size_t)knownNodeCountForUi();

    std::vector<String> items;
    items.push_back("Overview");
    items.push_back("Direct   (" + String((unsigned long)direct) + ")");
    items.push_back("Known    (" + String((unsigned long)known) + ")");
    items.push_back("Stored   (" + String((unsigned long)storedMessages.size()) + ")");
    items.push_back("Frag TX/RX (" + String((unsigned long)fragmentSessions.size()) + "/" +
                     String((unsigned long)reassemblyBuffers.size()) + ")");
    items.push_back("Routes   (" + String((unsigned long)routes.size()) + ")");

    const int maxIndex = (int)items.size() - 1;
    if (uiNetworkMenuIndex < 0) uiNetworkMenuIndex = 0;
    if (uiNetworkMenuIndex > maxIndex) uiNetworkMenuIndex = maxIndex;
    renderUiList("NETWORK MONITOR", items, uiNetworkMenuIndex, "P/N MOVE  SEL OPEN  BACK");
}

void Node::renderUiNetworkOverview() {
    const unsigned long now = millis();
    size_t direct = 0;
    for (const NeighborInfo& neighbor : neighbors) {
        if (neighbor.online && now - neighbor.lastSeen <= NEIGHBOR_TIMEOUT) ++direct;
    }

    rebuildUiDestinations();
    size_t known = (size_t)knownNodeCountForUi();

    size_t custody = 0;
    for (const Message& message : storedMessages) {
        if (message.status == "STORED_CUSTODY" || message.messageType == "CUSTODY") ++custody;
    }

    display.showSimpleScreen(
        "NETWORK OVERVIEW",
        "DIR " + String((unsigned long)direct) + "  KNOWN " + String((unsigned long)known),
        "STORE " + String((unsigned long)storedMessages.size()) +
            " CUST " + String((unsigned long)custody),
        "FRAG " + String((unsigned long)fragmentSessions.size()) + "/" +
            String((unsigned long)reassemblyBuffers.size()) +
            " ROUTE " + String((unsigned long)routes.size()),
        "BACK = NETWORK"
    );
}

void Node::renderUiDirectNodesList() {
    std::vector<String> items;
    const unsigned long now = millis();
    for (const NeighborInfo& neighbor : neighbors) {
        if (!neighbor.online || now - neighbor.lastSeen > NEIGHBOR_TIMEOUT) continue;
        String item = displayNodeLabel(neighbor.nodeId);
        item += " " + String(neighbor.lastRssi) + "dBm";
        items.push_back(item);
    }
    if (items.empty()) items.push_back("No direct nodes");
    renderUiList("DIRECT NODES", items, uiNetworkListIndex, "P/N MOVE  SEL INFO  BACK");
}

void Node::renderUiKnownNodesList() {
    const std::vector<String> knownIds = knownNodeIdsForUi();
    std::vector<String> items;
    items.reserve(knownIds.size());

    for (const String& id : knownIds) {
        String item = displayNodeLabel(id);
        if (hasLiveNeighbor(id)) {
            item += "  DIRECT";
        } else {
            const unsigned long remainingSeconds = offlineNeighborRemainingSeconds(id);
            if (remainingSeconds > 0) {
                item += " OFF " + formatKnownNodeCountdown(remainingSeconds);
            } else {
                // A non-direct multi-hop destination is known through fresh
                // topology but does not have a direct-neighbor expiry timer.
                item += "  KNOWN";
            }
        }
        items.push_back(item);
    }

    if (items.empty()) items.push_back("No known nodes");
    if (uiNetworkListIndex < 0) uiNetworkListIndex = 0;
    if (!items.empty() && uiNetworkListIndex >= (int)items.size()) {
        uiNetworkListIndex = (int)items.size() - 1;
    }
    renderUiList("KNOWN NODES", items, uiNetworkListIndex, "P/N MOVE  SEL INFO  BACK");
}

void Node::renderUiStoredMessagesList() {
    std::vector<String> items;
    items.reserve(storedMessages.size());

    const unsigned long now = millis();
    for (size_t i = 0; i < storedMessages.size(); ++i) {
        const Message& message = storedMessages[i];
        const String priority = normalizePriority(message.priority);
        const String shownPriority =
            priority == "NORMAL" ? "NORM" :
            priority == "HIGH" ? "HIGH" :
            priority == "SOS" ? "SOS" : "MSG";
        const String state =
            (message.status == "STORED_CUSTODY" || message.messageType == "CUSTODY") ? "HELD" :
            (message.status == "WAITING_FRAG_DONE") ? "DONE?" :
            (message.status == "FRAG_WAIT_ROUTE") ? "FROUTE" : "STORE";

        unsigned long remainingSeconds = 0;
        bool lifetimeKnown = false;
        if (message.createdAt != 0) {
            lifetimeKnown = true;
            const unsigned long timeout = messageTimeout(message);
            const unsigned long elapsed = now - message.createdAt;
            const unsigned long remaining = elapsed >= timeout ? 0UL : (timeout - elapsed);
            remainingSeconds = (remaining + 999UL) / 1000UL;
        }

        String item = String("#") + String((unsigned long)(i + 1)) + " " + shownPriority + " " +
                      displayNodeLabel(message.receiver);
        if (!lifetimeKnown) item += " --";
        else if (remainingSeconds == 0) item += " EXP";
        else if (remainingSeconds < 60) item += " " + String((unsigned long)remainingSeconds) + "s";
        else item += " " + String((unsigned long)(remainingSeconds / 60UL)) + "m";

        // Keep the state visible for custody/fragment holds where there is enough
        // room after a compact destination label.
        if (state == "HELD") item = String("#") + String((unsigned long)(i + 1)) + " HELD " + displayNodeLabel(message.receiver);
        items.push_back(item);
    }

    if (items.empty()) items.push_back("No stored messages");
    renderUiList("STORED MESSAGES", items, uiNetworkListIndex, "P/N MOVE  SEL INFO  BACK");
}

void Node::renderUiFragmentList() {
    std::vector<String> items;
    items.reserve(fragmentSessions.size() + reassemblyBuffers.size());

    for (size_t i = 0; i < fragmentSessions.size(); ++i) {
        const FragmentSendSession& session = fragmentSessions[i];
        const uint16_t progress =
            session.waitingForCompletion ? session.fragmentCount :
            session.waitingForFragmentAck ? (uint16_t)(session.activeFragmentIndex + 1) :
            session.nextIndex;
        String state = session.waitingForCompletion ? "DONE" :
                       session.waitingForStoredFragment ? "CUST" :
                       session.waitingForFragmentAck ? "ACK" : "NEXT";
        String item = String("TX ") + displayNodeLabel(session.receiver) + " " +
                      String((unsigned long)progress) + "/" + String((unsigned long)session.fragmentCount) +
                      " " + state;
        items.push_back(item);
    }

    for (size_t i = 0; i < reassemblyBuffers.size(); ++i) {
        const ReassemblyBuffer& buffer = reassemblyBuffers[i];
        const String state = buffer.complete ? "DONE" :
                             buffer.completionPending ? "CONF" : "RX";
        String item = String("RX ") + displayNodeLabel(buffer.sender) + " " +
                      String((unsigned long)buffer.receivedCount) + "/" +
                      String((unsigned long)buffer.fragmentCount) + " " + state;
        items.push_back(item);
    }

    if (items.empty()) items.push_back("No active fragments");
    renderUiList("FRAGMENT ACTIVITY", items, uiNetworkListIndex, "P/N MOVE  SEL INFO  BACK");
}

void Node::renderUiRoutesList() {
    std::vector<String> items;
    items.reserve(routes.size());

    for (size_t i = 0; i < routes.size(); ++i) {
        const RouteEntry& route = routes[i];
        const size_t hops = route.route.size() > 0 ? route.route.size() - 1 : 0;
        String item = String("#") + String((unsigned long)(i + 1)) + " " +
                      displayNodeLabel(route.destination) + " " +
                      String((unsigned long)hops) + "H M" + String(route.metric);
        items.push_back(item);
    }

    if (items.empty()) items.push_back("No cached routes");
    renderUiList("ROUTE CACHE", items, uiNetworkListIndex, "P/N MOVE  SEL INFO  BACK");
}

int Node::networkUiItemCount(UiMode mode) const {
    if (mode == UI_DIRECT_NODES_LIST) {
        const unsigned long now = millis();
        int count = 0;
        for (const NeighborInfo& neighbor : neighbors) {
            if (neighbor.online && now - neighbor.lastSeen <= NEIGHBOR_TIMEOUT) ++count;
        }
        return count;
    }

    if (mode == UI_KNOWN_NODES_LIST) {
        return (int)knownNodeIdsForUi().size();
    }

    if (mode == UI_STORED_MESSAGES_LIST) return (int)storedMessages.size();
    if (mode == UI_FRAGMENT_LIST) return (int)(fragmentSessions.size() + reassemblyBuffers.size());
    if (mode == UI_ROUTES_LIST) return (int)routes.size();
    return 0;
}

void Node::showUiNetworkItemDetails() {
    if (uiMode == UI_DIRECT_NODES_LIST) {
        const unsigned long now = millis();
        int index = 0;
        for (const NeighborInfo& neighbor : neighbors) {
            if (!neighbor.online || now - neighbor.lastSeen > NEIGHBOR_TIMEOUT) continue;
            if (index == uiNetworkListIndex) {
                const unsigned long age = now - neighbor.lastSeen;
                setUiNotice(
                    "DIRECT LINK",
                    displayNodeLabel(neighbor.nodeId),
                    "ID " + shortId(neighbor.nodeId),
                    "RSSI " + String(neighbor.lastRssi) + " SNR " + String(neighbor.lastSnr, 1) + " " + String((unsigned long)(age / 1000UL)) + "s",
                    5000UL
                );
                return;
            }
            ++index;
        }
        return;
    }

    if (uiMode == UI_KNOWN_NODES_LIST) {
        const std::vector<String> knownIds = knownNodeIdsForUi();
        if (uiNetworkListIndex < 0 || uiNetworkListIndex >= (int)knownIds.size()) return;

        const String id = knownIds[(size_t)uiNetworkListIndex];
        const bool direct = hasLiveNeighbor(id);
        const unsigned long remainingSeconds = offlineNeighborRemainingSeconds(id);

        if (!direct && remainingSeconds > 0) {
            setUiNotice(
                "OFFLINE NODE",
                displayNodeLabel(id),
                "ID " + shortId(id),
                "EXPIRES IN " + formatKnownNodeCountdown(remainingSeconds),
                5500UL
            );
            return;
        }

        String path = direct ? "DIRECT" : "NO LIVE DIRECT";
        for (const RouteEntry& route : routes) {
            if (route.destination == id && !route.route.empty()) {
                String compactPath;
                for (size_t i = 0; i < route.route.size(); ++i) {
                    if (i) compactPath += ">";
                    compactPath += displayNodeLabel(route.route[i]);
                }
                path = compactPath;
                break;
            }
        }
        setUiNotice(
            direct ? "KNOWN + DIRECT" : "KNOWN NODE",
            displayNodeLabel(id),
            "ID " + shortId(id),
            path,
            5500UL
        );
        return;
    }

    if (uiMode == UI_STORED_MESSAGES_LIST) {
        if (uiNetworkListIndex < 0 || uiNetworkListIndex >= (int)storedMessages.size()) return;
        const Message& message = storedMessages[(size_t)uiNetworkListIndex];
        const String priority = normalizePriority(message.priority);
        const String state =
            (message.status == "STORED_CUSTODY" || message.messageType == "CUSTODY") ? "CUSTODY" :
            message.status.length() ? message.status : "STORED";
        const unsigned long now = millis();
        const unsigned long timeout = messageTimeout(message);
        const unsigned long elapsed = message.createdAt == 0 ? 0UL : now - message.createdAt;
        const unsigned long remaining = message.createdAt == 0
            ? 0UL
            : (elapsed >= timeout ? 0UL : (timeout - elapsed + 999UL) / 1000UL);
        const String remainingLabel = message.createdAt == 0 ? String("--") : String((unsigned long)remaining) + "s";
        String preview = message.content;
        preview.replace("\n", " ");
        preview.replace("\r", " ");
        if (preview.length() > 16) preview = preview.substring(0, 16) + "...";

        setUiNotice(
            String("STORE ") + String((unsigned long)(uiNetworkListIndex + 1)) + "/" +
                String((unsigned long)storedMessages.size()),
            "TO " + displayNodeLabel(message.receiver),
            priority + " " + state + " " + remainingLabel,
            "MSG " + preview,
            6500UL
        );
        return;
    }

    if (uiMode == UI_FRAGMENT_LIST) {
        const int txCount = (int)fragmentSessions.size();
        if (uiNetworkListIndex < 0 || uiNetworkListIndex >= txCount + (int)reassemblyBuffers.size()) return;

        if (uiNetworkListIndex < txCount) {
            const FragmentSendSession& session = fragmentSessions[(size_t)uiNetworkListIndex];
            const uint16_t progress =
                session.waitingForCompletion ? session.fragmentCount :
                session.waitingForFragmentAck ? (uint16_t)(session.activeFragmentIndex + 1) : session.nextIndex;
            const String state = session.waitingForCompletion ? "WAIT DONE" :
                                 session.waitingForStoredFragment ? "HELD" :
                                 session.waitingForFragmentAck ? "WAIT ACK" : "READY";
            String preview = "";
            if (!session.contents.empty()) {
                const size_t previewIndex = session.activeFragmentIndex < session.contents.size()
                    ? session.activeFragmentIndex : 0;
                preview = session.contents[previewIndex];
                preview.replace("\n", " ");
                preview.replace("\r", " ");
                if (preview.length() > 16) preview = preview.substring(0, 16) + "...";
            }
            setUiNotice(
                "FRAG TX",
                "TO " + displayNodeLabel(session.receiver),
                String("P ") + String((unsigned long)progress) + "/" + String((unsigned long)session.fragmentCount) + " " + state,
                preview.length() ? "MSG " + preview : "GROUP " + shortId(session.groupId),
                6500UL
            );
            return;
        }

        const size_t rxIndex = (size_t)(uiNetworkListIndex - txCount);
        if (rxIndex >= reassemblyBuffers.size()) return;
        const ReassemblyBuffer& buffer = reassemblyBuffers[rxIndex];
        const String state = buffer.complete ? "COMPLETE" :
                             buffer.completionPending ? "WAIT CONF" : "RECEIVING";
        setUiNotice(
            "FRAG RX",
            "FROM " + displayNodeLabel(buffer.sender),
            "TO " + displayNodeLabel(buffer.receiver),
            "P " + String((unsigned long)buffer.receivedCount) + "/" +
                String((unsigned long)buffer.fragmentCount) + " " + state,
            6500UL
        );
        return;
    }

    if (uiMode == UI_ROUTES_LIST) {
        if (uiNetworkListIndex < 0 || uiNetworkListIndex >= (int)routes.size()) return;
        const RouteEntry& route = routes[(size_t)uiNetworkListIndex];
        String path;
        for (size_t i = 0; i < route.route.size(); ++i) {
            if (i) path += ">";
            path += displayNodeLabel(route.route[i]);
        }
        const size_t hops = route.route.size() > 0 ? route.route.size() - 1 : 0;
        setUiNotice(
            String("ROUTE ") + String((unsigned long)(uiNetworkListIndex + 1)) + "/" +
                String((unsigned long)routes.size()),
            "TO " + displayNodeLabel(route.destination),
            "H" + String((unsigned long)hops) + " MET " + String(route.metric) +
                " AGE " + String((unsigned long)((millis() - route.learnedAt) / 1000UL)) + "s",
            "PATH " + path,
            6500UL
        );
        return;
    }
}

void Node::renderUiSettingsScreen() {
    const std::vector<String> items = {
        "Node Identity",
        "Alerts",
        "Display",
        "Message UI",
        "System",
        "About"
    };
    if (uiSettingsSectionIndex < 0) uiSettingsSectionIndex = 0;
    if (uiSettingsSectionIndex >= (int)items.size()) uiSettingsSectionIndex = 0;
    renderUiList("SETTINGS", items, uiSettingsSectionIndex, "P/N MOVE  SEL OPEN  BACK");
}

void Node::renderUiSettingsIdentity() {
    std::vector<String> items = {
        String("Auto Name: ") + (settingsAutoName ? "ON" : "OFF"),
        settingsAutoName ? "Current: " + autoNodeLabelForId(nodeId) : "Current: " + settingsCustomName,
        "Rename via Serial",
        "Technical ID: " + shortId(nodeId),
        "Reset Name"
    };
    renderUiList("NODE IDENTITY", items, uiSettingsItemIndex, "SEL TOGGLES/INFO  BACK");
}

void Node::renderUiSettingsAlerts() {
    std::vector<String> items = {
        String("Buzzer: ") + (settingsBuzzerEnabled ? "ON" : "OFF"),
        String("LED: ") + (settingsLedEnabled ? "ON" : "OFF"),
        String("Alert Repeat: ") + (settingsAlertRepeatEnabled ? "ON" : "OFF"),
        "Sound Test"
    };
    renderUiList("ALERTS", items, uiSettingsItemIndex, "SEL TOGGLE/TEST  BACK");
}

void Node::renderUiSettingsDisplay() {
    String contrast;
    switch (settingsDisplayContrast) {
        case 0x20: contrast = "20%"; break;
        case 0x60: contrast = "40%"; break;
        case 0xA0: contrast = "63%"; break;
        case 0xCF: contrast = "81%"; break;
        default: contrast = "100%"; break;
    }

    String batteryStyle;
    switch (settingsBatteryDisplayStyle) {
        case 0: batteryStyle = "PERCENT"; break;
        case 1: batteryStyle = "ICON + PERCENT"; break;
        case 2: batteryStyle = "PERCENT + ICON"; break;
        case 3: batteryStyle = "ICON ONLY"; break;
        case 4: batteryStyle = "VERTICAL + PCT"; break;
        case 5: batteryStyle = "VERTICAL ONLY"; break;
        case 6: batteryStyle = "VERTICAL + CHARGE%"; break;
        default: batteryStyle = "PERCENT + ICON"; break;
    }

    std::vector<String> items = {
        "Contrast: " + contrast,
        "Battery: " + batteryStyle
    };
    renderUiList("DISPLAY", items, uiSettingsItemIndex, "SEL CYCLE  BACK");
}

void Node::renderUiSettingsMessageUi() {
    std::vector<String> items = {
        String("Auto Page: ") + (settingsAutoPageEnabled ? "ON" : "OFF"),
        "Page Time: " + String((unsigned int)settingsPageSeconds) + "s",
        String("Show Expiry: ") + (settingsShowExpiryEnabled ? "ON" : "OFF"),
        "Send Delay: " + String((unsigned int)settingsSendDelaySeconds) + "s"
    };
    renderUiList("MESSAGES", items, uiSettingsItemIndex, "SEL CYCLE  BACK");
}

void Node::renderUiSettingsSystem() {
    std::vector<String> items = {
        "Node Number: " + String(nodeNumberForId(nodeId)),
        "Node ID: " + shortId(nodeId),
        "Firmware: 2026-09-30",
        "Runtime: " + String((unsigned long)(millis() / 1000UL)) + "s",
        "Reset Settings"
    };
    renderUiList("SYSTEM", items, uiSettingsItemIndex, "SEL OPEN/RESET  BACK");
}

void Node::renderUiSettingsAbout() {
    const unsigned long now = millis();
    size_t direct = 0;
    for (const NeighborInfo& neighbor : neighbors) {
        if (neighbor.online && now - neighbor.lastSeen <= NEIGHBOR_TIMEOUT) ++direct;
    }

    size_t custody = 0;
    for (const Message& message : storedMessages) {
        if (message.status == "STORED_CUSTODY" || message.messageType == "CUSTODY") ++custody;
    }

    display.showSimpleScreen(
        "ABOUT",
        "SENTINELNET MESH",
        "NODE: " + displayNodeLabel(nodeId),
        "DIR:" + String((unsigned long)direct) +
            " CUST:" + String((unsigned long)custody) +
            " FRAG:" + String((unsigned long)fragmentSessions.size()) + "/" +
            String((unsigned long)reassemblyBuffers.size()),
        "BACK = SETTINGS"
    );
}

int Node::settingsSectionItemCount() const { return 6; }

int Node::settingsItemCount(UiMode mode) const {
    switch (mode) {
        case UI_SETTINGS_IDENTITY: return 5;
        case UI_SETTINGS_ALERTS: return 4;
        case UI_SETTINGS_DISPLAY: return 2;
        case UI_SETTINGS_MESSAGE_UI: return 4;
        case UI_SETTINGS_SYSTEM: return 5;
        default: return 0;
    }
}

void Node::handleUiSettingsValueCycle(int direction) {
    if (uiMode == UI_SETTINGS_ALERTS) {
        if (uiSettingsItemIndex == 0) settingsBuzzerEnabled = !settingsBuzzerEnabled;
        else if (uiSettingsItemIndex == 1) settingsLedEnabled = !settingsLedEnabled;
        else if (uiSettingsItemIndex == 2) settingsAlertRepeatEnabled = !settingsAlertRepeatEnabled;
        else return;
        saveSettings();
        renderUiMode();
        return;
    }

    if (uiMode == UI_SETTINGS_DISPLAY) {
        if (uiSettingsItemIndex == 0) {
            const uint8_t values[] = {0x20, 0x60, 0xA0, 0xCF, 0xFF};
            int idx = 0;
            for (int i = 0; i < 5; ++i) if (settingsDisplayContrast == values[i]) { idx = i; break; }
            idx += direction;
            if (idx < 0) idx = 4;
            if (idx > 4) idx = 0;
            settingsDisplayContrast = values[idx];
            saveSettings();
            applySettingsToDisplay();
        } else if (uiSettingsItemIndex == 1) {
            int idx = (int)settingsBatteryDisplayStyle + direction;
            if (idx < 0) idx = 6;
            if (idx > 6) idx = 0;
            settingsBatteryDisplayStyle = (uint8_t)idx;
            saveSettings();
        }
        renderUiMode();
        return;
    }

    if (uiMode == UI_SETTINGS_MESSAGE_UI) {
        if (uiSettingsItemIndex == 0) settingsAutoPageEnabled = !settingsAutoPageEnabled;
        else if (uiSettingsItemIndex == 1) {
            const uint8_t values[] = {3,5,7,10};
            int idx = 0;
            for (int i=0;i<4;++i) if(settingsPageSeconds==values[i]) { idx=i; break; }
            idx += direction; if(idx<0) idx=3; if(idx>3) idx=0;
            settingsPageSeconds = values[idx];
            uiMessageNextPageAt = millis() + messagePageIntervalMs();
        } else if (uiSettingsItemIndex == 2) {
            settingsShowExpiryEnabled = !settingsShowExpiryEnabled;
        } else if (uiSettingsItemIndex == 3) {
            const uint8_t values[] = {0, 5, 10, 15, 30, 60};
            int idx = 0;
            for (int i = 0; i < 6; ++i) if (settingsSendDelaySeconds == values[i]) { idx = i; break; }
            idx += direction;
            if (idx < 0) idx = 5;
            if (idx > 5) idx = 0;
            settingsSendDelaySeconds = values[idx];
            if (settingsSendDelaySeconds == 0) localMessageCooldownActive = false;
        }
        saveSettings();
        renderUiMode();
        return;
    }
}

void Node::handleUiSettingsSelect() {
    if (uiMode == UI_SETTINGS_SCREEN) {
        switch (uiSettingsSectionIndex) {
            case 0: uiMode = UI_SETTINGS_IDENTITY; break;
            case 1: uiMode = UI_SETTINGS_ALERTS; break;
            case 2: uiMode = UI_SETTINGS_DISPLAY; break;
            case 3: uiMode = UI_SETTINGS_MESSAGE_UI; break;
            case 4: uiMode = UI_SETTINGS_SYSTEM; break;
            default: uiMode = UI_SETTINGS_ABOUT; break;
        }
        uiSettingsItemIndex = 0;
        renderUiMode();
        return;
    }

    if (uiMode == UI_SETTINGS_IDENTITY) {
        switch (uiSettingsItemIndex) {
            case 0:
                settingsAutoName = !settingsAutoName;
                if (settingsAutoName) {
                    settingsCustomName = "";
                    refreshAutomaticFriendlyName();
                } else if (!settingsCustomName.length()) {
                    settingsCustomName = friendlyName;
                }
                saveSettings();
                nextHelloAt = millis();
                break;
            case 1:
                setUiNotice("CURRENT NAME", settingsAutoName ? autoNodeLabelForId(nodeId) : settingsCustomName,
                            "USE NAME <text>", "or NAME AUTO", 3000UL);
                return;
            case 2:
                setUiNotice("RENAME VIA SERIAL", "NAME <friendly-name>", "NAME AUTO = automatic", "BACK = IDENTITY", 4000UL);
                return;
            case 3:
                setUiNotice("TECHNICAL ID", nodeId, "WIRE ID IS IMMUTABLE", "BACK = IDENTITY", 3500UL);
                return;
            case 4:
                settingsAutoName = true;
                settingsCustomName = "";
                saveSettings();
                refreshAutomaticFriendlyName();
                nextHelloAt = millis();
                setUiNotice("NAME RESET", autoNodeLabelForId(nodeId), "AUTO NAME ON", "BACK = IDENTITY", 2000UL);
                return;
        }
        renderUiMode();
        return;
    }

    if (uiMode == UI_SETTINGS_ALERTS) {
        if (uiSettingsItemIndex <= 2) {
            handleUiSettingsValueCycle(+1);
        } else {
            runSettingsAlertTest();
        }
        return;
    }

    if (uiMode == UI_SETTINGS_DISPLAY) {
        handleUiSettingsValueCycle(+1);
        return;
    }

    if (uiMode == UI_SETTINGS_MESSAGE_UI) {
        handleUiSettingsValueCycle(+1);
        return;
    }

    if (uiMode == UI_SETTINGS_SYSTEM) {
        switch (uiSettingsItemIndex) {
            case 0: setUiNotice("NODE NUMBER", autoNodeLabelForId(nodeId), "DERIVED FROM KNOWN ROSTER", "PERSISTENT ROSTER", 3000UL); return;
            case 1: setUiNotice("NODE ID", nodeId, "IMMUTABLE HARDWARE ID", "BACK = SYSTEM", 3000UL); return;
            case 2: setUiNotice("FIRMWARE", "2026-09-30", "SETTINGS BUILD", "BACK = SYSTEM", 2500UL); return;
            case 3: setUiNotice("RUNTIME", String((unsigned long)(millis()/1000UL)) + " seconds", "SINCE BOOT", "BACK = SYSTEM", 2500UL); return;
            case 4:
                resetSettingsToDefaults();
                setUiNotice("SETTINGS RESET", "DEFAULTS RESTORED", "AUTO NAME ENABLED", "BACK = SYSTEM", 2500UL);
                return;
        }
    }
}

void Node::showUiConfirm() {
    String preview = uiPendingContent;
    preview.replace("\n", " ");
    preview.replace("\r", " ");
    if (preview.length() > 18) preview = preview.substring(0, 18);
    display.showConfirmSend(
        uiPendingDestination == "ALL NODES" ? "ALL NODES" : displayNodeLabel(uiPendingDestination),
        uiPendingPriority,
        preview,
        (uint8_t)uiConfirmIndex
    );
}

void Node::beginUiSendFlow(bool broadcast) {
    uiPendingBroadcast = broadcast;
    uiDestinationFromMainMenu = false;
    uiPendingDestination = broadcast ? "ALL NODES" : uiCommittedDestination;
    if (!broadcast || uiPendingDestination == "ALL NODES") {
        uiPriorityIndex = 0;
    }
    uiMode = UI_PRIORITY_MENU;
    uiMenuActive = false;
    uiMessageViewActive = false;
    uiNetworkStatusActive = false;
    uiNoticeActive = false;
    // Render immediately so SELECT never appears to be ignored while the
    // periodic 1-second UI refresh is waiting.
    renderUiMode();
}

void Node::chooseUiPriority() {
    static const String priorities[] = {"NORMAL", "HIGH", "SOS"};
    uiPendingPriority = priorities[(size_t)uiPriorityIndex];
    uiMode = UI_MESSAGE_MENU;
    uiMessageChoiceIndex = 0;
    renderUiMode();
}

void Node::chooseUiMessage() {
    const size_t count = uiQuickMessageCount();
    if (uiMessageChoiceIndex < 0 || uiMessageChoiceIndex >= (int)count) return;
    uiPendingContent = uiQuickMessage((size_t)uiMessageChoiceIndex);
    if (uiPendingContent == "Custom via Serial") {
        uiMode = UI_CUSTOM_MESSAGE_HELP;
        display.showSimpleScreen("CUSTOM MESSAGE",
                                 "Type in Serial:",
                                 "SEND <NODE> <text>",
                                 "or BROADCAST <text>",
                                 "BACK = CANCEL");
        return;
    }
    uiConfirmIndex = 0;
    uiMode = UI_CONFIRM_MENU;
    showUiConfirm();
}

void Node::executeUiSend() {
    Message sent;
    if (uiPendingBroadcast || uiPendingDestination == "ALL NODES") {
        sent = createAndBroadcast(uiPendingContent, uiPendingPriority, 5);
    } else {
        sent = createAndSend(uiPendingDestination, uiPendingContent, uiPendingPriority, 5);
    }

    if (sent.status == "FAILED") {
        setUiNotice("SEND FAILED", "Please check target", "or network status", "BACK = HOME", 3500UL);
    } else if (sent.status == "COOLDOWN") {
        setUiNotice("WAIT BEFORE SEND", String((unsigned int)settingsSendDelaySeconds) + "s send delay", "SOS bypasses delay", "BACK = HOME", 3000UL);
    } else {
        setUiNotice("MESSAGE QUEUED", "TO: " + (uiPendingDestination == "ALL NODES" ? String("ALL NODES") : displayNodeLabel(uiPendingDestination)), "PRIORITY: " + uiPendingPriority, "TRANSFER STARTING", 3000UL);
    }
    uiMode = UI_HOME;
    uiPendingContent = "";
    uiPendingPriority = "";
    uiPendingDestination = "";
    uiPendingBroadcast = false;
    uiDestinationFromMainMenu = false;
}

void Node::renderUiMode() {
    if (!display.isReady()) return;

    if (uiNoticeActive) {
        const unsigned long now = millis();
        if (uiNoticeUntil != 0 && (long)(now - uiNoticeUntil) >= 0) uiNoticeActive = false;
        else { renderUiNotice(); return; }
    }

    if (uiMode == UI_MAIN_MENU) { renderUiMainMenu(); return; }
    if (uiMode == UI_VIEW_MESSAGES_MENU) { renderUiViewMessagesMenu(); return; }
    if (uiMode == UI_RECEIVED_HISTORY_LIST) { renderUiReceivedHistoryList(); return; }
    if (uiMode == UI_RECENT_RECEIVED_LIST) { renderUiRecentReceivedList(); return; }
    if (uiMode == UI_SENT_HISTORY_LIST) { renderUiSentHistoryList(); return; }
    if (uiMode == UI_DESTINATION_MENU) { renderUiDestinationMenu(); return; }
    if (uiMode == UI_PRIORITY_MENU) {
        std::vector<String> items = {"NORMAL", "HIGH", "SOS"};
        renderUiList("PRIORITY", items, uiPriorityIndex, "P/N MOVE  SEL OK  BACK");
        return;
    }
    if (uiMode == UI_MESSAGE_MENU) {
        std::vector<String> items;
        for (size_t i = 0; i < uiQuickMessageCount(); ++i) items.push_back(uiQuickMessage(i));
        renderUiList("QUICK MESSAGE", items, uiMessageChoiceIndex, "P/N MOVE  SEL OK  BACK");
        return;
    }
    if (uiMode == UI_CONFIRM_MENU) { showUiConfirm(); return; }
    if (uiMode == UI_MESSAGE_VIEW) {
        if (uiViewingSentHistory || uiViewingReceivedHistory) {
            uiMessageViewActive = true;
            renderUiMessagePage();
            return;
        }
        // The live viewer follows the receiver-local alert lifetime. The original
        // message timestamp remains transport metadata and must not shorten the
        // freshly received message view.
        const bool expired = !alertActive;
        if (expired || alertMessage.messageId.length() == 0) {
            uiMessageViewActive = false;
            uiMode = UI_HOME;
            renderUiMode();
            return;
        }
        uiMessageViewActive = true;
        renderUiMessagePage();
        return;
    }
    if (uiMode == UI_MESSAGE_ACTIONS) {
        if (uiViewingSentHistory || uiViewingReceivedHistory) {
            std::vector<String> items;
            bool canMarkSeen = false;
            if (uiViewingReceivedHistory && uiHistoryIndex >= 0 &&
                uiHistoryIndex < (int)receivedHistory.size()) {
                canMarkSeen = isActiveUnseenReceivedHistory(receivedHistory[(size_t)uiHistoryIndex]);
            }
            if (uiViewingReceivedHistory && canMarkSeen) {
                items = {"Mark Seen", "View Again", "Close"};
            } else {
                items = {"View Again", "Close"};
            }
            if (uiActionIndex < 0 || uiActionIndex >= (int)items.size()) uiActionIndex = 0;
            renderUiList(uiViewingReceivedHistory ? "RECEIVED MSG" : "SENT MESSAGE", items, uiActionIndex, "P/N MOVE  SEL OK  BACK");
        } else {
            std::vector<String> items = {"Mark Seen", "View Again", "Change Target", "Close"};
            if (uiActionIndex > 3) uiActionIndex = 0;
            renderUiList("MESSAGE ACTIONS", items, uiActionIndex, "P/N MOVE  SEL OK  BACK");
        }
        return;
    }
    if (uiMode == UI_NETWORK_SCREEN) { renderUiNetworkScreen(); return; }
    if (uiMode == UI_NETWORK_OVERVIEW) { renderUiNetworkOverview(); return; }
    if (uiMode == UI_DIRECT_NODES_LIST) { renderUiDirectNodesList(); return; }
    if (uiMode == UI_KNOWN_NODES_LIST) { renderUiKnownNodesList(); return; }
    if (uiMode == UI_STORED_MESSAGES_LIST) { renderUiStoredMessagesList(); return; }
    if (uiMode == UI_FRAGMENT_LIST) { renderUiFragmentList(); return; }
    if (uiMode == UI_ROUTES_LIST) { renderUiRoutesList(); return; }
    if (uiMode == UI_SETTINGS_SCREEN) { renderUiSettingsScreen(); return; }
    if (uiMode == UI_SETTINGS_IDENTITY) { renderUiSettingsIdentity(); return; }
    if (uiMode == UI_SETTINGS_ALERTS) { renderUiSettingsAlerts(); return; }
    if (uiMode == UI_SETTINGS_DISPLAY) { renderUiSettingsDisplay(); return; }
    if (uiMode == UI_SETTINGS_MESSAGE_UI) { renderUiSettingsMessageUi(); return; }
    if (uiMode == UI_SETTINGS_SYSTEM) { renderUiSettingsSystem(); return; }
    if (uiMode == UI_SETTINGS_ABOUT) { renderUiSettingsAbout(); return; }
    if (uiMode == UI_CUSTOM_MESSAGE_HELP) {
        display.showSimpleScreen("CUSTOM MESSAGE", "Type in Serial:", "SEND <NODE> <text>", "or BROADCAST <text>", "BACK = CANCEL");
        return;
    }

    // Home / idle mode.
    size_t liveNeighbors = 0;
    const unsigned long now = millis();
    for (const NeighborInfo& neighbor : neighbors) {
        if (neighbor.online && now - neighbor.lastSeen <= NEIGHBOR_TIMEOUT) ++liveNeighbors;
    }
    rebuildUiDestinations();
    size_t knownDestinations = (size_t)knownNodeCountForUi();
    if (renderUiNetworkStatus()) return;
    if (renderUiExpiryCountdown()) return;
    display.showIdle(displayNodeLabel(nodeId), liveNeighbors, storedMessages.size(), fragmentSessions.size(), isOnline,
                     knownDestinations, recentReceivedCount(),
                     uiCommittedDestination.length() ? displayNodeLabel(uiCommittedDestination) : "",
                     batteryReadingValid ? batteryPercent : 255,
                     settingsBatteryDisplayStyle);
}

void Node::uiPreviousDestination() {
    uiNoticeActive = false;

    if (uiMode == UI_MESSAGE_VIEW) {
        if (uiMessagePageCount > 0) {
            uiMessagePage = (uiMessagePage == 0) ? uiMessagePageCount - 1 : uiMessagePage - 1;
        }
        uiMessageViewStartedAt = millis();
        uiMessageNextPageAt = uiMessageViewStartedAt + messagePageIntervalMs();
        renderUiMessagePage();
        return;
    }

    if (uiMode == UI_MAIN_MENU) {
        --uiMenuIndex;
        if (uiMenuIndex < 0) uiMenuIndex = 4;
        renderUiMode();
        return;
    }

    if (uiMode == UI_VIEW_MESSAGES_MENU) {
        uiViewMessagesIndex = (uiViewMessagesIndex == 0) ? 1 : 0;
        renderUiMode();
        return;
    }

    if (uiMode == UI_RECEIVED_HISTORY_LIST) {
        const int count = (int)receivedHistory.size();
        if (count > 0) {
            --uiViewMessagesIndex;
            if (uiViewMessagesIndex < 0) uiViewMessagesIndex = count - 1;
            uiSelectedHistoryMessageId = "";
        }
        renderUiMode();
        return;
    }

    if (uiMode == UI_RECENT_RECEIVED_LIST) {
        const int count = (int)recentReceivedHistoryIndices().size();
        if (count > 0) {
            --uiViewMessagesIndex;
            if (uiViewMessagesIndex < 0) uiViewMessagesIndex = count - 1;
        }
        renderUiMode();
        return;
    }

    if (uiMode == UI_SENT_HISTORY_LIST) {
        const int count = (int)sentHistory.size();
        if (count > 0) {
            --uiViewMessagesIndex;
            if (uiViewMessagesIndex < 0) uiViewMessagesIndex = count - 1;
            uiSelectedHistoryMessageId = "";
        }
        renderUiMode();
        return;
    }

    if (uiMode == UI_PRIORITY_MENU) {
        --uiPriorityIndex;
        if (uiPriorityIndex < 0) uiPriorityIndex = 2;
        renderUiMode();
        return;
    }

    if (uiMode == UI_MESSAGE_MENU) {
        const int count = (int)uiQuickMessageCount();
        if (count > 0) {
            --uiMessageChoiceIndex;
            if (uiMessageChoiceIndex < 0) uiMessageChoiceIndex = count - 1;
        }
        renderUiMode();
        return;
    }

    if (uiMode == UI_MESSAGE_ACTIONS) {
        int count = 4;
        if (uiViewingSentHistory) {
            count = 2;
        } else if (uiViewingReceivedHistory) {
            bool canMarkSeen = false;
            if (uiHistoryIndex >= 0 && uiHistoryIndex < (int)receivedHistory.size()) {
                canMarkSeen = isActiveUnseenReceivedHistory(receivedHistory[(size_t)uiHistoryIndex]);
            }
            count = canMarkSeen ? 3 : 2;
        }
        --uiActionIndex;
        if (uiActionIndex < 0) uiActionIndex = count - 1;
        renderUiMode();
        return;
    }

    if (uiMode == UI_CONFIRM_MENU) {
        uiConfirmIndex = (uiConfirmIndex == 0) ? 1 : 0;
        renderUiMode();
        return;
    }

    if (uiMode == UI_SETTINGS_SCREEN) {
        --uiSettingsSectionIndex;
        if (uiSettingsSectionIndex < 0) uiSettingsSectionIndex = settingsSectionItemCount() - 1;
        renderUiMode();
        return;
    }
    if (uiMode == UI_SETTINGS_IDENTITY || uiMode == UI_SETTINGS_ALERTS ||
        uiMode == UI_SETTINGS_DISPLAY || uiMode == UI_SETTINGS_MESSAGE_UI ||
        uiMode == UI_SETTINGS_SYSTEM) {
        --uiSettingsItemIndex;
        const int count = settingsItemCount(uiMode);
        if (uiSettingsItemIndex < 0) uiSettingsItemIndex = count - 1;
        renderUiMode();
        return;
    }
    if (uiMode == UI_SETTINGS_ABOUT) { renderUiMode(); return; }
    if (uiMode == UI_CUSTOM_MESSAGE_HELP) { uiMode = UI_MESSAGE_MENU; renderUiMode(); return; }

    if (uiMode == UI_NETWORK_SCREEN) {
        const int menuCount = 6;
        --uiNetworkMenuIndex;
        if (uiNetworkMenuIndex < 0) uiNetworkMenuIndex = menuCount - 1;
        renderUiMode();
        return;
    }

    if (uiMode == UI_NETWORK_OVERVIEW) {
        renderUiMode();
        return;
    }

    if (uiMode == UI_DIRECT_NODES_LIST ||
        uiMode == UI_KNOWN_NODES_LIST ||
        uiMode == UI_STORED_MESSAGES_LIST ||
        uiMode == UI_FRAGMENT_LIST ||
        uiMode == UI_ROUTES_LIST) {
        const int count = networkUiItemCount(uiMode);
        if (count > 0) {
            --uiNetworkListIndex;
            if (uiNetworkListIndex < 0) uiNetworkListIndex = count - 1;
        }
        renderUiMode();
        return;
    }

    // Opening the destination selector from Home or another non-list screen.
    uiMode = UI_DESTINATION_MENU;
    uiMenuActive = true;
    rebuildUiDestinations();
    if (uiDestinations.empty()) {
        renderUiMode();
        return;
    }
    --uiHighlightIndex;
    if (uiHighlightIndex < 0) uiHighlightIndex = (int)uiDestinations.size() - 1;
    renderUiDestinationMenu();
}

void Node::uiNextDestination() {
    uiNoticeActive = false;

    if (uiMode == UI_MESSAGE_VIEW) {
        if (uiMessagePageCount > 0) uiMessagePage = (uiMessagePage + 1) % uiMessagePageCount;
        uiMessageViewStartedAt = millis();
        uiMessageNextPageAt = uiMessageViewStartedAt + messagePageIntervalMs();
        renderUiMessagePage();
        return;
    }

    if (uiMode == UI_MAIN_MENU) {
        ++uiMenuIndex;
        if (uiMenuIndex > 4) uiMenuIndex = 0;
        renderUiMode();
        return;
    }

    if (uiMode == UI_VIEW_MESSAGES_MENU) {
        uiViewMessagesIndex = (uiViewMessagesIndex == 0) ? 1 : 0;
        renderUiMode();
        return;
    }

    if (uiMode == UI_RECEIVED_HISTORY_LIST) {
        const int count = (int)receivedHistory.size();
        if (count > 0) {
            ++uiViewMessagesIndex;
            if (uiViewMessagesIndex >= count) uiViewMessagesIndex = 0;
            uiSelectedHistoryMessageId = "";
        }
        renderUiMode();
        return;
    }

    if (uiMode == UI_RECENT_RECEIVED_LIST) {
        const int count = (int)recentReceivedHistoryIndices().size();
        if (count > 0) {
            ++uiViewMessagesIndex;
            if (uiViewMessagesIndex >= count) uiViewMessagesIndex = 0;
        }
        renderUiMode();
        return;
    }

    if (uiMode == UI_SENT_HISTORY_LIST) {
        const int count = (int)sentHistory.size();
        if (count > 0) {
            ++uiViewMessagesIndex;
            if (uiViewMessagesIndex >= count) uiViewMessagesIndex = 0;
            uiSelectedHistoryMessageId = "";
        }
        renderUiMode();
        return;
    }

    if (uiMode == UI_PRIORITY_MENU) {
        ++uiPriorityIndex;
        if (uiPriorityIndex > 2) uiPriorityIndex = 0;
        renderUiMode();
        return;
    }

    if (uiMode == UI_MESSAGE_MENU) {
        const int count = (int)uiQuickMessageCount();
        if (count > 0) {
            ++uiMessageChoiceIndex;
            if (uiMessageChoiceIndex >= count) uiMessageChoiceIndex = 0;
        }
        renderUiMode();
        return;
    }

    if (uiMode == UI_MESSAGE_ACTIONS) {
        int count = 4;
        if (uiViewingSentHistory) {
            count = 2;
        } else if (uiViewingReceivedHistory) {
            bool canMarkSeen = false;
            if (uiHistoryIndex >= 0 && uiHistoryIndex < (int)receivedHistory.size()) {
                canMarkSeen = isActiveUnseenReceivedHistory(receivedHistory[(size_t)uiHistoryIndex]);
            }
            count = canMarkSeen ? 3 : 2;
        }
        ++uiActionIndex;
        if (uiActionIndex >= count) uiActionIndex = 0;
        renderUiMode();
        return;
    }

    if (uiMode == UI_CONFIRM_MENU) {
        uiConfirmIndex = (uiConfirmIndex == 0) ? 1 : 0;
        renderUiMode();
        return;
    }

    if (uiMode == UI_SETTINGS_SCREEN) {
        ++uiSettingsSectionIndex;
        if (uiSettingsSectionIndex >= settingsSectionItemCount()) uiSettingsSectionIndex = 0;
        renderUiMode();
        return;
    }
    if (uiMode == UI_SETTINGS_IDENTITY || uiMode == UI_SETTINGS_ALERTS ||
        uiMode == UI_SETTINGS_DISPLAY || uiMode == UI_SETTINGS_MESSAGE_UI ||
        uiMode == UI_SETTINGS_SYSTEM) {
        ++uiSettingsItemIndex;
        const int count = settingsItemCount(uiMode);
        if (uiSettingsItemIndex >= count) uiSettingsItemIndex = 0;
        renderUiMode();
        return;
    }
    if (uiMode == UI_SETTINGS_ABOUT) { renderUiMode(); return; }
    if (uiMode == UI_CUSTOM_MESSAGE_HELP) { uiMode = UI_MESSAGE_MENU; renderUiMode(); return; }

    if (uiMode == UI_NETWORK_SCREEN) {
        const int menuCount = 6;
        ++uiNetworkMenuIndex;
        if (uiNetworkMenuIndex >= menuCount) uiNetworkMenuIndex = 0;
        renderUiMode();
        return;
    }

    if (uiMode == UI_NETWORK_OVERVIEW) {
        renderUiMode();
        return;
    }

    if (uiMode == UI_DIRECT_NODES_LIST ||
        uiMode == UI_KNOWN_NODES_LIST ||
        uiMode == UI_STORED_MESSAGES_LIST ||
        uiMode == UI_FRAGMENT_LIST ||
        uiMode == UI_ROUTES_LIST) {
        const int count = networkUiItemCount(uiMode);
        if (count > 0) {
            ++uiNetworkListIndex;
            if (uiNetworkListIndex >= (int)count) uiNetworkListIndex = 0;
        }
        renderUiMode();
        return;
    }

    // Opening the destination selector from Home or another non-list screen.
    uiMode = UI_DESTINATION_MENU;
    uiMenuActive = true;
    rebuildUiDestinations();
    if (uiDestinations.empty()) {
        renderUiMode();
        return;
    }
    ++uiHighlightIndex;
    if (uiHighlightIndex >= (int)uiDestinations.size()) uiHighlightIndex = 0;
    renderUiDestinationMenu();
}

void Node::uiSelectDestination() {
    uiNoticeActive = false;

    if (uiMode == UI_HOME) {
        uiMode = UI_MAIN_MENU;
        uiMenuIndex = 0;
        renderUiMode();
        return;
    }

    if (uiMode == UI_MAIN_MENU) {
        switch (uiMenuIndex) {
            case 0: // Send Message
                uiPendingBroadcast = false;
                uiReturnToMessageAfterTarget = false;
                uiDestinationFromMainMenu = true;
                uiPendingDestination = "";
                uiMode = UI_DESTINATION_MENU;
                uiMenuActive = true;
                rebuildUiDestinations();
                renderUiMode();
                return;
            case 1: // View Messages
                uiViewMessagesIndex = 0;
                uiViewingSentHistory = false;
                uiViewingReceivedHistory = false;
                uiOpenedFromRecentReceived = false;
                uiHistoryIndex = -1;
                uiSelectedHistoryMessageId = "";
                uiMode = UI_VIEW_MESSAGES_MENU;
                if (receivedHistory.empty() && sentHistory.empty()) {
                    setUiNotice("NO MESSAGES", "No sent history", "No received message", "BACK = HOME", 2500UL);
                    return;
                }
                renderUiMode();
                return;
            case 2: // Broadcast
                beginUiSendFlow(true);
                return;
            case 3: // Network
                uiNetworkMenuIndex = 0;
                uiNetworkListIndex = 0;
                uiMode = UI_NETWORK_SCREEN;
                renderUiMode();
                return;
            case 4: // Settings
            default:
                uiMode = UI_SETTINGS_SCREEN;
                renderUiMode();
                return;
        }
    }

    if (uiMode == UI_VIEW_MESSAGES_MENU) {
        uiViewMessagesIndex = (uiViewMessagesIndex < 0 || uiViewMessagesIndex > 1) ? 0 : uiViewMessagesIndex;
        uiHistoryIndex = -1;
        uiSelectedHistoryMessageId = "";
        uiViewingSentHistory = false;
        uiViewingReceivedHistory = false;
        if (uiViewMessagesIndex == 0) {
            uiMode = UI_RECEIVED_HISTORY_LIST;
        } else {
            uiMode = UI_SENT_HISTORY_LIST;
        }
        uiViewMessagesIndex = 0;
        renderUiMode();
        return;
    }

    if (uiMode == UI_RECEIVED_HISTORY_LIST) {
        if (receivedHistory.empty()) return;
        if (uiViewMessagesIndex < 0 || uiViewMessagesIndex >= (int)receivedHistory.size()) uiViewMessagesIndex = 0;
        openUiReceivedHistoryMessage((size_t)uiViewMessagesIndex);
        return;
    }

    if (uiMode == UI_RECENT_RECEIVED_LIST) {
        const std::vector<size_t> indices = recentReceivedHistoryIndices();
        if (indices.empty()) return;
        if (uiViewMessagesIndex < 0 || uiViewMessagesIndex >= (int)indices.size()) uiViewMessagesIndex = 0;
        openUiRecentReceivedMessage((size_t)uiViewMessagesIndex);
        return;
    }

    if (uiMode == UI_SENT_HISTORY_LIST) {
        if (sentHistory.empty()) return;
        if (uiViewMessagesIndex < 0 || uiViewMessagesIndex >= (int)sentHistory.size()) uiViewMessagesIndex = 0;
        openUiHistoryMessage((size_t)uiViewMessagesIndex);
        return;
    }

    if (uiMode == UI_SETTINGS_SCREEN || uiMode == UI_SETTINGS_IDENTITY ||
        uiMode == UI_SETTINGS_ALERTS || uiMode == UI_SETTINGS_DISPLAY ||
        uiMode == UI_SETTINGS_MESSAGE_UI || uiMode == UI_SETTINGS_SYSTEM) {
        handleUiSettingsSelect();
        return;
    }
    if (uiMode == UI_SETTINGS_ABOUT) { return; }
    if (uiMode == UI_CUSTOM_MESSAGE_HELP) { return; }

    if (uiMode == UI_NETWORK_SCREEN) {
        uiNetworkListIndex = 0;
        switch (uiNetworkMenuIndex) {
            case 0: uiMode = UI_NETWORK_OVERVIEW; break;
            case 1: uiMode = UI_DIRECT_NODES_LIST; break;
            case 2: uiMode = UI_KNOWN_NODES_LIST; break;
            case 3: uiMode = UI_STORED_MESSAGES_LIST; break;
            case 4: uiMode = UI_FRAGMENT_LIST; break;
            default: uiMode = UI_ROUTES_LIST; break;
        }
        renderUiMode();
        return;
    }

    if (uiMode == UI_NETWORK_OVERVIEW) return;

    if (uiMode == UI_DIRECT_NODES_LIST ||
        uiMode == UI_KNOWN_NODES_LIST ||
        uiMode == UI_STORED_MESSAGES_LIST ||
        uiMode == UI_FRAGMENT_LIST ||
        uiMode == UI_ROUTES_LIST) {
        showUiNetworkItemDetails();
        return;
    }

    if (uiMode == UI_DESTINATION_MENU) {
        rebuildUiDestinations();
        if (uiDestinations.empty()) return;
        if (uiHighlightIndex < 0) uiHighlightIndex = 0;
        if (uiHighlightIndex >= (int)uiDestinations.size()) uiHighlightIndex = (int)uiDestinations.size() - 1;
        uiCommittedDestination = uiDestinations[(size_t)uiHighlightIndex];
        uiMenuActive = false;
        uiMode = uiReturnToMessageAfterTarget ? UI_MESSAGE_VIEW : UI_PRIORITY_MENU;
        if (uiReturnToMessageAfterTarget) {
            uiReturnToMessageAfterTarget = false;
            uiMessageViewActive = true;
            uiMessagePage = 0;
            uiMessagePageCount = display.messagePageCount(alertMessage.content);
            if (uiMessagePageCount == 0) uiMessagePageCount = 1;
            uiMessageViewStartedAt = millis();
            uiMessageNextPageAt = uiMessageViewStartedAt + messagePageIntervalMs();
        } else {
                uiPendingDestination = uiCommittedDestination;
        }
        renderUiMode();
        return;
    }

    if (uiMode == UI_PRIORITY_MENU) { chooseUiPriority(); return; }
    if (uiMode == UI_MESSAGE_MENU) { chooseUiMessage(); return; }
    if (uiMode == UI_CONFIRM_MENU) {
        if (uiConfirmIndex == 0) {
            executeUiSend();
        } else {
            uiMode = UI_HOME;
            renderUiMode();
        }
        return;
    }
    if (uiMode == UI_MESSAGE_VIEW) {
        uiMessageViewActive = false;
        uiMode = UI_MESSAGE_ACTIONS;
        uiActionIndex = 0;
        renderUiMode();
        return;
    }
    if (uiMode == UI_MESSAGE_ACTIONS) {
        if (uiViewingSentHistory || uiViewingReceivedHistory) {
            const bool wasReceivedHistory = uiViewingReceivedHistory;
            bool canMarkSeen = false;
            if (wasReceivedHistory && uiHistoryIndex >= 0 && uiHistoryIndex < (int)receivedHistory.size()) {
                canMarkSeen = isActiveUnseenReceivedHistory(receivedHistory[(size_t)uiHistoryIndex]);
            }

            if (wasReceivedHistory && canMarkSeen) {
                if (uiActionIndex == 0) {
                    acknowledgeCurrentAlert();
                    return;
                }
                // Mark Seen occupies slot 0, so View Again/Close are shifted by one.
                if (uiActionIndex == 1) {
                    uiMode = UI_MESSAGE_VIEW;
                    uiMessageViewActive = true;
                    uiMessagePage = 0;
                    uiMessagePageCount = display.messagePageCount(receivedHistory[(size_t)uiHistoryIndex].content);
                    if (uiMessagePageCount == 0) uiMessagePageCount = 1;
                    uiMessageViewStartedAt = millis();
                    uiMessageNextPageAt = uiMessageViewStartedAt + messagePageIntervalMs();
                } else {
                    uiMode = uiOpenedFromRecentReceived ? UI_RECENT_RECEIVED_LIST : UI_RECEIVED_HISTORY_LIST;
                    uiMessageViewActive = false;
                    uiViewingSentHistory = false;
                    uiViewingReceivedHistory = false;
                    uiOpenedFromRecentReceived = false;
                    uiHistoryIndex = -1;
                    uiSelectedHistoryMessageId = "";
                }
            } else {
                if (uiActionIndex == 0) {
                    uiMode = UI_MESSAGE_VIEW;
                    uiMessageViewActive = true;
                    uiMessagePage = 0;
                    if (wasReceivedHistory && uiHistoryIndex >= 0 && uiHistoryIndex < (int)receivedHistory.size()) {
                        uiMessagePageCount = display.messagePageCount(receivedHistory[(size_t)uiHistoryIndex].content);
                    } else if (!wasReceivedHistory && uiHistoryIndex >= 0 && uiHistoryIndex < (int)sentHistory.size()) {
                        uiMessagePageCount = display.messagePageCount(sentHistory[(size_t)uiHistoryIndex].content);
                    } else {
                        uiMessagePageCount = 1;
                    }
                    if (uiMessagePageCount == 0) uiMessagePageCount = 1;
                    uiMessageViewStartedAt = millis();
                    uiMessageNextPageAt = uiMessageViewStartedAt + messagePageIntervalMs();
                } else {
                    uiMode = wasReceivedHistory ? (uiOpenedFromRecentReceived ? UI_RECENT_RECEIVED_LIST : UI_RECEIVED_HISTORY_LIST) : UI_SENT_HISTORY_LIST;
                    uiMessageViewActive = false;
                    uiViewingSentHistory = false;
                    uiViewingReceivedHistory = false;
                    uiOpenedFromRecentReceived = false;
                    uiHistoryIndex = -1;
                    uiSelectedHistoryMessageId = "";
                }
            }
        } else {
            switch (uiActionIndex) {
                case 0: acknowledgeCurrentAlert(); uiMode = UI_HOME; uiMessageViewActive = false; break;
                case 1: uiMode = UI_MESSAGE_VIEW; uiMessageViewActive = true; uiMessagePage = 0; break;
                case 2: uiReturnToMessageAfterTarget = true; uiDestinationFromMainMenu = false; uiMode = UI_DESTINATION_MENU; uiMenuActive = true; uiMessageViewActive = false; rebuildUiDestinations(); break;
                default: uiMode = UI_HOME; uiMessageViewActive = false; break;
            }
        }
        renderUiMode();
        return;
    }
}

void Node::uiBack() {
    uiNoticeActive = false;
    if (uiMode == UI_HOME) return;

    if (uiMode == UI_MESSAGE_VIEW) {
        uiMessageViewActive = false;
        if (uiViewingSentHistory) uiMode = UI_SENT_HISTORY_LIST;
        else if (uiViewingReceivedHistory && uiOpenedFromRecentReceived) uiMode = UI_RECENT_RECEIVED_LIST;
        else if (uiViewingReceivedHistory) uiMode = UI_RECEIVED_HISTORY_LIST;
        else uiMode = UI_HOME;
        renderUiMode();
        return;
    }

    if (uiMode == UI_MESSAGE_ACTIONS) {
        uiMode = UI_MESSAGE_VIEW;
        uiMessageViewActive = true;
        renderUiMode();
        return;
    }

    if (uiMode == UI_RECEIVED_HISTORY_LIST || uiMode == UI_SENT_HISTORY_LIST) {
        uiViewingSentHistory = false;
        uiViewingReceivedHistory = false;
        uiOpenedFromRecentReceived = false;
        uiHistoryIndex = -1;
        uiSelectedHistoryMessageId = "";
        uiMode = UI_VIEW_MESSAGES_MENU;
        renderUiMode();
        return;
    }

    if (uiMode == UI_RECENT_RECEIVED_LIST) {
        uiViewingSentHistory = false;
        uiViewingReceivedHistory = false;
        uiOpenedFromRecentReceived = false;
        uiHistoryIndex = -1;
        uiSelectedHistoryMessageId = "";
        uiMode = UI_MAIN_MENU;
        renderUiMode();
        return;
    }

    if (uiMode == UI_VIEW_MESSAGES_MENU) {
        uiViewingSentHistory = false;
        uiViewingReceivedHistory = false;
        uiHistoryIndex = -1;
        uiSelectedHistoryMessageId = "";
        uiMode = UI_MAIN_MENU;
        renderUiMode();
        return;
    }

    if (uiMode == UI_DESTINATION_MENU) {
        uiMenuActive = false;
        if (uiReturnToMessageAfterTarget) {
            uiReturnToMessageAfterTarget = false;
            uiMode = UI_MESSAGE_VIEW;
            uiMessageViewActive = true;
        } else if (uiDestinationFromMainMenu) {
            uiDestinationFromMainMenu = false;
            uiMode = UI_MAIN_MENU;
        } else {
            uiMode = UI_HOME;
        }
        renderUiMode();
        return;
    }

    if (uiMode == UI_PRIORITY_MENU) {
        uiMode = uiPendingBroadcast ? UI_MAIN_MENU : UI_DESTINATION_MENU;
        uiMenuActive = (uiMode == UI_DESTINATION_MENU);
        if (uiMode == UI_DESTINATION_MENU) rebuildUiDestinations();
        renderUiMode();
        return;
    }

    if (uiMode == UI_MESSAGE_MENU) {
        uiMode = UI_PRIORITY_MENU;
        renderUiMode();
        return;
    }

    if (uiMode == UI_CONFIRM_MENU) {
        uiMode = UI_MESSAGE_MENU;
        renderUiMode();
        return;
    }

    if (uiMode == UI_SETTINGS_IDENTITY || uiMode == UI_SETTINGS_ALERTS ||
        uiMode == UI_SETTINGS_DISPLAY || uiMode == UI_SETTINGS_MESSAGE_UI ||
        uiMode == UI_SETTINGS_SYSTEM || uiMode == UI_SETTINGS_ABOUT) {
        uiSettingsItemIndex = 0;
        uiMode = UI_SETTINGS_SCREEN;
        renderUiMode();
        return;
    }
    if (uiMode == UI_CUSTOM_MESSAGE_HELP) {
        uiMode = UI_MESSAGE_MENU;
        renderUiMode();
        return;
    }

    if (uiMode == UI_NETWORK_OVERVIEW ||
        uiMode == UI_DIRECT_NODES_LIST ||
        uiMode == UI_KNOWN_NODES_LIST ||
        uiMode == UI_STORED_MESSAGES_LIST ||
        uiMode == UI_FRAGMENT_LIST ||
        uiMode == UI_ROUTES_LIST) {
        uiNetworkListIndex = 0;
        uiMode = UI_NETWORK_SCREEN;
        renderUiMode();
        return;
    }

    if (uiMode == UI_NETWORK_SCREEN) {
        uiNetworkMenuIndex = 0;
        uiMode = UI_MAIN_MENU;
        renderUiMode();
        return;
    }
    if (uiMode == UI_SETTINGS_SCREEN) {
        uiSettingsSectionIndex = 0;
        uiMode = UI_MAIN_MENU;
        renderUiMode();
        return;
    }

    uiMode = UI_HOME;
    renderUiMode();
}

void Node::uiTriggerEmergencySOS() {
    if (settingsBuzzerEnabled) tone(SENTINELNET_BUZZER_PIN, 2200, 350);
    if (settingsLedEnabled) digitalWrite(SENTINELNET_STATUS_LED_PIN, HIGH);
    Message sent = createAndBroadcast("SOS emergency: immediate assistance required", "SOS", 5);
    if (sent.status == "FAILED") setUiNotice("SOS FAILED", "Check radio/network", "TRY AGAIN", "BACK = HOME", 3500UL);
    else setUiNotice("!!! SOS !!!", "SOS SENT TO MESH", "PRIORITY: SOS", "EMERGENCY ALERT", 3000UL);
    digitalWrite(SENTINELNET_STATUS_LED_PIN, LOW);
    uiMode = UI_HOME;
}

void Node::uiSelectOrAcknowledge() {
    uiSelectDestination();
}

String Node::uiSelectedDestination() const {
    return uiCommittedDestination;
}

bool Node::uiSelectionActive() const {
    return uiMenuActive;
}

Message Node::createAndSend(const String& receiver,
                            const String& content,
                            const String& requestedPriority,
                            int ttl) {
    int effectiveTtl = ttl > 0 ? ttl : 5;

    Message message(nodeId, receiver, content, effectiveTtl);
    message.priority = classifyPriority(content, requestedPriority);
    message.maximumRetries = DEFAULT_MAX_RETRIES;
    message.lastHop = nodeId;

    if (message.content.length() > MAX_REASSEMBLED_CONTENT_BYTES) {
        message.status = "FAILED";
        log("logical message exceeds 4 KiB maximum; refusing fragmentation: " + shortId(message.messageId));
        setUiNetworkStatus("FAILED", receiver, "", "MESSAGE > 4 KiB", 5000UL);
        return message;
    }

    const String priority = normalizePriority(message.priority);
    const unsigned long now = millis();
    const unsigned long sendDelayMs = messageSendDelayMs();
    if (priority != "SOS" && sendDelayMs > 0 && localMessageCooldownActive &&
        (unsigned long)(now - lastLocalMessageAt) < sendDelayMs) {
        const unsigned long remaining = sendDelayMs - (unsigned long)(now - lastLocalMessageAt);
        message.status = "COOLDOWN";
        setUiNetworkStatus("COOLDOWN", receiver, "", String("WAIT ") + String((remaining + 999UL) / 1000UL) + "s", 3000UL);
        log("[SEND][COOLDOWN] " + priority + " | wait=" +
            String((remaining + 999UL) / 1000UL) + "s | dest=" + shortId(receiver));
        return message;
    }

    // Record the user-created logical message before transport begins so the
    // View Messages history is available immediately, even while route discovery,
    // custody, fragmentation, or retries are still in progress. The same entry is
    // updated later as the transport status changes.
    message.status = "QUEUED";
    recordSentHistory(message);

    sendMessage(message);
    if (message.status != "FAILED" && message.status != "COOLDOWN") {
        lastLocalMessageAt = now;
        localMessageCooldownActive = sendDelayMs > 0;
    }
    updateSentHistoryStatus(message, message.status.length() ? message.status : String("QUEUED"));
    return message;
}

Message Node::createAndBroadcast(const String& content,
                                  const String& requestedPriority,
                                  int ttl) {
    Message message(nodeId, "", content, ttl > 0 ? ttl : 5);
    message.messageId = generateMessageId(nodeId, "BCAST");
    message.messageType = "BROADCAST";
    message.priority = classifyPriority(content, requestedPriority);
    message.lastHop = nodeId;
    message.visited.push_back(nodeId);
    message.broadcastReceivedCount = 1;

    if (message.content.length() > MAX_REASSEMBLED_CONTENT_BYTES) {
        message.status = "FAILED";
        log("broadcast exceeds 4 KiB logical-message maximum: " + shortId(message.messageId));
        setUiNetworkStatus("FAILED", "ALL NODES", "", "BCAST > 4 KiB", 5000UL);
        return message;
    }

    const String priority = normalizePriority(message.priority);
    const unsigned long nowForCooldown = millis();
    const unsigned long sendDelayMs = messageSendDelayMs();
    if (priority != "SOS" && sendDelayMs > 0 && localMessageCooldownActive &&
        (unsigned long)(nowForCooldown - lastLocalMessageAt) < sendDelayMs) {
        const unsigned long remaining = sendDelayMs - (unsigned long)(nowForCooldown - lastLocalMessageAt);
        message.status = "COOLDOWN";
        setUiNetworkStatus("COOLDOWN", "ALL NODES", "", String("WAIT ") + String((remaining + 999UL) / 1000UL) + "s", 3000UL);
        log("[SEND][COOLDOWN] " + priority + " | wait=" +
            String((remaining + 999UL) / 1000UL) + "s | dest=ALL");
        return message;
    }

    if (addProcessedMessage(message.messageId)) {
        message.status = "QUEUED";
        recordSentHistory(message);
        // A user-created broadcast consumes the same configurable local send
        // delay as unicast. SOS remains exempt. The radio scheduler separately
        // enforces the one-fragment transmission lane.
        if (priority != "SOS") {
            lastLocalMessageAt = nowForCooldown;
            localMessageCooldownActive = sendDelayMs > 0;
        }

        // Broadcast is deliberately opportunistic: it does not wait for an
        // offline node. The TTL + duplicate/visited protection lets the live
        // mesh propagate the message through currently reachable nodes.
        // Reliable delivery to a specific offline node remains the unicast
        // custody feature, rather than silently turning every broadcast into
        // retained per-destination state.
        rebuildUiDestinations();
        size_t knownNodes = uiDestinations.size();
        if (knownNodes > 0 && uiDestinations.back() == "ALL NODES") --knownNodes;

        unsigned long now = millis();
        size_t onlineNodes = 0;
        for (const NeighborInfo& neighbor : neighbors) {
            if (neighbor.online && now - neighbor.lastSeen <= NEIGHBOR_TIMEOUT) {
                ++onlineNodes;
            }
        }
        const size_t offlineNodes = knownNodes > onlineNodes ? knownNodes - onlineNodes : 0;

        const String detail =
            "KNOWN:" + String((unsigned long)knownNodes) +
            " ON:" + String((unsigned long)onlineNodes) +
            " OFF:" + String((unsigned long)offlineNodes);

        setUiNetworkStatus(
            "BCAST TX",
            "ALL NODES",
            "TTL:" + String(message.ttl),
            detail,
            5000UL
        );

        Serial.println();
        Serial.println("[BCAST][TX] ALL NODES | prio=" + message.priority +
                       " | ttl=" + String(message.ttl) +
                       " | known=" + String((unsigned long)knownNodes) +
                       " | online=" + String((unsigned long)onlineNodes) +
                       " | offline=" + String((unsigned long)offlineNodes));
        Serial.println("          Broadcast is live/TTL-based; offline nodes do not block transmission.");
        if (packetFitsWireLimit(message, SENTINELNET_MAX_WIRE_BYTES)) {
            if (fragmentTrafficActive() || radioBackgroundTxQuiet()) {
                const unsigned long sourceDelay = radioBackgroundTxQuiet()
                    ? (radioQuietUntil - millis()) + (unsigned long)random(20, 60)
                    : (unsigned long)random(80, 180);
                scheduleBroadcastForward(message, sourceDelay);
                log("[BCAST][QUEUE] radio busy/quiet | delay=" + String(sourceDelay) + "ms");
            } else {
                broadcastPacket(message);
            }
        } else {
            log("[BCAST][FRAG] logical broadcast exceeds single-packet wire budget; starting broadcast fragmentation");
            startFragmentSession(message);
        }
    }

    return message;
}

void Node::sendMessage(Message& message) {
    if (!isOnline) {
        message.status = "FAILED";
        log("offline; cannot send " + message.messageId);
        return;
    }

    if (message.receiver.length() == 0 || message.receiver == nodeId) {
        message.status = "FAILED";
        log("invalid destination for " + message.messageId);
        return;
    }

    message.priority = classifyPriority(message.content, message.priority);
    message.lastHop = nodeId;

    if (message.createdAt == 0) {
        const unsigned long stamp = millis();
        message.createdAt = (stamp == 0) ? 1UL : stamp;
    }

    // Direct live neighbor: use the fast path only when this outgoing link is not
    // temporarily quarantined. A recent ACK failure can leave the RF neighbor
    // physically alive while this particular data path is unreliable.
    if (hasLiveNeighbor(message.receiver) && !isOutgoingLinkBlocked(message.receiver)) {
        message.route.clear();
        message.route.push_back(nodeId);
        message.route.push_back(message.receiver);
        message.nextHop = message.receiver;

        if (queueReadyMessage(message)) {
            const String directRoute = routePathText(message.route);
            setUiNetworkStatus(
                "DIRECT",
                message.receiver,
                directRoute,
                "1 HOP | READY",
                5000UL
            );
            log("[ROUTE][DIRECT] to=" + shortId(message.receiver) +
                " | path=" + directRoute +
                " | hops=1");
        } else {
            log("[ROUTE][DIRECT] queue failed; preserving message via store path | id=" + shortId(message.messageId));
            rerouteOrStore(message);
        }
        return;
    }

    std::vector<String> topologyRoute;
    int topologyCost = 0;
    if (isTopologyOriginFresh(message.receiver) &&
        findTopologyRoute(message.receiver, topologyRoute, topologyCost)) {
        message.route = topologyRoute;
        if (prepareNextHop(message)) {
            if (queueReadyMessage(message)) {
                const String topologyPath = routePathText(topologyRoute);
                setUiNetworkStatus(
                    "ROUTING",
                    message.receiver,
                    topologyPath,
                    String("HOPS: ") + String((unsigned long)(topologyRoute.size() - 1)) +
                    " COST:" + String(topologyCost),
                    6000UL
                );
                log("[ROUTE][TOPO] dest=" + shortId(message.receiver) +
                    " | path=" + topologyPath +
                    " | hops=" + String((unsigned long)(topologyRoute.size() - 1)) +
                    " | cost=" + String(topologyCost));
                return;
            } else {
                log("[ROUTE][TOPO] queue failed; preserving message via store path | id=" + shortId(message.messageId));
                rerouteOrStore(message);
                return;
            }
        }
    }

    // A cached multihop route can still be useful when a fresh topology snapshot
    // is temporarily unavailable, so try it before custody. A downstream node
    // that directly knows the destination is offline will convert the packet to
    // custody immediately rather than repeatedly transmitting to the dead hop.
    std::vector<String> cached;
    if (findCachedRoute(message.receiver, cached)) {
        message.route = cached;
        if (prepareNextHop(message)) {
            if (queueReadyMessage(message)) {
                setUiNetworkStatus(
                    "ROUTING",
                    message.receiver,
                    routePathText(cached),
                    "CACHE ROUTE",
                    5000UL
                );
                log("[ROUTE][CACHE] using cached path | dest=" + shortId(message.receiver) +
                    " | path=" + routePathText(cached));
            } else {
                log("[ROUTE][CACHE] queue failed; preserving message via store path | id=" + shortId(message.messageId));
                rerouteOrStore(message);
            }
            return;
        }
        invalidateRoute(message.receiver);
    }

    // Long-range custody: when no usable live/topology/cache route exists, look
    // at the destination's last-known neighbors and choose the best currently
    // reachable custodian. This works even when the destination was previously a
    // direct neighbor of this node. Only after this attempt do we fall back to
    // local storage for a known-but-offline destination.
    if (!hasLiveNeighbor(message.receiver) && message.messageType != "CUSTODY") {
        std::vector<String> custodyRoute;
        String custodian;
        int custodyCost = 0;
        if (findCustodyRoute(message.receiver, custodyRoute, custodian, custodyCost)) {
            message.messageType = "CUSTODY";
            message.status = "CUSTODY_FORWARDING";
            std::vector<String> fullCustodyRoute = composeRouteViaCurrent(message.route, custodyRoute);
            const bool safeCustodyRoute = !fullCustodyRoute.empty() ||
                                           isSafeRouteReplacement(message.route, custodyRoute);
            if (!safeCustodyRoute) {
                log("[CUSTODY][ROUTE] rejected loop-prone replacement | id=" + shortId(message.messageId));
            } else {
                message.route = fullCustodyRoute.empty() ? custodyRoute : fullCustodyRoute;
            }
            message.lastHop = nodeId;
            if (safeCustodyRoute && prepareNextHop(message) && queueReadyMessage(message)) {
                const String custodyPath = routePathText(message.route);
                setUiNetworkStatus(
                    "CUSTODY",
                    message.receiver,
                    custodyPath,
                    "HOLDER: " + shortId(custodian),
                    7000UL
                );
                log("[CUSTODY][SEND] dest=" + shortId(message.receiver) +
                    " | holder=" + shortId(custodian) +
                    " | hops=" + String((unsigned long)(message.route.size() - 1)) +
                    " | cost=" + String(custodyCost) +
                    " | id=" + shortId(message.messageId));
                return;
            } else {
                log("[CUSTODY][SEND] queue failed; preserving local custody | id=" + shortId(message.messageId));
            }
        }
    }

    // A known direct neighbor that is currently offline is now the final local
    // fallback. rerouteOrStore() will retain custody until a fresh HELLO arrives.
    if (hasKnownNeighbor(message.receiver)) {
        rerouteOrStore(message);
        return;
    }

    if (pendingMessages.size() >= MAX_PENDING) {
        // Prefer store-and-forward over dropping a valid message.
        rerouteOrStore(message);
        return;
    }

    pendingMessages.push_back(message);
    initiateRouteDiscovery(pendingMessages.back());
}

void Node::initiateRouteDiscovery(Message& message) {
    Message rreq = makeRouteRequest(message);
    addProcessedMessage(rreq.messageId);
    message.lastSentAt = millis();
    queueControlTx(rreq, fragmentTrafficActive() ? CONTROL_TX_QUIET_DELAY_MS : 0);
    setUiNetworkStatus(
        "RREQ",
        message.receiver,
        "SEARCHING...",
        "SEARCHING PATH...",
        4000UL
    );
    log("[ROUTE][RREQ] discovery scheduled | dest=" + shortId(message.receiver));
}

Message Node::makeRouteRequest(const Message& original) {
    Message rreq;
    rreq.messageId = generateMessageId(nodeId, "RREQ");
    rreq.sender = nodeId;
    rreq.receiver = original.receiver;
    rreq.nextHop = "";
    rreq.lastHop = nodeId;
    rreq.content = "ROUTE_DISCOVERY";
    rreq.messageType = "RREQ";
    rreq.priority = "HIGH";
    rreq.ackFor = original.messageId;
    rreq.ttl = ROUTE_DISCOVERY_TTL;
    rreq.initialTtl = ROUTE_DISCOVERY_TTL;
    rreq.createdAt = original.createdAt;
    rreq.route.clear();
    rreq.route.push_back(nodeId);
    rreq.visited.clear();
    rreq.visited.push_back(nodeId);
    return rreq;
}

Message Node::makeRouteReply(const Message& request) {
    Message reply;
    reply.messageId = generateMessageId(nodeId, "RREP");
    reply.sender = nodeId;                 // destination generated the RREP
    reply.receiver = request.sender;       // original source
    reply.messageType = "RREP";
    reply.priority = "HIGH";
    reply.ackFor = request.ackFor;         // original DATA id
    reply.ttl = request.initialTtl;
    reply.initialTtl = request.initialTtl;
    reply.createdAt = millis();
    reply.lastHop = nodeId;
    reply.route = request.route;            // source -> destination
    reply.hopCount = 0;

    int myIndex = routeIndex(reply.route, nodeId);
    if (myIndex > 0) reply.nextHop = reply.route[myIndex - 1];

    return reply;
}

void Node::receivePacket(const String& packet) {
    Message message = packetToMessage(packet);
    if (!isValidPacket(message, packet)) return;
    receiveMessage(message);
}

void Node::receiveMessage(Message message) {
    if (!isOnline) return;

    int rssi = LoRa.packetRssi();
    float snr = LoRa.packetSnr();

    // Any authenticated packet from a direct RF neighbor is proof that this
    // neighbor is reachable right now. HELLO remains the canonical discovery
    // mechanism, but DATA/ACK/RREQ/RREP/TOPO/BCAST traffic must also refresh
    // lastSeen; otherwise a long fragmented transfer can suppress HELLO logs
    // long enough to make physically present nodes appear offline on the OLED.
    if (message.lastHop.length() && message.lastHop != nodeId) {
        addNeighbor(message.lastHop, rssi, snr);
        rememberKnownNode(message.lastHop);
    }
    if (message.sender.length() && message.sender != nodeId) rememberKnownNode(message.sender);

    // Receiving a fragment means the channel is currently part of a stop-and-
    // wait exchange. Immediately following background TX (HELLO/TOPO/RREQ/RREP/
    // broadcast) can collide with the sender's next fragment. Keep a short local
    // quiet window, while still allowing immediate ACK/CUSTODY_ACK responses.
    if (message.fragmented &&
        (message.messageType == "DATA" || message.messageType == "CUSTODY" ||
         message.messageType == "BROADCAST")) {
        const unsigned long quietUntil = millis() + RF_QUIET_WINDOW_MS;
        if (radioQuietUntil == 0 || (long)(quietUntil - radioQuietUntil) > 0) {
            radioQuietUntil = quietUntil;
        }
    }

    if (message.messageType == "HELLO") {
        handleHello(message, rssi, snr);
        return;
    }

    if (message.messageType == "TOPO") {
        handleTopology(message);
        return;
    }

    if (message.sender == nodeId && message.lastHop == nodeId) return;

    if (message.messageType == "RREQ") {
        handleRouteRequest(message);
        return;
    }

    if (message.messageType == "RREP") {
        handleRouteReply(message);
        return;
    }

    if (message.messageType == "ACK" || message.messageType == "SEEN_ACK" ||
        message.messageType == "SEEN_CONFIRM" || message.messageType == "FRAG_DONE" ||
        message.messageType == "CUSTODY_ACK") {
        handleAck(message);
        return;
    }

    if (message.messageType == "BROADCAST") {
        handleBroadcast(message);
        return;
    }

    if (message.messageType == "DATA" || message.messageType == "CUSTODY") {
        handleData(message);
    }
}

void Node::handleHello(const Message& message, int rssi, float snr) {
    if (message.sender.length() == 0 || message.sender == nodeId) return;
    addNeighbor(message.sender, rssi, snr);

    String remoteName;
    int namePos = message.content.indexOf("NAME=");
    if (namePos >= 0) {
        const int nameStart = namePos + 5;
        int nameEnd = message.content.indexOf(';', nameStart);
        if (nameEnd < 0) nameEnd = message.content.length();
        remoteName = message.content.substring(nameStart, nameEnd);
    }
    remoteName.trim();
    if (remoteName.length() > 12) remoteName = remoteName.substring(0, 12);
    if (remoteName.length()) {
        learnNodeLabel(message.sender, remoteName);
    }

    if (shouldPrintControlLog(helloLogStates, message.sender)) {
        log("[HELLO] " + shortId(message.sender) +
            " | name=" + (remoteName.length() ? remoteName : "?") +
            " | RSSI=" + String(rssi) +
            " | SNR=" + String(snr, 1));
    }

    releaseStoredForReachableNeighbor(message.sender);
}

void Node::handleTopology(Message message) {
    const unsigned long now = millis();

    if (message.sender.length() == 0 || message.sender == nodeId) return;
    if (message.content.length() < 5 || !message.content.startsWith("TP1;")) return;
    if (message.ttl <= 0) return;
    if (now - message.createdAt > TOPOLOGY_PACKET_MAX_AGE) return;
    if (!addTopologySeen(message.messageId)) return;

    int cursor = 0;
    const String version = nextSemicolonField(message.content, cursor);
    const String bootField = nextSemicolonField(message.content, cursor);
    const String sequenceField = nextSemicolonField(message.content, cursor);
    const String partField = nextSemicolonField(message.content, cursor);
    const String totalField = nextSemicolonField(message.content, cursor);

    if (version != "TP1" || bootField.length() == 0 ||
        sequenceField.length() == 0 || partField.length() == 0 ||
        totalField.length() == 0) {
        return;
    }

    unsigned long parsedBoot = strtoul(bootField.c_str(), nullptr, 16);
    uint32_t bootId = (uint32_t)parsedBoot;
    uint32_t sequence = (uint32_t)strtoul(sequenceField.c_str(), nullptr, 10);
    int part = (int)partField.toInt();
    int total = (int)totalField.toInt();

    if (bootId == 0 || total <= 0 || total > 255 || part <= 0 || part > total) {
        return;
    }

    const bool printTopologyLog = shouldPrintControlLog(topologyLogStates, message.sender);
    if (printTopologyLog) {
        log("[TOPO][RX] src=" + shortId(message.sender) +
            " | seq=" + String((unsigned long)sequence) +
            " | part=" + String(part) + "/" + String(total));
    }

    TopologyOriginInfo* origin = nullptr;
    for (TopologyOriginInfo& state : topologyOrigins) {
        if (state.nodeId == message.sender) {
            origin = &state;
            break;
        }
    }

    if (origin == nullptr) {
        if (topologyOrigins.size() >= MAX_TOPOLOGY_ORIGINS) {
            size_t oldest = 0;
            for (size_t i = 1; i < topologyOrigins.size(); ++i) {
                if ((unsigned long)(now - topologyOrigins[i].lastUpdatedAt) >
                    (unsigned long)(now - topologyOrigins[oldest].lastUpdatedAt)) {
                    oldest = i;
                }
            }
            const String evicted = topologyOrigins[oldest].nodeId;
            topologyOrigins.erase(topologyOrigins.begin() + oldest);
            for (int i = (int)topologyEdges.size() - 1; i >= 0; --i) {
                if (topologyEdges[i].sourceNodeId == evicted) {
                    topologyEdges.erase(topologyEdges.begin() + i);
                }
            }
        }

        TopologyOriginInfo state;
        state.nodeId = message.sender;
        state.bootId = bootId;
        state.latestSequence = sequence;
        state.lastUpdatedAt = now;
        topologyOrigins.push_back(state);
        origin = &topologyOrigins.back();
    } else {
        // A new boot token starts a clean topology epoch for that origin.
        // Old packets are bounded by TOPOLOGY_PACKET_MAX_AGE, so they cannot
        // persist indefinitely after an origin restarts.
        if (origin->bootId != bootId) {
            for (int i = (int)topologyEdges.size() - 1; i >= 0; --i) {
                if (topologyEdges[i].sourceNodeId == message.sender) {
                    topologyEdges.erase(topologyEdges.begin() + i);
                }
            }
            origin->bootId = bootId;
            origin->latestSequence = sequence;
        } else {
            if (sequence != origin->latestSequence &&
                !topologySequenceNewer(sequence, origin->latestSequence)) {
                return;
            }
            if (topologySequenceNewer(sequence, origin->latestSequence)) {
                origin->latestSequence = sequence;
            }
        }
        origin->lastUpdatedAt = now;
    }

    int recordStart = cursor;
    String remaining = recordStart < (int)message.content.length()
                       ? message.content.substring(recordStart)
                       : String("");

    const std::vector<String> records = splitTopologyRecords(remaining);
    size_t learned = 0;

    for (const String& record : records) {
        if (record.length() == 0) continue;

        int at = 0;
        int end = record.indexOf('~', at);
        if (end < 0) continue;
        String neighborId = record.substring(at, end);

        at = end + 1;
        end = record.indexOf('~', at);
        if (end < 0) continue;
        String rssiField = record.substring(at, end);

        at = end + 1;
        String snrField = record.substring(at);

        int rssi = (int)rssiField.toInt();
        float snr = snrField.toFloat();
        if (neighborId.length() == 0 || neighborId == message.sender ||
            neighborId.length() > 48) {
            continue;
        }

        if (addTopologyEdge(message.sender, neighborId, rssi, snr, bootId, sequence)) {
            ++learned;
        }
    }

    // A one-part empty snapshot explicitly means the origin currently has no
    // advertised live neighbors. Clear previously learned edges for that origin.
    if (records.empty() && total == 1) {
        for (int i = (int)topologyEdges.size() - 1; i >= 0; --i) {
            if (topologyEdges[i].sourceNodeId == message.sender &&
                topologyEdges[i].bootId == bootId) {
                topologyEdges.erase(topologyEdges.begin() + i);
            }
        }
    }

    if (printTopologyLog) {
        log("[TOPO][LEARN] src=" + shortId(message.sender) +
            " | part=" + String(part) + "/" + String(total) +
            " | edges=" + String((unsigned long)records.size()) +
            " | new=" + String((unsigned long)learned));
    }

    // Flood exactly the authenticated topology packet. Duplicate filtering uses
    // its transport ID, while the TTL bounds propagation across the mesh.
    message.ttl--;
    if (message.ttl > 0) {
        message.lastHop = nodeId;
        scheduleBroadcastForward(message, (unsigned long)random(5, 25));
    }
}

void Node::sendTopology() {
    if (!isOnline) return;

    const unsigned long now = millis();
    std::vector<const NeighborInfo*> liveNeighbors;
    for (const NeighborInfo& neighbor : neighbors) {
        if (!neighbor.online) continue;
        if (now - neighbor.lastSeen > NEIGHBOR_TIMEOUT) continue;
        liveNeighbors.push_back(&neighbor);
    }

    // Do not spend airtime broadcasting an empty snapshot when this node has no
    // live direct neighbor. HELLO is the discovery beacon; keeping topology
    // traffic silent until a peer is actually heard reduces contention during
    // startup/recovery and matches the working discovery behavior of the prior
    // firmware baseline.
    if (liveNeighbors.empty()) return;

    const size_t totalParts =
        (liveNeighbors.size() + MAX_TOPOLOGY_RECORDS_PER_PACKET - 1) /
        MAX_TOPOLOGY_RECORDS_PER_PACKET;

    if (topologyPartIndex >= totalParts) topologyPartIndex = 0;

    const size_t start = (size_t)topologyPartIndex * MAX_TOPOLOGY_RECORDS_PER_PACKET;
    const size_t end = min(liveNeighbors.size(),
                           start + (size_t)MAX_TOPOLOGY_RECORDS_PER_PACKET);

    Message topology;
    topology.messageId = generateMessageId(nodeId, "TOPO");
    topology.sender = nodeId;
    topology.receiver = "";
    topology.nextHop = "";
    topology.lastHop = nodeId;
    topology.messageType = "TOPO";
    topology.priority = "NORMAL";
    topology.ttl = MAX_ROUTE_NODES;
    topology.initialTtl = MAX_ROUTE_NODES;
    topology.createdAt = now;

    String content = "TP1;" + topologyHex32(topologyBootId) +
                     ";" + String((unsigned long)topologySequence) +
                     ";" + String((unsigned long)(topologyPartIndex + 1)) +
                     ";" + String((unsigned long)totalParts);

    for (size_t i = start; i < end; ++i) {
        const NeighborInfo& neighbor = *liveNeighbors[i];
        content += ";" + neighbor.nodeId +
                   "~" + String(neighbor.lastRssi) +
                   "~" + String(neighbor.lastSnr, 1);
    }

    topology.content = content;

    if (!packetFitsWireLimit(topology)) {
        log("TOPO TX skipped: snapshot part exceeded wire limit");
        return;
    }

    broadcastPacket(topology);
    if (shouldPrintControlLog(topologyLogStates, String("TX:") + nodeId)) {
        log("[TOPO][TX] seq=" + String((unsigned long)topologySequence) +
            " | part=" + String((unsigned long)(topologyPartIndex + 1)) +
            "/" + String((unsigned long)totalParts) +
            " | live=" + String((unsigned long)liveNeighbors.size()));
    }

    topologyPartIndex++;
    if (topologyPartIndex >= totalParts) {
        topologyPartIndex = 0;
        ++topologySequence;
        if (topologySequence == 0) topologySequence = 1;
    }
}

void Node::releaseStoredForReachableNeighbor(const String& neighborId) {
    if (!hasLiveNeighbor(neighborId) || storedMessages.empty()) return;

    // A returning destination may have several stored fragments from the same
    // logical message. Release at most one fragment per group per wake-up. This
    // preserves stop-and-wait semantics and prevents erasing multiple fragments
    // while leaving only the final one represented in the FragmentSendSession.
    std::vector<String> releasedGroups;

    auto groupAlreadyReleased = [&](const String& groupId) {
        if (groupId.length() == 0) return false;
        for (const String& id : releasedGroups) {
            if (id == groupId) return true;
        }
        return false;
    };

    for (int i = (int)storedMessages.size() - 1; i >= 0; --i) {
        if (storedMessages[i].receiver != neighborId) continue;

        Message message = storedMessages[i];
        message.messageType = "DATA";
        std::vector<String> directTail = {nodeId, neighborId};
        std::vector<String> fullRoute = composeRouteViaCurrent(message.route, directTail);
        const bool safeDirectRoute = !fullRoute.empty() ||
                                      isSafeRouteReplacement(message.route, directTail);
        if (!safeDirectRoute) {
            log("[STORE][RELEASE] rejected loop-prone direct tail | id=" + shortId(message.messageId));
            continue;
        }
        message.route = fullRoute.empty() ? directTail : fullRoute;
        message.nextHop = neighborId;
        message.lastHop = nodeId;
        message.status = "PENDING";
        message.storeRetryCount = 0;
        message.retryCount = 0;
        message.retrySameHop = false;
        message.lastSentAt = 0;

        if (message.fragmented) {
            if (groupAlreadyReleased(message.fragmentGroupId)) continue;
            if (fragmentGroupHasInFlightTransport(message.fragmentGroupId)) continue;

            FragmentSendSession* session = findFragmentSession(message.fragmentGroupId);
            if (session != nullptr) {
                // A source-owned fragment must be released only when it is the
                // exact resume index. Do not skip ahead to another fragment.
                if (session->waitingForFragmentAck ||
                    message.fragmentIndex != session->nextIndex) {
                    continue;
                }

                syncFragmentSessionRoute(session, message.route);
                if (!queueReadyMessage(message)) continue;

                session->activeFragmentIndex = message.fragmentIndex;
                session->activeFragmentMessageId = message.messageId;
                session->waitingForFragmentAck = true;
                session->waitingForStoredFragment = false;
                session->waitingForCompletion = false;
                session->nextFragmentNotBefore = millis() + FRAGMENT_GUARD_MS;
            } else {
                // A custodian may hold fragments without owning the original
                // sender's complete FragmentSendSession. One exact fragment is
                // released here; the next one remains stored until this packet's
                // ACK or a later route opportunity.
                if (!queueReadyMessage(message)) continue;
            }

            storedMessages.erase(storedMessages.begin() + i);
            releasedGroups.push_back(message.fragmentGroupId);
            log("[STORE][RELEASE] destination reachable | fragment=" + shortId(message.messageId) +
                " | index=" + String((unsigned long)(message.fragmentIndex + 1)) + "/" +
                String((unsigned long)message.fragmentCount));
            continue;
        }

        if (queueReadyMessage(message)) {
            storedMessages.erase(storedMessages.begin() + i);
            setUiNetworkStatus(
                "DELIVERING",
                message.receiver,
                routePathText(message.route),
                "DESTINATION ONLINE",
                5000UL
            );
            log("[STORE][RELEASE] destination reachable | message=" + shortId(message.messageId));
        }
    }
}

void Node::handleRouteRequest(Message message) {
    if (hasProcessedMessage(message.messageId)) return;
    if (message.ttl <= 0) return;
    if (routeContains(message.route, nodeId)) return;
    if (message.route.size() >= MAX_ROUTE_NODES) return;

    addProcessedMessage(message.messageId);

    message.route.push_back(nodeId);
    message.visited.push_back(nodeId);
    message.hopCount++;
    message.ttl--;
    message.lastHop = nodeId;

    if (message.receiver == nodeId) {
        cacheRoute(message.route);

        Message reply = makeRouteReply(message);
        queueControlTx(reply, fragmentTrafficActive() ? CONTROL_TX_QUIET_DELAY_MS : 0);

        log("[ROUTE][RREQ] destination reached | RREP scheduled");
        return;
    }

    if (message.ttl <= 0) return;

    scheduleBroadcastForward(message, (unsigned long)random(5, 25));
}

void Node::handleRouteReply(Message message) {
    int myIndex = routeIndex(message.route, nodeId);
    if (myIndex < 0) return;

    // Source->destination route. RREP travels backward.
    if (myIndex == 0) {
        if (message.receiver != nodeId) return;

        cacheRoute(message.route);

        // First try messages waiting for initial route discovery.
        for (int i = 0; i < (int)pendingMessages.size(); ++i) {
            if (pendingMessages[i].messageId != message.ackFor) continue;

            Message pending = pendingMessages[i];
            std::vector<String> pendingRoute = composeRouteViaCurrent(pending.route, message.route);
            if (pendingRoute.empty() && !isSafeRouteReplacement(pending.route, message.route)) {
                log("[ROUTE][RREP] rejected route that re-enters travelled prefix | id=" + shortId(pending.messageId));
                return;
            }
            pending.route = pendingRoute.empty() ? message.route : pendingRoute;
            pending.lastHop = nodeId;
            pending.status = "PENDING";
            pending.storeRetryCount = 0;

            if (prepareNextHop(pending)) {
                if (queueReadyMessage(pending)) {
                    pendingMessages.erase(pendingMessages.begin() + i);
                    log("route discovered to " + pending.receiver);
                } else {
                    pendingMessages[i].status = "STORED";
                    rerouteOrStore(pendingMessages[i]);
                    pendingMessages.erase(pendingMessages.begin() + i);
                    log("route discovered but packet could not be queued; stored " + shortId(pending.messageId));
                }
            }
            return;
        }

        // A stored message may also have triggered route discovery during
        // store-and-forward. Release it when the RREP comes back.
        for (int i = 0; i < (int)storedMessages.size(); ++i) {
            if (storedMessages[i].messageId != message.ackFor) continue;

            Message stored = storedMessages[i];
            std::vector<String> storedRoute = composeRouteViaCurrent(stored.route, message.route);
            if (storedRoute.empty() && !isSafeRouteReplacement(stored.route, message.route)) {
                log("[ROUTE][RREP] stored route would re-enter travelled prefix | id=" + shortId(stored.messageId));
                return;
            }
            stored.route = storedRoute.empty() ? message.route : storedRoute;
            stored.lastHop = nodeId;
            stored.status = "PENDING";

            if (prepareNextHop(stored)) {
                if (stored.fragmented) {
                    FragmentSendSession* session = findFragmentSession(stored.fragmentGroupId);
                    if (session == nullptr) {
                        // A custodian may be the current holder without owning
                        // the source's FragmentSendSession. It can still resume
                        // this exact fragment using the restored route; the
                        // session-less retry path handles ACK loss/retries.
                        stored.lastSentAt = 0;
                        stored.retryCount = 0;
                        stored.retrySameHop = false;
                        stored.status = "PENDING";
                        if (queueReadyMessage(stored)) {
                            storedMessages.erase(storedMessages.begin() + i);
                            log("stored forwarded fragment route restored -> queued | id=" + shortId(stored.messageId));
                        } else {
                            storedMessages[i] = stored;
                        }
                        return;
                    }

                    syncFragmentSessionRoute(session, stored.route);
                    session->nextIndex = stored.fragmentIndex;
                    session->activeFragmentIndex = stored.fragmentIndex;
                    session->activeFragmentMessageId = "";
                    session->waitingForFragmentAck = false;
                    session->waitingForStoredFragment = true;
                    session->waitingForCompletion = false;
                    // Route restoration is complete; retryStoredMessages() will
                    // release this fragment after the 350 ms radio guard.
                    session->nextFragmentNotBefore = millis() + FRAGMENT_GUARD_MS;
                    storedMessages[i] = stored;
                } else if (queueReadyMessage(stored)) {
                    storedMessages.erase(storedMessages.begin() + i);
                } else {
                    storedMessages[i] = stored;
                }
            } else {
                storedMessages[i] = stored;
            }

            log("stored message route restored for " + stored.messageId);
            return;
        }

        return;
    }

    // Only the node named in nextHop may accept/forward this RREP.
    if (message.nextHop != nodeId) return;

    String expectedNext = message.route[myIndex - 1];
    cacheRoute(message.route);

    if (message.ttl <= 1) return;

    message.nextHop = expectedNext;
    message.ttl--;
    message.hopCount++;
    message.lastHop = nodeId;
    queueControlTx(message, fragmentTrafficActive() ? CONTROL_TX_QUIET_DELAY_MS : 0);
}

void Node::handleData(Message message) {
    const unsigned long now = millis();
    if (message.createdAt == 0) message.createdAt = (now == 0 ? 1UL : now);
    if (now - message.createdAt > messageTimeout(message)) {
        log("[DROP] expired packet id=" + shortId(message.messageId));
        return;
    }
    if (message.ttl < 0) return;

    // Part 3 custody transfer: the selected holding node accepts and stores the
    // packet locally instead of trying to route through an offline destination.
    // CUSTODY uses the normal authenticated packet format; its message type makes
    // the transport role explicit without adding another payload field.
    if (message.messageType == "CUSTODY" &&
        message.nextHop == nodeId &&
        routeContains(message.route, nodeId)) {

        bool alreadyHeld = false;
        for (const Message& stored : storedMessages) {
            if (stored.messageId == message.messageId) {
                alreadyHeld = true;
                break;
            }
        }

        if (alreadyHeld) {
            sendCustodyAck(message);
            log("[CUSTODY][DUP] already held id=" + shortId(message.messageId));
            return;
        }

        if (storedMessages.size() >= MAX_STORED) {
            log("[CUSTODY][FULL] storage full; sender will retry id=" + shortId(message.messageId));
            return;
        }

        const String incomingRoute = routePathText(message.route);
        message.messageType = "DATA";
        message.status = "STORED_CUSTODY";
        message.nextHop = "";
        message.lastHop = nodeId;
        message.acknowledged = false;

        // Mark only after the copy is safely accepted into the bounded store.
        storedMessages.push_back(message);
        addProcessedMessage(message.messageId);
        // Keep the full authenticated source→custodian path on the stored copy.
        // It is needed later to build a deterministic end-to-end ACK/SEEN_ACK/
        // FRAG_DONE return path when the destination is finally reached.
        sendCustodyAck(message);

        setUiNetworkStatus(
            "CUSTODY",
            message.receiver,
            incomingRoute,
            "HOLD ACCEPTED",
            6000UL
        );
        log("[CUSTODY][ACCEPT] id=" + shortId(message.messageId) +
            " | dest=" + shortId(message.receiver) +
            " | prio=" + message.priority +
            " | from_path=" + incomingRoute);
        return;
    }

    // Fragmented data is committed directly at the final destination. This
    // prevents a full outgoing queue from causing a fragment to be marked as
    // processed before it has actually entered the reassembly buffer.
    if (message.receiver == nodeId && message.fragmented) {
        if (hasProcessedMessage(message.messageId)) {
            createAndSendAck(message);
            ReassemblyBuffer* buffer = findReassemblyBuffer(message.fragmentGroupId, message.sender);
            if (buffer != nullptr && buffer->complete) scheduleFragmentCompletion(*buffer);
            return;
        }
        handleFragmentAtDestination(message);
        return;
    }

    // A duplicate DATA packet is still allowed to move forward when this node
    // is the intended next hop. This is important for end-to-end retries: an
    // intermediate node may have seen/forwarded the first copy while the next
    // hop missed it. Destination duplicates are ACKed again, but not delivered twice.
    if (hasProcessedMessage(message.messageId)) {
        if (message.receiver == nodeId) {
            createAndSendAck(message);
            return;
        }

        if (message.nextHop == nodeId && routeContains(message.route, nodeId)) {
            enqueuePriority(message);
        }
        return;
    }

    if (message.receiver == nodeId) {
        if (enqueuePriority(message)) addProcessedMessage(message.messageId);
        return;
    }

    if (message.nextHop.length() && message.nextHop != nodeId) return;
    if (!routeContains(message.route, nodeId)) return;

    // Only mark a packet processed after it has successfully entered the local
    // queue. A later retry can then recover from a temporary queue-full state.
    if (enqueuePriority(message)) addProcessedMessage(message.messageId);
}

void Node::handleAck(Message message) {
    // A CUSTODY_ACK travels end-to-end to the original sender, so intermediate
    // custodians see the same control packet while forwarding it. Close the
    // local transport record for any custody handoff that this node performed,
    // but do not consume or alter the end-to-end ACK itself.
    if (message.messageType == "CUSTODY_ACK" && message.receiver != nodeId) {
        for (int i = (int)sentMessages.size() - 1; i >= 0; --i) {
            Message& local = sentMessages[i];
            if (local.messageId != message.ackFor) continue;
            if (local.messageType != "CUSTODY" || local.sender == nodeId) continue;
            if (local.status != "CUSTODY_FORWARDING" && local.status != "RETRY_QUEUED" &&
                local.status != "FORWARDING") continue;

            clearOutgoingLinkFailure(local.nextHop);
            for (int q = (int)messageQueue.size() - 1; q >= 0; --q) {
                if (messageQueue[q].messageId == local.messageId) {
                    messageQueue.erase(messageQueue.begin() + q);
                }
            }
            if (local.fragmented) {
                if (activeFragmentTxMessageId == local.messageId) activeFragmentTxMessageId = "";
                FragmentSendSession* localSession = findFragmentSession(local.fragmentGroupId);
                if (localSession != nullptr) {
                    localSession->waitingForFragmentAck = false;
                    localSession->waitingForStoredFragment = true;
                    localSession->waitingForCompletion = (local.fragmentIndex + 1 >= local.fragmentCount);
                    localSession->nextIndex = local.fragmentIndex + 1 < local.fragmentCount
                        ? (uint16_t)(local.fragmentIndex + 1) : local.fragmentIndex;
                    localSession->activeFragmentMessageId = local.messageId;
                    localSession->activeFragmentIndex = local.fragmentIndex;
                    localSession->nextFragmentNotBefore = millis() + FRAGMENT_GUARD_MS;
                }
            }
            sentMessages.erase(sentMessages.begin() + i);
            log("[CUSTODY][ACK] local handoff settled | id=" + shortId(message.ackFor));
            break;
        }
    }

    if (message.receiver == nodeId) {
        if (message.messageType == "SEEN_ACK") {
            String seenTarget = message.sender;
            String ackedMessage = message.ackFor;
            String seenRoute = "";
            bool alreadySeen = false;

            // A normal destination ACK may already have been removed from the
            // sent cache by the time SEEN arrives. We therefore display the
            // SEEN state even when the original record is no longer present.
            for (Message& original : sentMessages) {
                if (original.messageId == ackedMessage) {
                    alreadySeen = original.status == "SEEN";
                    original.status = "SEEN";
                    original.acknowledged = true;
                    seenTarget = message.sender.length() ? message.sender : original.receiver;
                    seenRoute = routePathText(original.route);
                    break;
                }
            }
            // Sent transport records are deliberately short-lived. The user-facing
            // history is the durable runtime record, so mark it SEEN even if the
            // normal ACK cleanup already removed the transport entry.
            for (SentHistoryEntry& entry : sentHistory) {
                if (entry.messageId == ackedMessage) {
                    alreadySeen = alreadySeen || entry.status == "SEEN";
                    entry.status = "SEEN";
                    break;
                }
            }

            // Every SEEN_ACK is confirmed, including duplicates. If the first
            // confirmation was lost, the receiver will retransmit the same
            // SEEN_ACK and the sender can simply confirm it again.
            sendSeenAckConfirmation(message);

            if (!alreadySeen) {
                uiMessageViewActive = false;
                uiMessagePage = 0;
                uiMessagePageCount = 1;
                uiMessageNextPageAt = 0;
                uiMenuActive = false;

                setUiNotice(
                    "MESSAGE SEEN",
                    "BY: " + displayNodeLabel(seenTarget),
                    "ACK RECEIVED",
                    "ID: " + shortId(ackedMessage),
                    UI_SEEN_ACK_DISPLAY_MS
                );
            }

            log("[ALERT][SEEN] message acknowledged manually | id=" + shortId(message.ackFor) +
                " | by=" + shortId(seenTarget) + (alreadySeen ? " | duplicate" : ""));
            return;
        }

        if (message.messageType == "SEEN_CONFIRM") {
            if (pendingSeenAckActive && pendingSeenAck.messageId == message.ackFor) {
                pendingSeenAck = Message();
                pendingSeenAckActive = false;
                pendingSeenAckCreatedAt = 0;
                pendingSeenAckNextAttemptAt = 0;
                pendingSeenAckAttempts = 0;
                setUiNotice(
                    "SEEN CONFIRMED",
                    "SENDER RECEIVED",
                    "SEEN ACK",
                    "ID: " + shortId(message.ackFor),
                    UI_SEEN_ACK_DISPLAY_MS
                );
                log("[SEEN][CONFIRMED] original sender received SEEN_ACK | id=" + shortId(message.ackFor));
            }
            return;
        }

        // A custody ACK confirms that the next holding node has accepted the
        // packet into its bounded store. It is intentionally different from a
        // destination ACK: custody means "safe transfer", not "delivered".
        if (message.messageType == "CUSTODY_ACK") {
            for (int i = (int)sentMessages.size() - 1; i >= 0; --i) {
                Message& original = sentMessages[i];
                if (original.messageId != message.ackFor) continue;

                if (original.fragmented) {
                    FragmentSendSession* session = findFragmentSession(original.fragmentGroupId);
                    if (session == nullptr) {
                        original.acknowledged = true;
                        original.status = "CUSTODIED";
                        for (int q = (int)messageQueue.size() - 1; q >= 0; --q) {
                            if (messageQueue[q].messageId == original.messageId &&
                                messageQueue[q].messageType == "DATA") {
                                messageQueue.erase(messageQueue.begin() + q);
                            }
                        }
                        setUiNetworkStatus("CUSTODY", original.receiver, routePathText(original.route),
                                           "FRAGMENT HANDED OFF", 3500UL);
                        log("[CUSTODY][ACK] fragment handed off | id=" + shortId(original.messageId));
                        if (activeFragmentTxMessageId == original.messageId) activeFragmentTxMessageId = "";
                        sentMessages.erase(sentMessages.begin() + i);
                        return;
                    }

                    original.acknowledged = true;
                    original.lastSentAt = millis();
                    for (int q = (int)messageQueue.size() - 1; q >= 0; --q) {
                        if (messageQueue[q].messageId == original.messageId &&
                            messageQueue[q].messageType == "DATA") {
                            messageQueue.erase(messageQueue.begin() + q);
                        }
                    }

                    session->waitingForFragmentAck = false;
                    session->waitingForStoredFragment = false;
                    if (activeFragmentTxMessageId == original.messageId) activeFragmentTxMessageId = "";
                    session->activeFragmentMessageId = original.messageId;
                    session->activeFragmentIndex = original.fragmentIndex;

                    if (original.fragmentIndex + 1 < original.fragmentCount) {
                        session->nextIndex = (uint16_t)(original.fragmentIndex + 1);
                        session->waitingForCompletion = false;
                        session->nextFragmentNotBefore = millis() + FRAGMENT_GUARD_MS;
                        original.status = "CUSTODIED";
                        setUiNetworkStatus("CUSTODY", original.receiver, routePathText(original.route),
                                           "FRAG STORED " + String((unsigned long)(original.fragmentIndex + 1)) + "/" +
                                           String((unsigned long)original.fragmentCount), 4000UL);
                        log("[CUSTODY][ACK] fragment stored remotely | group=" +
                            shortId(session->groupId) +
                            " | next=" + String(session->nextIndex + 1) + "/" +
                            String(session->fragmentCount));
                    } else {
                        // Final fragment is safe at a custodian. Keep the session
                        // alive until the destination emits FRAG_DONE.
                        original.status = "CUSTODIED_WAITING_FRAG_DONE";
                        session->waitingForCompletion = true;
                        session->waitingForStoredFragment = false;
                        session->waitingForFragmentAck = false;
                        session->nextFragmentNotBefore = millis() + FRAGMENT_GUARD_MS;
                        setUiNetworkStatus("CUSTODY", original.receiver, routePathText(original.route),
                                           "FINAL HELD | WAIT DONE", 5000UL);
                        log("[CUSTODY][ACK] final fragment held | waiting for FRAG_DONE | group=" +
                            shortId(session->groupId));
                    }
                    return;
                }

                clearOutgoingLinkFailure(original.nextHop);
                original.acknowledged = true;
                original.status = "CUSTODIED";
                updateSentHistoryStatus(original, "STORED");
                original.lastSentAt = millis();
                for (int q = (int)messageQueue.size() - 1; q >= 0; --q) {
                    if (messageQueue[q].messageId == original.messageId &&
                        messageQueue[q].messageType == "DATA") {
                        messageQueue.erase(messageQueue.begin() + q);
                    }
                }
                setUiNetworkStatus("CUSTODY", original.receiver, routePathText(original.route),
                                   "REMOTE HOLDER", 4000UL);
                log("[CUSTODY][ACK] stored by next custodian | id=" + shortId(original.messageId));
                if (original.sender != nodeId) {
                    sentMessages.erase(sentMessages.begin() + i);
                }
                return;
            }

            // The previous sender may have already forgotten the bounded sent
            // record. Nothing else is required; the custody copy is authoritative.
            log("[CUSTODY][ACK] no local sender record | ackFor=" + shortId(message.ackFor));
            return;
        }

        if (message.messageType == "FRAG_DONE") {
            FragmentSendSession* session = findFragmentSession(message.ackFor);
            if (session != nullptr) {
                String groupId = session->groupId;
                for (Message& original : sentMessages) {
                    if (original.fragmented && original.fragmentGroupId == groupId &&
                        original.fragmentIndex + 1 == original.fragmentCount) {
                        original.acknowledged = true;
                        original.status = "DELIVERED";
                        updateSentHistoryStatus(original, "DELIVERED");
                    }
                }
                setUiNetworkStatus("COMPLETE", session->receiver, routePathText(session->route),
                                   "FRAG DONE | " + String((unsigned long)session->fragmentCount) + " FRAG", 7000UL);
                log("[FRAG][DONE] end-to-end delivery confirmed | group=" + shortId(groupId) +
                    " | fragments=" + String(session->fragmentCount));
                activeFragmentTxMessageId = "";
                finishFragmentSession(groupId);
                return;
            }

            // This node may be an intermediate custodian, not the original source.
            // FRAG_DONE still closes all outstanding sent copies for this group.
            bool matched = false;
            for (int i = (int)sentMessages.size() - 1; i >= 0; --i) {
                if (!sentMessages[i].fragmented || sentMessages[i].fragmentGroupId != message.ackFor) continue;
                matched = true;
                sentMessages.erase(sentMessages.begin() + i);
            }
            for (int i = (int)messageQueue.size() - 1; i >= 0; --i) {
                if (messageQueue[i].fragmented && messageQueue[i].fragmentGroupId == message.ackFor) {
                    messageQueue.erase(messageQueue.begin() + i);
                }
            }
            for (int i = (int)storedMessages.size() - 1; i >= 0; --i) {
                if (storedMessages[i].fragmented && storedMessages[i].fragmentGroupId == message.ackFor) {
                    storedMessages.erase(storedMessages.begin() + i);
                }
            }
            log("[FRAG][DONE] custodian copy closed | group=" + shortId(message.ackFor) +
                (matched ? " | records=cleared" : " | no-local-record"));
            // Do not return here. If this completion reached the last custodian,
            // the common ACK recovery path below will rebuild a route to the true
            // original sender using the learned topology.
        }

        for (int i = 0; i < (int)sentMessages.size(); ++i) {
            Message& original = sentMessages[i];
            if (original.messageId != message.ackFor) continue;

            if (original.fragmented) {
                FragmentSendSession* session = findFragmentSession(original.fragmentGroupId);

                // Forwarded/custodian fragments do not own a FragmentSendSession.
                // Normal ACK is still sufficient to release that sent copy.
                if (session == nullptr) {
                    original.acknowledged = true;
                    if (original.fragmentIndex + 1 == original.fragmentCount) {
                        original.status = "WAITING_FRAG_DONE";
                        original.lastSentAt = millis();
                        setUiNetworkStatus("FRAG ACK", original.receiver, routePathText(original.route),
                                       "FINAL ACK | WAIT DONE", 3500UL);
                    log("[FRAG][ACK] final forwarded fragment ACKed | waiting for FRAG_DONE | id=" +
                            shortId(original.messageId));
                    } else {
                        original.status = "DELIVERED";
                        updateSentHistoryStatus(original, "DELIVERED");
                        setUiNetworkStatus("FRAG ACK", original.receiver, routePathText(original.route),
                                           "FRAG " + String((unsigned long)(original.fragmentIndex + 1)) + "/" +
                                           String((unsigned long)original.fragmentCount), 3000UL);
                        log("[FRAG][ACK] forwarded fragment delivered | id=" + shortId(original.messageId));
                    }
                    if (activeFragmentTxMessageId == original.messageId) activeFragmentTxMessageId = "";
                    for (int q = (int)messageQueue.size() - 1; q >= 0; --q) {
                        if (messageQueue[q].messageId == original.messageId &&
                            messageQueue[q].messageType == "DATA") {
                            messageQueue.erase(messageQueue.begin() + q);
                        }
                    }
                    const String releasedReceiver = original.receiver;
                    if (original.fragmentIndex + 1 < original.fragmentCount) {
                        sentMessages.erase(sentMessages.begin() + i);
                        if (hasLiveNeighbor(releasedReceiver)) {
                            releaseStoredForReachableNeighbor(releasedReceiver);
                        }
                    }
                    return;
                }

                // Validate the ACK against the active fragment BEFORE changing
                // that fragment's delivery state.
                if (!session->waitingForFragmentAck ||
                    session->activeFragmentMessageId != original.messageId ||
                    session->activeFragmentIndex != original.fragmentIndex) {
                    log("[FRAG][ACK] stale ignored | id=" + shortId(message.ackFor) +
                        " | group=" + shortId(original.fragmentGroupId));
                    return;
                }

                original.acknowledged = true;
                clearOutgoingLinkFailure(original.nextHop);
                original.status = "DELIVERED";
                updateSentHistoryStatus(original, "DELIVERED");
                for (int q = (int)messageQueue.size() - 1; q >= 0; --q) {
                    if (messageQueue[q].messageId == original.messageId && messageQueue[q].messageType == "DATA")
                        messageQueue.erase(messageQueue.begin() + q);
                }

                session->waitingForFragmentAck = false;
                session->activeFragmentMessageId = original.messageId;
                session->activeFragmentIndex = original.fragmentIndex;

                if (original.fragmentIndex + 1 < original.fragmentCount) {
                    const uint16_t nextIndex = original.fragmentIndex + 1;
                    if (nextIndex <= session->nextIndex) {
                        log("[FRAG][ACK] no advance | group=" + shortId(session->groupId));
                        return;
                    }

                    session->nextIndex = nextIndex;
                    session->waitingForCompletion = false;
                    session->waitingForStoredFragment = false;
                    session->nextFragmentNotBefore = millis() + FRAGMENT_GUARD_MS;
                    setUiNetworkStatus("FRAG ACK", original.receiver, routePathText(original.route),
                                       "FRAG " + String((unsigned long)(original.fragmentIndex + 1)) + "/" +
                                       String((unsigned long)original.fragmentCount) + " | NEXT 350ms", 3000UL);
                    const unsigned long ackNumber = (unsigned long)original.fragmentIndex + 1UL;
                    if (ackNumber == 1UL || ackNumber == original.fragmentCount || (ackNumber % 5UL) == 0UL) {
                        log("[FRAG][ACK] " + String(ackNumber) + "/" +
                            String(original.fragmentCount) + " | next in 350 ms");
                    }
                    return;
                }

                // Final fragment: keep waiting for explicit end-to-end reassembly.
                original.acknowledged = false;
                original.status = "WAITING_FRAG_DONE";
                session->waitingForCompletion = true;
                session->waitingForStoredFragment = false;
                session->nextFragmentNotBefore = millis() + FRAGMENT_GUARD_MS;
                setUiNetworkStatus("FRAG ACK", original.receiver, routePathText(original.route),
                                   "FINAL ACK | WAIT DONE", 4000UL);
                log("[FRAG][ACK] final fragment ACKed | waiting for FRAG_DONE | group=" +
                    shortId(session->groupId));
                return;
            }

            original.acknowledged = true;
            clearOutgoingLinkFailure(original.nextHop);
            original.status = "DELIVERED";
            updateSentHistoryStatus(original, "DELIVERED");
            for (int q = (int)messageQueue.size() - 1; q >= 0; --q) {
                if (messageQueue[q].messageId == original.messageId && messageQueue[q].messageType == "DATA")
                    messageQueue.erase(messageQueue.begin() + q);
            }
            setUiNetworkStatus("COMPLETE", original.receiver, routePathText(original.route),
                               "ACK OK | RETRIES:" + String((unsigned long)original.retryCount), 6000UL);
            log("[ACK] delivery confirmed | id=" + shortId(original.messageId) +
                " | retries=" + String(original.retryCount));
            return;
        }

        return;
    }

    int myIndex = routeIndex(message.route, nodeId);
    if (myIndex < 0) return;

    // Custody changes the forward path. The final destination may therefore have
    // sent its ACK/FRAG_DONE only as far as the last custodian. Recover the rest
    // from the current node using the distributed topology and the real receiver.
    if (myIndex == (int)message.route.size() - 1 && message.receiver != nodeId) {
        std::vector<String> returnRoute;
        int returnCost = 0;
        bool haveReturnRoute = buildReturnRoute(message.route, message.receiver, returnRoute);
        if (!haveReturnRoute) {
            haveReturnRoute = findTopologyRoute(message.receiver, returnRoute, returnCost);
        }
        if (haveReturnRoute && returnRoute.size() >= 2 &&
            hasLiveNeighbor(returnRoute[1]) && !routeContains(returnRoute, message.sender)) {
            const std::vector<String> mergedReturn = composeRouteViaCurrent(message.route, returnRoute);
            if (mergedReturn.empty() && !isSafeRouteReplacement(message.route, returnRoute)) {
                log("[ACK][HOLD] rebuilt return route would re-enter travelled prefix | type=" + message.messageType);
                return;
            }
            const std::vector<String> finalReturn = mergedReturn.empty() ? returnRoute : mergedReturn;
            const int currentReturnIndex = routeIndex(finalReturn, nodeId);
            if (currentReturnIndex < 0 || currentReturnIndex + 1 >= (int)finalReturn.size()) {
                log("[ACK][HOLD] rebuilt route invalid at current node | type=" + message.messageType);
                return;
            }
            message.route = finalReturn;
            message.nextHop = finalReturn[(size_t)currentReturnIndex + 1];
            message.lastHop = nodeId;
            message.ttl = message.initialTtl > 0 ? message.initialTtl : 5;
            message.hopCount = 0;
            log("[ACK][RECOVER] return path rebuilt | type=" + message.messageType +
                " | to=" + shortId(message.receiver) +
                " | hops=" + String((unsigned long)(finalReturn.size() - 1)) +
                " | cost=" + String(returnCost));
            queueControlTx(message, fragmentTrafficActive() ? CONTROL_TX_QUIET_DELAY_MS : 0);
        } else {
            log("[ACK][HOLD] return path unavailable | type=" + message.messageType +
                " | to=" + shortId(message.receiver));
        }
        return;
    }

    if (myIndex <= 0) return;

    // ACK/SEEN_ACK/SEEN_CONFIRM routes travel from the destination/receiver
    // back toward the original sender. A stale nextHop must not strand a
    // control packet at an intermediate relay; rebuild a route from the
    // current node toward the final receiver when necessary.
    if (message.nextHop != nodeId && message.nextHop.length()) return;
    if (message.ttl <= 1) return;

    String expectedNextHop = (myIndex + 1 < (int)message.route.size())
                                 ? message.route[(size_t)(myIndex + 1)]
                                 : "";
    const bool expectedHopUsable = expectedNextHop.length() > 0 &&
                                   hasLiveNeighbor(expectedNextHop) &&
                                   !isOutgoingLinkBlocked(expectedNextHop);

    if (!expectedHopUsable) {
        std::vector<String> alternateRoute;
        int alternateCost = 0;
        if (findTopologyRoute(message.receiver, alternateRoute, alternateCost) &&
            alternateRoute.size() >= 2 && alternateRoute.front() == nodeId &&
            alternateRoute.back() == message.receiver &&
            !routeContains(alternateRoute, message.sender) &&
            hasLiveNeighbor(alternateRoute[1]) &&
            !isOutgoingLinkBlocked(alternateRoute[1])) {
            const std::vector<String> mergedRoute = composeRouteViaCurrent(message.route, alternateRoute);
            if (mergedRoute.empty() && !isSafeRouteReplacement(message.route, alternateRoute)) {
                log("[ACK][HOLD] alternate route would re-enter travelled prefix | type=" + message.messageType);
                return;
            }
            const std::vector<String> finalRoute = mergedRoute.empty() ? alternateRoute : mergedRoute;
            const int currentRouteIndex = routeIndex(finalRoute, nodeId);
            if (currentRouteIndex < 0 || currentRouteIndex + 1 >= (int)finalRoute.size()) {
                log("[ACK][HOLD] alternate route invalid at current node | type=" + message.messageType);
                return;
            }
            message.route = finalRoute;
            message.nextHop = finalRoute[(size_t)currentRouteIndex + 1];
            message.lastHop = nodeId;
            message.hopCount = 0;
            const int controlTtl = std::min((int)MAX_ROUTE_NODES,
                                             std::max(5, (int)alternateRoute.size() + 2));
            message.initialTtl = controlTtl;
            message.ttl = controlTtl;
            queueControlTx(message, fragmentTrafficActive() ? CONTROL_TX_QUIET_DELAY_MS : 0);
            log("[ACK][REROUTE] control=" + message.messageType +
                " | to=" + shortId(message.receiver) +
                " | next=" + shortId(message.nextHop) +
                " | hops=" + String((unsigned long)(finalRoute.size() - 1)));
        } else {
            log("[ACK][HOLD] next hop unavailable | type=" + message.messageType +
                " | expected=" + shortId(expectedNextHop) +
                " | to=" + shortId(message.receiver));
        }
        return;
    }

    message.nextHop = expectedNextHop;
    message.ttl--;
    message.hopCount++;
    message.lastHop = nodeId;

    queueControlTx(message, fragmentTrafficActive() ? CONTROL_TX_QUIET_DELAY_MS : 0);
}

void Node::handleBroadcastFragment(Message message) {
    if (hasProcessedMessage(message.messageId)) {
        Serial.println("[BCAST][FRAG][DROP] duplicate | id=" + shortId(message.messageId));
        return;
    }
    if (message.ttl <= 0) {
        Serial.println("[BCAST][FRAG][DROP] ttl=0 | id=" + shortId(message.messageId));
        return;
    }
    if (millis() - message.createdAt > messageTimeout(message)) {
        Serial.println("[BCAST][FRAG][DROP] expired | id=" + shortId(message.messageId));
        return;
    }
    if (routeContains(message.visited, nodeId)) {
        Serial.println("[BCAST][FRAG][DROP] visited-self | id=" + shortId(message.messageId));
        return;
    }
    if (message.fragmentCount == 0 ||
        message.fragmentCount > MAX_FRAGMENT_COUNT ||
        message.fragmentIndex >= message.fragmentCount ||
        message.fragmentGroupId.length() == 0) {
        Serial.println("[BCAST][FRAG][DROP] invalid fragment metadata");
        return;
    }

    message.visited.push_back(nodeId);
    message.broadcastReceivedCount++;

    ReassemblyBuffer* buffer = findReassemblyBuffer(message.fragmentGroupId, message.sender);
    if (buffer == nullptr) {
        cleanupReassemblyBuffers();
        if (reassemblyBuffers.size() >= MAX_REASSEMBLY_BUFFERS) {
            log("[REASM][FULL] active broadcast buffers full; fragment NOT ACKed | group=" +
                shortId(message.fragmentGroupId));
            return;
        }

        ReassemblyBuffer created;
        created.groupId = message.fragmentGroupId;
        created.sender = message.sender;
        created.receiver = "";
        created.priority = normalizePriority(message.priority);
        created.initialTtl = message.initialTtl;
        created.createdAt = message.createdAt;
        created.lastUpdatedAt = millis();
        created.fragmentCount = message.fragmentCount;
        created.receivedCount = 0;
        created.fragments.resize(message.fragmentCount);
        created.received.assign(message.fragmentCount, false);
        created.route.clear();
        created.hopCount = message.hopCount;
        created.complete = false;
        created.completionPending = false;
        created.completionNotBefore = 0;
        reassemblyBuffers.push_back(created);
        buffer = &reassemblyBuffers.back();
    }

    if (buffer->fragmentCount != message.fragmentCount ||
        message.fragmentIndex >= buffer->fragmentCount) {
        log("[BCAST][FRAG] metadata mismatch; group=" + shortId(message.fragmentGroupId));
        return;
    }

    buffer->lastUpdatedAt = millis();
    if (message.hopCount > buffer->hopCount) buffer->hopCount = message.hopCount;

    if (!buffer->received[message.fragmentIndex]) {
        size_t currentBytes = 0;
        for (uint16_t i = 0; i < buffer->fragmentCount; ++i) {
            if (buffer->received[i]) currentBytes += buffer->fragments[i].length();
        }

        if (currentBytes + message.content.length() > MAX_REASSEMBLED_CONTENT_BYTES) {
            log("[BCAST][FRAG] reassembly content limit exceeded; dropping group=" +
                shortId(message.fragmentGroupId));
            return;
        }

        buffer->fragments[message.fragmentIndex] = message.content;
        buffer->received[message.fragmentIndex] = true;
        ++buffer->receivedCount;
        addProcessedMessage(message.messageId);

        const unsigned long fragmentNumber = (unsigned long)message.fragmentIndex + 1UL;
        if (fragmentNumber == 1UL || fragmentNumber == buffer->fragmentCount || (fragmentNumber % 5UL) == 0UL) {
            log("[BCAST][FRAG][RX] " +
                String(fragmentNumber) + "/" +
                String(buffer->fragmentCount) +
                " | from=" + shortId(message.sender));
        }
    }

    if (!buffer->complete && buffer->receivedCount == buffer->fragmentCount) {
        String combined;
        for (uint16_t i = 0; i < buffer->fragmentCount; ++i) {
            combined += buffer->fragments[i];
        }

        Message complete;
        complete.messageId = buffer->groupId;
        complete.sender = buffer->sender;
        complete.receiver = "";
        complete.nextHop = "";
        complete.lastHop = nodeId;
        complete.content = combined;
        complete.priority = buffer->priority;
        complete.initialTtl = buffer->initialTtl;
        complete.ttl = message.ttl;
        complete.hopCount = buffer->hopCount;
        complete.status = "DELIVERED";
        complete.acknowledged = true;
        complete.fragmented = false;
        complete.fragmentGroupId = "";
        complete.fragmentIndex = 0;
        complete.fragmentCount = 1;
        complete.messageType = "BROADCAST";
        complete.createdAt = buffer->createdAt;
        complete.broadcastReceivedCount = message.broadcastReceivedCount;

        buffer->complete = true;

        setUiNetworkStatus(
            "BCAST RX",
            "ALL NODES",
            "FRAG " + String((unsigned long)buffer->fragmentCount) + "/" +
                String((unsigned long)buffer->fragmentCount),
            "FROM:" + shortId(message.sender) +
                " TTL:" + String(message.ttl),
            3500UL
        );

        Serial.println();
        Serial.println("[BCAST][FRAG][COMPLETE] " + shortId(message.sender) +
                       " -> " + shortId(nodeId) +
                       " | fragments=" + String((unsigned long)buffer->fragmentCount) +
                       " | bytes=" + String((unsigned long)combined.length()));

        Serial.println("          size=" + String((unsigned long)complete.content.length()) + " bytes");
        Serial.println("          content=" + invalidPacketPreview(complete.content, 120) +
                       (complete.content.length() > 120 ? " ...[truncated]" : ""));
        startReceiverAlert(complete);

        uiMode = UI_MESSAGE_VIEW;
        uiMessageViewActive = display.isReady();
        uiMenuActive = false;
        uiMessagePage = 0;
        uiMessagePageCount = display.messagePageCount(complete.content);
        if (uiMessagePageCount == 0) uiMessagePageCount = 1;
        uiMessageViewStartedAt = millis();
        uiMessageNextPageAt = uiMessageViewStartedAt + messagePageIntervalMs();
        if (uiMessageViewActive) {
            Serial.println("[UI][MSG] fragmented broadcast viewer opened | pages=" +
                           String((unsigned long)uiMessagePageCount));
            renderUiMessagePage();
        }
    }

    // Broadcast fragmentation is best-effort exactly like ordinary broadcasts:
    // every fragment follows TTL/visited suppression, with no per-node ACK storm.
    message.ttl--;
    message.hopCount++;
    message.lastHop = nodeId;

    if (message.ttl > 0) {
        const unsigned long forwardDelay = (unsigned long)random(90, 260);
        scheduleBroadcastForward(message, forwardDelay);
    }
}

void Node::handleBroadcast(Message message) {
    if (message.fragmented) {
        handleBroadcastFragment(message);
        return;
    }

    // A new incoming message takes priority over an older human-facing notice.
    uiNoticeActive = false;
    if (hasProcessedMessage(message.messageId)) {
        Serial.println("[BCAST][DROP] duplicate | id=" + shortId(message.messageId));
        return;
    }
    if (message.ttl <= 0) {
        Serial.println("[BCAST][DROP] ttl=0 | id=" + shortId(message.messageId));
        return;
    }
    if (millis() - message.createdAt > messageTimeout(message)) {
        Serial.println("[BCAST][DROP] expired | id=" + shortId(message.messageId));
        return;
    }
    if (routeContains(message.visited, nodeId)) {
        Serial.println("[BCAST][DROP] visited-self | id=" + shortId(message.messageId));
        return;
    }

    addProcessedMessage(message.messageId);
    message.visited.push_back(nodeId);
    message.broadcastReceivedCount++;

    setUiNetworkStatus(
        "BCAST RX",
        "ALL NODES",
        "HOP:" + String((unsigned long)message.hopCount),
        "FROM:" + shortId(message.sender) + " TTL:" + String(message.ttl),
        3500UL
    );

    Serial.println();
    Serial.println("[BCAST][RX] " + shortId(message.sender) +
                   " -> " + shortId(nodeId) +
                   " | p=" + message.priority +
                   " | hops=" + String(message.hopCount) +
                   " | ttl=" + String(message.ttl));
    Serial.println("          size=" + String((unsigned long)message.content.length()) + " bytes");
    Serial.println("          content=" + invalidPacketPreview(message.content, 120) +
                   (message.content.length() > 120 ? " ...[truncated]" : ""));

    startReceiverAlert(message);

    // Broadcasts participate in the same OLED message viewer as unicast
    // delivery. The full logical text is held by the existing alertMessage;
    // no second message copy is allocated for the display.
    uiReturnToMessageAfterTarget = false;
    uiMode = UI_MESSAGE_VIEW;
    uiMessageViewActive = display.isReady();
    uiMenuActive = false;
    uiMessagePage = 0;
    uiMessagePageCount = display.messagePageCount(message.content);
    if (uiMessagePageCount == 0) uiMessagePageCount = 1;
    uiMessageViewStartedAt = millis();
    uiMessageNextPageAt = uiMessageViewStartedAt + messagePageIntervalMs();
    if (uiMessageViewActive) {
        Serial.println("[UI][MSG] broadcast viewer opened | pages=" + String((unsigned long)uiMessagePageCount));
        renderUiMessagePage();
    }

    message.ttl--;
    message.hopCount++;
    message.lastHop = nodeId;

    if (message.ttl > 0) {
        setUiNetworkStatus(
            "BCAST FWD",
            "ALL NODES",
            "TTL:" + String(message.ttl),
            "NEXT HOP: ANY",
            2500UL
        );
        const unsigned long forwardDelay = (unsigned long)random(90, 260);
        Serial.println("[BCAST][FWD] ttl=" + String(message.ttl) +
                       " | hop=" + String((unsigned long)message.hopCount) +
                       " | delay=" + String(forwardDelay) + "ms");
        scheduleBroadcastForward(message, forwardDelay);
    } else {
        Serial.println("[BCAST][DONE] TTL reached zero at " + shortId(nodeId));
    }
}

bool Node::enqueuePriority(Message message) {
    // Never queue multiple copies of the same transport packet. Retry scheduling
    // and route restoration can both attempt to enqueue the same packet.
    for (Message& queued : messageQueue) {
        if (queued.messageId == message.messageId && queued.messageType == message.messageType) {
            if (message.retryCount > queued.retryCount) queued.retryCount = message.retryCount;
            return true;
        }
    }

    if (messageQueue.size() >= MAX_QUEUE) {
        // Drop the lowest-priority queued packet to make room for more urgent traffic.
        int worst = 0;
        for (int i = 1; i < (int)messageQueue.size(); ++i) {
            if (priorityValue(messageQueue[i].priority) < priorityValue(messageQueue[worst].priority)) {
                worst = i;
            }
        }

        if (priorityValue(message.priority) <= priorityValue(messageQueue[worst].priority)) {
            log("queue full; dropping " + message.messageId);
            return false;
        }

        messageQueue.erase(messageQueue.begin() + worst);
    }

    messageQueue.push_back(message);
    return true;
}

bool Node::getNextMessage(Message& selected) {
    if (messageQueue.empty()) return false;

    int best = 0;
    for (int i = 1; i < (int)messageQueue.size(); ++i) {
        int currentPriority = priorityValue(messageQueue[i].priority);
        int bestPriority = priorityValue(messageQueue[best].priority);

        if (currentPriority > bestPriority) {
            best = i;
        } else if (currentPriority == bestPriority &&
                   messageQueue[i].createdAt < messageQueue[best].createdAt) {
            best = i;
        }
    }

    selected = messageQueue[best];
    messageQueue.erase(messageQueue.begin() + best);
    return true;
}

void Node::processQueue() {
    Message message;
    if (!getNextMessage(message)) return;

    // If a queued transport packet cannot be re-enqueued because the TX queue
    // is full, first release its local sent-transport record. Otherwise the
    // same logical packet would exist both as a stored/pending copy and as a
    // stale in-flight record that can later retransmit it again.
    auto preserveAfterQueueFailure = [&](Message failed) {
        for (int i = (int)sentMessages.size() - 1; i >= 0; --i) {
            if (sentMessages[i].messageId == failed.messageId) {
                sentMessages.erase(sentMessages.begin() + i);
                break;
            }
        }
        failed.status = "STORED";
        failed.retrySameHop = false;
        failed.nextHop = "";
        rerouteOrStore(failed);
    };

    const unsigned long now = millis();
    if (message.createdAt == 0 || now - message.createdAt > messageTimeout(message)) {
        log("expired queued message: " + shortId(message.messageId));
        if (message.fragmented && activeFragmentTxMessageId == message.messageId) {
            activeFragmentTxMessageId = "";
        }
        return;
    }

    // A receiver-side quiet window protects fragment ACK timing from ordinary
    // application/control transmissions heard nearby. The queued packet remains
    // intact and will be retried by the normal priority scheduler after quiet.
    if (radioBackgroundTxQuiet()) {
        if (!enqueuePriority(message)) preserveAfterQueueFailure(message);
        return;
    }

    // One LoRa radio gets one active fragmented transport at a time. This is a
    // real transmission lane, not merely a UI flag: it prevents different
    // fragmented messages/custody fragments from competing for the same radio
    // while one fragment is waiting for its ACK or completion.
    if (message.fragmented) {
        if (activeFragmentTxMessageId.length() &&
            activeFragmentTxMessageId != message.messageId) {
            if (!enqueuePriority(message)) preserveAfterQueueFailure(message);
            return;
        }
        activeFragmentTxMessageId = message.messageId;

        if (lastFragmentTxAt != 0 &&
            (unsigned long)(now - lastFragmentTxAt) < FRAGMENT_GUARD_MS) {
            if (!enqueuePriority(message)) preserveAfterQueueFailure(message);
            return;
        }
    } else if (fragmentTrafficActive()) {
        // Never inject ordinary application traffic into an active fragment
        // exchange. It waits until the fragment lane is free. This is one of
        // the main protections against avoidable ACK collisions.
        if (!enqueuePriority(message)) preserveAfterQueueFailure(message);
        return;
    }

    if (message.receiver == nodeId) {
        setUiNetworkStatus(
            "DELIVERING",
            nodeId,
            routePathText(message.route),
            message.fragmented
                ? (String("FRAG ") + String((unsigned long)(message.fragmentIndex + 1)) + "/" +
                   String((unsigned long)message.fragmentCount))
                : "DESTINATION",
            3500UL
        );
        if (message.fragmented) handleFragmentAtDestination(message);
        else deliverMessage(message);
        return;
    }

    forwardMessage(message);
}

bool Node::queueReadyMessage(Message& message) {
    Message working = message;
    if (working.receiver.length() == 0 || working.receiver == nodeId) return false;

    working.priority = normalizePriority(working.priority);
    if (working.route.empty()) return false;
    if (!prepareNextHop(working)) return false;

    String encoded = messageToPacket(working);

    // Fragmented packets were sized against the wire encoder when their session
    // was created. Re-check here because a restored/rerouted path can change the
    // route metadata. Refuse an oversized packet instead of letting LoRa reject it.
    if (working.fragmented) {
        if (encoded.length() == 0 || encoded.length() > SENTINELNET_MAX_WIRE_BYTES) {
            log("[FRAG][SIZE] packet no longer fits route | id=" + shortId(working.messageId) +
                " | bytes=" + String(encoded.length()));
            return false;
        }
    } else if (encoded.length() == 0 || encoded.length() > SENTINELNET_MAX_WIRE_BYTES) {
        const bool started = startFragmentSession(working);
        if (!started) message.status = working.status;
        return started;
    }

    if (!enqueuePriority(working)) {
        log("queue rejected packet | id=" + shortId(working.messageId));
        return false;
    }

    // A stored/retried fragment reuses its transport ID. Replace its old sent
    // record instead of appending a second record that could later confuse ACK
    // matching and consume the bounded sent-cache.
    for (Message& sent : sentMessages) {
        // messageId identifies the transport record. The type may legitimately
        // change DATA <-> CUSTODY during rerouting, so matching on type would
        // create duplicate cache entries and waste heap.
        if (sent.messageId == working.messageId) {
            sent = working;
            return true;
        }
    }

    if (sentMessages.size() >= MAX_SENT) sentMessages.erase(sentMessages.begin());
    sentMessages.push_back(working);
    return true;
}

bool Node::buildFragmentContents(const Message& message, std::vector<String>& parts) {
    parts.clear();
    if (message.content.length() == 0) {
        parts.push_back("");
        return true;
    }

    // Find a fixed point for the actual fragment count. The encoded packet needs
    // space for fragmentIndex/fragmentCount, so probing with 128 every time was
    // unnecessarily conservative and made large messages use more fragments
    // than necessary. Start with the smallest possible count and converge.
    size_t estimatedCount = 1;

    for (int iteration = 0; iteration < 8; ++iteration) {
        std::vector<String> candidateParts;
        const size_t totalCodepoints = utf8CodepointCount(message.content);
        size_t offset = 0;
        bool impossible = false;

        while (offset < totalCodepoints) {
            size_t remaining = totalCodepoints - offset;
            size_t high = remaining < 256 ? remaining : 256;
            size_t low = 1;
            size_t best = 0;

            while (low <= high) {
                size_t mid = low + (high - low) / 2;
                String candidate = utf8CodepointSlice(message.content, offset, mid);
                Message probe = message;
                probe.fragmented = true;
                probe.messageId = "FRG-00000000000000000000-127";
                probe.fragmentGroupId = message.messageId;
                probe.fragmentIndex = (uint16_t)(estimatedCount > 0 ? estimatedCount - 1 : 0);
                probe.fragmentCount = (uint16_t)estimatedCount;
                probe.content = candidate;
                String encoded = messageToPacket(probe);
                if (encoded.length() > 0 && encoded.length() <= SENTINELNET_MAX_WIRE_BYTES) {
                    best = mid;
                    low = mid + 1;
                } else {
                    if (mid == 0) break;
                    high = mid - 1;
                }
            }

            if (best == 0) {
                impossible = true;
                break;
            }

            candidateParts.push_back(utf8CodepointSlice(message.content, offset, best));
            offset += best;
            if (candidateParts.size() > MAX_FRAGMENT_COUNT) {
                impossible = true;
                break;
            }
        }

        if (impossible || candidateParts.empty()) {
            // A one-fragment probe is useful for distinguishing "nothing can fit"
            // from a route-metadata problem. If even that cannot encode, the
            // current route cannot carry the logical message.
            if (estimatedCount != 1) {
                estimatedCount = 1;
                continue;
            }
            return false;
        }

        const size_t actualCount = candidateParts.size();
        parts = candidateParts;
        if (actualCount == estimatedCount) return true;
        estimatedCount = actualCount;
        if (estimatedCount > MAX_FRAGMENT_COUNT) return false;
    }

    return !parts.empty() && parts.size() <= MAX_FRAGMENT_COUNT;
}

bool Node::startFragmentSession(Message& message) {
    if (fragmentSessions.size() >= MAX_FRAGMENT_SESSIONS) {
        log("fragment session capacity reached; storing original message: " + message.messageId);
        rerouteOrStore(message);
        return false;
    }

    for (const FragmentSendSession& existing : fragmentSessions) {
        if (existing.groupId == message.messageId) {
            log("fragment session already exists: " + shortId(message.messageId));
            return true;
        }
    }

    FragmentSendSession session;
    session.groupId = message.messageId;
    session.receiver = message.receiver;
    session.priority = normalizePriority(message.priority);
    session.initialTtl = message.initialTtl;
    session.createdAt = message.createdAt;
    session.route = message.route;
    session.transportType = (message.messageType == "CUSTODY") ? "CUSTODY" :
                            ((message.messageType == "BROADCAST") ? "BROADCAST" : "DATA");
    session.broadcast = (message.messageType == "BROADCAST" && message.receiver.length() == 0);
    session.nextIndex = 0;
    session.fragmentCount = 0;
    session.activeFragmentIndex = 0;
    session.activeFragmentMessageId = "";
    session.waitingForFragmentAck = false;
    session.waitingForStoredFragment = false;
    session.waitingForCompletion = false;
    session.nextFragmentNotBefore = 0;
    session.maximumRetries = message.maximumRetries < 8 ? 8 : message.maximumRetries;

    if (!buildFragmentContents(message, session.contents)) {
        // Distinguish a truly impossible logical payload from a route whose
        // metadata consumed too much of the 255-byte packet budget. A compact
        // no-route probe tells us which case we have.
        Message compact = message;
        compact.route.clear();
        compact.visited.clear();
        compact.nextHop = "";
        std::vector<String> compactParts;
        const bool payloadCanFragment = buildFragmentContents(compact, compactParts) &&
                                        compactParts.size() <= MAX_FRAGMENT_COUNT;

        if (!payloadCanFragment) {
            message.status = "FAILED";
            setUiNetworkStatus(
                "FAILED",
                message.receiver,
                "",
                "MESSAGE TOO LARGE FOR WIRE",
                5000UL
            );
            log("[FRAG][DROP] logical payload cannot fit configured wire/fragments | id=" +
                shortId(message.messageId));
            return false;
        }

        // The message itself is valid, but this particular route carries too
        // much metadata to leave room for a fragment. Store the clean logical
        // message and wait for a shorter route instead of retrying the same
        // encoding failure every maintenance tick.
        message.status = "FRAG_WAIT_ROUTE";
        log("[FRAG][HOLD] route metadata too large; waiting for shorter route | id=" +
            shortId(message.messageId));
        rerouteOrStore(message);
        return false;
    }

    if (session.contents.size() > MAX_FRAGMENT_COUNT) {
        message.status = "FAILED";
        setUiNetworkStatus(
            "FAILED",
            message.receiver,
            "",
            "TOO MANY FRAGMENTS",
            5000UL
        );
        log("[FRAG][DROP] fragment count exceeds configured maximum (" +
            String(MAX_FRAGMENT_COUNT) + ") | id=" + shortId(message.messageId));
        return false;
    }

    session.fragmentCount = (uint16_t)session.contents.size();
    fragmentSessions.push_back(session);
    FragmentSendSession& stored = fragmentSessions.back();

    Serial.println();
    Serial.println("[FRAG][START] group=" + shortId(stored.groupId) +
                   " | dest=" + (stored.broadcast ? "ALL NODES" : shortId(stored.receiver)) +
                   " | count=" + String(stored.fragmentCount) +
                   " | p=" + stored.priority +
                   " | transport=" + stored.transportType +
                   (stored.broadcast ? " | mode=BCAST" : ""));

    if (!queueNextFragment(stored)) {
        const String groupId = stored.groupId;
        finishFragmentSession(groupId);
        // No transport record remains after the session is discarded, so preserve
        // the original logical message through the normal bounded custody/store
        // path instead of silently losing it when the TX queue is full.
        message.status = "STORED";
        message.retrySameHop = false;
        message.nextHop = "";
        rerouteOrStore(message);
        log("[FRAG][START] initial fragment queue failed; logical message preserved | group=" +
             shortId(groupId));
        return false;
    }

    return true;
}

bool Node::queueNextFragment(FragmentSendSession& session) {
    if (session.nextIndex >= session.fragmentCount) return false;
    if (session.waitingForCompletion) return false;
    if (session.waitingForFragmentAck) return false;
    if (session.waitingForStoredFragment) return false;

    if (activeFragmentTxMessageId.length() &&
        session.activeFragmentMessageId != activeFragmentTxMessageId) {
        // Another logical fragment transfer owns this node's single radio TX
        // lane. Keep this session alive; the scheduler will return here once the
        // active fragment is ACKed, stored, or completed.
        return true;
    }

    const unsigned long now = millis();
    if (session.nextFragmentNotBefore != 0 &&
        (long)(now - session.nextFragmentNotBefore) < 0) {
        return false;
    }
    if (radioBackgroundTxQuiet()) {
        session.nextFragmentNotBefore = radioQuietUntil;
        return true;
    }
    session.nextFragmentNotBefore = 0;

    Message fragment;
    fragment.sender = nodeId;
    fragment.receiver = session.broadcast ? "" : session.receiver;
    fragment.nextHop = session.broadcast ? "" : (session.route.size() > 1 ? session.route[1] : "");
    fragment.lastHop = nodeId;
    fragment.content = session.contents[session.nextIndex];
    fragment.route = session.route;
    if (session.broadcast) fragment.visited.push_back(nodeId);
    fragment.priority = session.priority;
    fragment.initialTtl = session.initialTtl;
    fragment.ttl = session.initialTtl;
    fragment.createdAt = session.createdAt;
    fragment.messageType = session.transportType.length() ? session.transportType : "DATA";
    fragment.fragmented = true;
    fragment.fragmentGroupId = session.groupId;
    fragment.fragmentIndex = session.nextIndex;
    fragment.fragmentCount = session.fragmentCount;
    fragment.messageId = generateMessageId(nodeId, session.broadcast ? "BFRG" : "FRG");
    fragment.status = "PENDING";
    fragment.acknowledged = false;
    fragment.maximumRetries = session.maximumRetries;
    fragment.retryCount = 0;
    fragment.retrySameHop = false;

    if (session.broadcast) {
        String encodedBroadcast = messageToPacket(fragment);
        if (encodedBroadcast.length() == 0 || encodedBroadcast.length() > SENTINELNET_MAX_WIRE_BYTES) {
            log("broadcast fragment encoding rejected | index=" + String(fragment.fragmentIndex) +
                " | bytes=" + String(encodedBroadcast.length()));
            return false;
        }

        broadcastPacket(fragment);
        activeFragmentTxMessageId = fragment.messageId;
        session.activeFragmentIndex = fragment.fragmentIndex;
        session.activeFragmentMessageId = fragment.messageId;
        session.waitingForFragmentAck = false;
        session.waitingForStoredFragment = false;
        session.waitingForCompletion = false;
        session.nextIndex = (uint16_t)(fragment.fragmentIndex + 1);
        session.nextFragmentNotBefore = millis() + FRAGMENT_GUARD_MS;

        setUiNetworkStatus(
            "BCAST FRAG",
            "ALL NODES",
            "",
            "FRAG " + String((unsigned long)(fragment.fragmentIndex + 1)) + "/" +
            String((unsigned long)fragment.fragmentCount),
            3500UL
        );
        log("queued broadcast fragment " + String(fragment.fragmentIndex + 1) + "/" +
            String(fragment.fragmentCount) + " | group=" + shortId(session.groupId));
        return true;
    }

    if (!prepareNextHop(fragment)) {
        fragment.status = "STORED";
        session.activeFragmentIndex = fragment.fragmentIndex;
        session.activeFragmentMessageId = fragment.messageId;
        session.waitingForFragmentAck = false;
        session.waitingForStoredFragment = true;
        session.nextFragmentNotBefore = millis() + FRAGMENT_GUARD_MS;
        rerouteOrStore(fragment);
        return true;
    }

    String encoded = messageToPacket(fragment);
    if (encoded.length() == 0 || encoded.length() > SENTINELNET_MAX_WIRE_BYTES) {
        // The route may have grown since the fragment planner ran. Never kill the
        // logical session on this transient condition: preserve this exact
        // fragment and let store/reroute find a shorter viable path.
        log("[FRAG][HOLD] route metadata no longer fits | index=" + String(fragment.fragmentIndex) +
            " | bytes=" + String(encoded.length()) + " | storing exact fragment");
        fragment.status = "FRAG_WAIT_ROUTE";
        session.activeFragmentIndex = fragment.fragmentIndex;
        session.activeFragmentMessageId = fragment.messageId;
        session.waitingForFragmentAck = false;
        session.waitingForStoredFragment = true;
        session.waitingForCompletion = false;
        session.nextFragmentNotBefore = millis() + FRAGMENT_GUARD_MS;
        rerouteOrStore(fragment);
        return true;
    }

    if (!enqueuePriority(fragment)) {
        log("fragment queue rejected | index=" + String(fragment.fragmentIndex) +
            " | group=" + shortId(session.groupId));
        return false;
    }

    if (sentMessages.size() >= MAX_SENT) sentMessages.erase(sentMessages.begin());
    sentMessages.push_back(fragment);
    activeFragmentTxMessageId = fragment.messageId;

    // Strict stop-and-wait state: only this exact transport packet can advance
    // the logical fragment session when its ACK returns.
    session.activeFragmentIndex = fragment.fragmentIndex;
    session.activeFragmentMessageId = fragment.messageId;
    session.waitingForFragmentAck = true;
    session.waitingForStoredFragment = false;

    setUiNetworkStatus(
        "FRAG TX",
        session.receiver,
        routePathText(session.route),
        "FRAG " + String((unsigned long)(fragment.fragmentIndex + 1)) + "/" +
        String((unsigned long)fragment.fragmentCount),
        3500UL
    );

    const unsigned long fragNumber = (unsigned long)fragment.fragmentIndex + 1UL;
    if (fragNumber == 1UL || fragNumber == session.fragmentCount || (fragNumber % 5UL) == 0UL) {
        log("[FRAG][QUEUE] " + String(fragNumber) + "/" + String(session.fragmentCount) +
            " | group=" + shortId(session.groupId));
    }
    return true;
}

void Node::advanceFragmentSessions() {
    const unsigned long now = millis();

    for (int i = (int)fragmentSessions.size() - 1; i >= 0; --i) {
        FragmentSendSession& session = fragmentSessions[(size_t)i];

        if (session.broadcast && session.nextIndex >= session.fragmentCount) {
            String completedGroup = session.groupId;
            log("[BCAST][FRAG][DONE] source transmission complete | group=" + shortId(completedGroup) +
                " | fragments=" + String((unsigned long)session.fragmentCount));
            finishFragmentSession(completedGroup);
            continue;
        }

        if (session.waitingForCompletion ||
            session.waitingForFragmentAck ||
            session.waitingForStoredFragment ||
            session.nextIndex >= session.fragmentCount) {
            continue;
        }

        if (activeFragmentTxMessageId.length() &&
            session.activeFragmentMessageId != activeFragmentTxMessageId) {
            // Another fragment transport owns the one-radio TX lane.
            continue;
        }

        if (session.nextFragmentNotBefore != 0 &&
            (long)(now - session.nextFragmentNotBefore) < 0) {
            continue;
        }

        queueNextFragment(session);
    }
}

Node::FragmentSendSession* Node::findFragmentSession(const String& groupId) {
    for (FragmentSendSession& session : fragmentSessions) {
        if (session.groupId == groupId) return &session;
    }
    return nullptr;
}

void Node::finishFragmentSession(const String& groupId) {
    // Only the session that currently owns the single-radio fragment lane may
    // release it. An unrelated session can expire while another transfer is
    // still active and must not accidentally unlock the radio.
    bool ownsActiveLane = false;
    for (const FragmentSendSession& session : fragmentSessions) {
        if (session.groupId == groupId &&
            session.activeFragmentMessageId.length() &&
            session.activeFragmentMessageId == activeFragmentTxMessageId) {
            ownsActiveLane = true;
            break;
        }
    }
    if (ownsActiveLane) activeFragmentTxMessageId = "";
    // Once a logical message is complete or expired, its individual transport
    // records are no longer needed. Removing them keeps the bounded sent cache
    // focused on active traffic and makes late fragment ACKs harmless.
    for (int i = (int)sentMessages.size() - 1; i >= 0; --i) {
        if (sameFragmentGroup(sentMessages[i], groupId)) {
            sentMessages.erase(sentMessages.begin() + i);
        }
    }

    for (int i = (int)fragmentSessions.size() - 1; i >= 0; --i) {
        if (fragmentSessions[i].groupId != groupId) continue;
        fragmentSessions.erase(fragmentSessions.begin() + i);
    }
}

Node::ReassemblyBuffer* Node::findReassemblyBuffer(const String& groupId, const String& sender) {
    for (ReassemblyBuffer& buffer : reassemblyBuffers) {
        if (buffer.groupId == groupId && buffer.sender == sender) return &buffer;
    }
    return nullptr;
}

void Node::handleFragmentAtDestination(const Message& message) {
    ReassemblyBuffer* buffer = findReassemblyBuffer(message.fragmentGroupId, message.sender);

    if (buffer == nullptr) {
        if (message.fragmentCount == 0 || message.fragmentCount > MAX_FRAGMENT_COUNT) {
            log("fragment count exceeds receiver limit: " + String(message.fragmentCount));
            return;
        }
        // Never evict an active reassembly buffer merely to admit a new logical
        // message. An acknowledged fragment must remain reconstructible until
        // completion; otherwise the sender will never know which earlier fragment
        // was lost from RAM and can advance permanently. Expired buffers are safe
        // to remove, active ones are not.
        cleanupReassemblyBuffers();
        if (reassemblyBuffers.size() >= MAX_REASSEMBLY_BUFFERS) {
            log("[REASM][FULL] active buffers full; fragment NOT ACKed | group=" +
                shortId(message.fragmentGroupId));
            return;
        }

        ReassemblyBuffer created;
        created.groupId = message.fragmentGroupId;
        created.sender = message.sender;
        created.receiver = nodeId;
        created.priority = normalizePriority(message.priority);
        created.initialTtl = message.initialTtl;
        created.createdAt = message.createdAt;
        created.lastUpdatedAt = millis();
        created.fragmentCount = message.fragmentCount;
        created.receivedCount = 0;
        created.fragments.resize(message.fragmentCount);
        created.received.assign(message.fragmentCount, false);
        created.route = message.route;
        created.hopCount = message.hopCount;
        created.complete = false;
        created.completionPending = false;
        created.completionNotBefore = 0;
        reassemblyBuffers.push_back(created);
        buffer = &reassemblyBuffers.back();
    }

    if (buffer->fragmentCount != message.fragmentCount ||
        message.fragmentIndex >= buffer->fragmentCount) {
        log("fragment metadata mismatch; dropping fragment group=" + shortId(message.fragmentGroupId));
        return;
    }

    buffer->lastUpdatedAt = millis();
    if (message.hopCount > buffer->hopCount) buffer->hopCount = message.hopCount;
    if (!message.route.empty()) buffer->route = message.route;

    bool isNewFragment = !buffer->received[message.fragmentIndex];
    if (isNewFragment) {
        // Bound total logical-message storage even when every individual fragment
        // is a valid <=255-byte packet. This prevents an untrusted sender from
        // consuming excessive ESP32 heap with a large fragment set.
        size_t currentBytes = 0;
        for (uint16_t i = 0; i < buffer->fragmentCount; ++i) {
            if (buffer->received[i]) currentBytes += buffer->fragments[i].length();
        }
        if (currentBytes + message.content.length() > MAX_REASSEMBLED_CONTENT_BYTES) {
            log("reassembly content limit exceeded; dropping fragment group=" +
                shortId(message.fragmentGroupId));
            return;
        }

        buffer->fragments[message.fragmentIndex] = message.content;
        buffer->received[message.fragmentIndex] = true;
        ++buffer->receivedCount;
        addProcessedMessage(message.messageId);
        const unsigned long fragmentNumber = (unsigned long)message.fragmentIndex + 1UL;
        if (fragmentNumber == 1UL || fragmentNumber == buffer->fragmentCount || (fragmentNumber % 5UL) == 0UL) {
            log("[FRAG][RX] " + String(fragmentNumber) + "/" +
                String(buffer->fragmentCount) + " | group=" + shortId(buffer->groupId));
        }
    } else {
        log("duplicate fragment ACKed again: " + shortId(message.messageId));
    }

    // ACK every valid fragment after it is in RAM. This makes the sender's
    // retry logic self-healing when an ACK is lost on the return path.
    createAndSendAck(message);

    // If reassembly was already completed, a retransmitted final fragment means
    // the sender probably missed FRAG_DONE. Re-send completion so the logical
    // message can close without delivering it a second time.
    if (buffer->complete) {
        if (message.fragmentIndex + 1 == buffer->fragmentCount) {
            scheduleFragmentCompletion(*buffer);
        }
        return;
    }

    if (buffer->receivedCount != buffer->fragmentCount) return;

    String combined;
    for (uint16_t i = 0; i < buffer->fragmentCount; ++i) combined += buffer->fragments[i];

    Message complete;
    complete.messageId = buffer->groupId;
    complete.sender = buffer->sender;
    complete.receiver = nodeId;
    complete.nextHop = nodeId;
    complete.lastHop = nodeId;
    complete.content = combined;
    complete.route = buffer->route;
    complete.priority = buffer->priority;
    complete.initialTtl = buffer->initialTtl;
    complete.ttl = 0;
    complete.hopCount = buffer->hopCount;
    complete.status = "DELIVERED";
    complete.acknowledged = true;
    complete.fragmented = false;
    complete.fragmentGroupId = "";
    complete.fragmentIndex = 0;
    complete.fragmentCount = 1;
    complete.messageType = "DATA";
    complete.createdAt = buffer->createdAt;

    buffer->complete = true;
    // The final fragment already received its ordinary per-fragment ACK above.
    // Deliver the reassembled logical message without generating a second ACK;
    // FRAG_DONE is the explicit end-to-end completion confirmation.
    deliverMessage(complete, false);
    scheduleFragmentCompletion(*buffer);
}

void Node::scheduleFragmentCompletion(ReassemblyBuffer& buffer) {
    if (!buffer.complete || buffer.completionPending) return;
    buffer.completionPending = true;
    buffer.completionNotBefore = millis() + FRAGMENT_GUARD_MS;
}

void Node::processPendingFragmentCompletions() {
    const unsigned long now = millis();

    for (ReassemblyBuffer& buffer : reassemblyBuffers) {
        if (!buffer.complete || !buffer.completionPending) continue;
        if ((long)(now - buffer.completionNotBefore) < 0) continue;

        const unsigned long timeout =
            buffer.priority == "SOS" ? SOS_MESSAGE_TIMEOUT :
            (buffer.priority == "HIGH" ? HIGH_MESSAGE_TIMEOUT : NORMAL_MESSAGE_TIMEOUT);
        if (buffer.createdAt != 0 && now - buffer.createdAt > timeout) {
            buffer.completionPending = false;
            continue;
        }

        buffer.completionPending = false;
        sendFragmentCompletion(buffer);
        break;
    }
}

void Node::sendFragmentCompletion(const ReassemblyBuffer& buffer) {
    // Non-blocking: the guard interval is handled by the scheduler above.
    Message done(nodeId, buffer.sender, "FRAG_DONE", 5);
    done.messageId = generateMessageId(nodeId, "FDONE");
    done.messageType = "FRAG_DONE";
    done.priority = "NORMAL";
    done.ackFor = buffer.groupId;
    if (!buildReturnRoute(buffer.route, buffer.sender, done.route)) {
        log("[FRAG][DONE][HOLD] return path unavailable | to=" + shortId(buffer.sender));
        return;
    }
    if (done.route.size() > 1) done.nextHop = done.route[1];
    const int doneTtl = std::min((int)MAX_ROUTE_NODES,
                                 std::max(5, (int)done.route.size() + 2));
    done.initialTtl = doneTtl;
    done.ttl = doneTtl;
    done.lastHop = nodeId;
    queueControlTx(done, fragmentTrafficActive() ? CONTROL_TX_QUIET_DELAY_MS : 0);
}

void Node::cleanupReassemblyBuffers() {
    const unsigned long now = millis();
    for (int i = (int)reassemblyBuffers.size() - 1; i >= 0; --i) {
        const String p = normalizePriority(reassemblyBuffers[i].priority);
        unsigned long timeout = NORMAL_MESSAGE_TIMEOUT;
        if (p == "SOS") timeout = SOS_MESSAGE_TIMEOUT;
        else if (p == "HIGH") timeout = HIGH_MESSAGE_TIMEOUT;

        const bool ageExpired = reassemblyBuffers[i].createdAt != 0 &&
                                now - reassemblyBuffers[i].createdAt > timeout;
        const bool quietExpired = now - reassemblyBuffers[i].lastUpdatedAt > timeout;
        if (ageExpired || quietExpired) {
            log("reassembly buffer expired: group=" + shortId(reassemblyBuffers[i].groupId));
            reassemblyBuffers.erase(reassemblyBuffers.begin() + i);
        }
    }
}

void Node::deliverMessage(const Message& message, bool sendAck) {
    // A transport duplicate must never reopen the delivery UI or print a second
    // "From" block.  ACK the duplicate when requested, but keep the user-facing
    // delivery event strictly one-shot for each logical message ID.
    if (message.messageId.length()) {
        for (const String& deliveredId : deliveredMessages) {
            if (deliveredId == message.messageId) {
                if (sendAck) createAndSendAck(message);
                log("[MSG][DUP] delivery suppressed | id=" + shortId(message.messageId));
                return;
            }
        }
    }

    // A newly delivered message takes priority over any older UI notice.
    uiNoticeActive = false;
    deliveredMessages.push_back(message.messageId);
    if (deliveredMessages.size() > 50) deliveredMessages.erase(deliveredMessages.begin());

    Serial.println();
    Serial.println("+------------------------------------------------+");
    Serial.println("|              MESSAGE DELIVERED                 |");
    Serial.println("+------------------------------------------------+");
    Serial.println(" From     : " + shortId(message.sender));
    Serial.println(" To       : " + shortId(nodeId));
    Serial.println(" Priority : " + message.priority);
    Serial.println(" Hops     : " + String(message.hopCount));
    Serial.println(" ID       : " + shortId(message.messageId));
    Serial.println(" Size     : " + String((unsigned long)message.content.length()) + " bytes");
    Serial.println(" Content  : " + invalidPacketPreview(message.content, 120) +
                   (message.content.length() > 120 ? " ...[truncated]" : ""));
    Serial.println("------------------------------------------------");

    setUiNetworkStatus(
        "COMPLETE",
        nodeId,
        routePathText(message.route),
        message.fragmented ? "REASSEMBLED" : "DELIVERED",
        7000UL
    );

    // Level 3 OLED message viewer. The reassembled logical message is shown
    // page-by-page without allocating another full-size message copy.
    uiReturnToMessageAfterTarget = false;
    uiMode = UI_MESSAGE_VIEW;
    uiMessageViewActive = display.isReady();
    uiMenuActive = false;
    uiMessagePage = 0;
    uiMessagePageCount = display.messagePageCount(message.content);
    if (uiMessagePageCount == 0) uiMessagePageCount = 1;
    uiMessageViewStartedAt = millis();
    uiMessageNextPageAt = uiMessageViewStartedAt + messagePageIntervalMs();
    if (uiMessageViewActive) {
        Serial.println("[UI][MSG] viewer opened | pages=" + String((unsigned long)uiMessagePageCount));
        renderUiMessagePage();
    }

    // Alert only at the final destination, not at intermediate relays.
    startReceiverAlert(message);
    if (sendAck) createAndSendAck(message);
}

void Node::startReceiverAlert(const Message& message) {
    // User history is independent from the live alert/expiry state.
    // Recording here covers unicast and broadcast delivery paths uniformly.
    recordReceivedHistory(message);

    const String p = normalizePriority(message.priority);
    alertMessage = message;
    alertStartedAt = millis();
    alertPhaseAt = alertStartedAt;
    alertToneOn = false;

    // Delivery has two independent clocks:
    //   1) message.createdAt = original transport lifetime. This remains the
    //      authoritative timestamp for routing, custody, retries, store-and-forward,
    //      fragmentation, and expiry before the destination accepts the message.
    //   2) alertStartedAt = local receipt time. Once delivery succeeds, the receiver
    //      gets a fresh UI/LED/buzzer lifetime based on the message priority.
    //
    // The transport expiry has already been enforced before deliverMessage() reaches
    // this point. Resetting the local alert clock here prevents a message that spent
    // time in store-and-forward from arriving with only a few seconds of UI/alert life
    // left. It does NOT extend the message's network/store-and-forward lifetime.
    const unsigned long timeout = messageTimeout(message);
    alertDurationMs = timeout;
    alertActive = (timeout > 0);

    // Keep the established priority-specific pulse characteristics. The pulse now
    // lasts for the full local received-message lifetime unless the user marks the
    // message SEEN.
    digitalWrite(SENTINELNET_STATUS_LED_PIN, LOW);
    if (p == "SOS") { alertPulsePeriodMs = 500UL; alertFrequencyHz = 2200; }
    else if (p == "HIGH") { alertPulsePeriodMs = 1400UL; alertFrequencyHz = 1600; }
    else { alertPulsePeriodMs = 3000UL; alertFrequencyHz = 1100; }
    if (!settingsAlertRepeatEnabled) {
        if (settingsBuzzerEnabled) tone(SENTINELNET_BUZZER_PIN, alertFrequencyHz, 350UL);
        if (settingsLedEnabled) digitalWrite(SENTINELNET_STATUS_LED_PIN, HIGH);
        else digitalWrite(SENTINELNET_STATUS_LED_PIN, LOW);
    }
    log("receiver alert started: " + p + " | remaining=" + String((alertDurationMs + 999UL) / 1000UL) +
        "s | SELECT = message actions | MARK SEEN");
}

void Node::updateReceiverAlert() {
    if (!alertActive) return;
    const unsigned long now = millis();
    if (now - alertStartedAt >= alertDurationMs) {
        noTone(SENTINELNET_BUZZER_PIN);
        digitalWrite(SENTINELNET_STATUS_LED_PIN, LOW);
        alertActive = false; alertToneOn = false;
        log("receiver alert timed out; message remains delivered");
        return;
    }

    if (!settingsAlertRepeatEnabled) {
        if (now - alertStartedAt >= 350UL) {
            noTone(SENTINELNET_BUZZER_PIN);
            if (!settingsTestAlertActive) digitalWrite(SENTINELNET_STATUS_LED_PIN, LOW);
            alertToneOn = false;
        }
        return;
    }

    const unsigned long onMs = (alertPulsePeriodMs <= 500UL) ? 220UL : 180UL;
    const unsigned long phase = (now - alertStartedAt) % alertPulsePeriodMs;
    const bool shouldSound = phase < onMs;
    if (shouldSound != alertToneOn) {
        alertToneOn = shouldSound;
        if (shouldSound) {
            if (settingsBuzzerEnabled) tone(SENTINELNET_BUZZER_PIN, alertFrequencyHz);
            else noTone(SENTINELNET_BUZZER_PIN);
            digitalWrite(SENTINELNET_STATUS_LED_PIN, settingsLedEnabled ? HIGH : LOW);
        } else {
            noTone(SENTINELNET_BUZZER_PIN);
            digitalWrite(SENTINELNET_STATUS_LED_PIN, LOW);
        }
    }
}

void Node::acknowledgeCurrentAlert() {
    if (!alertActive) { log("no active receiver alert to acknowledge"); return; }
    const String historyId = alertMessage.fragmentGroupId.length() ? alertMessage.fragmentGroupId : alertMessage.messageId;
    markReceivedHistorySeen(historyId);
    noTone(SENTINELNET_BUZZER_PIN);
    digitalWrite(SENTINELNET_STATUS_LED_PIN, LOW);
    settingsTestAlertActive = false;
    settingsTestAlertUntil = 0;
    alertActive = false; alertToneOn = false;
    uiMessageViewActive = false;
    uiMode = UI_HOME;
    uiReturnToMessageAfterTarget = false;
    uiMessagePage = 0;
    uiMessagePageCount = 1;
    uiMessageNextPageAt = 0;

    Message seen(nodeId, alertMessage.sender, "SEEN", 5);
    seen.messageType = "SEEN_ACK";
    seen.priority = "HIGH";
    seen.ackFor = alertMessage.messageId;

    // SEEN_ACK travels from the current destination back toward the original
    // sender. Store that route in its actual transmit direction (current node
    // -> sender) so retries do not reverse it repeatedly. If the received
    // message did not carry a usable end-to-end path, leave it empty and let
    // processPendingSeenAck() discover one from current topology.
    std::vector<String> seenReturnRoute;
    if (buildReturnRoute(alertMessage.route, alertMessage.sender, seenReturnRoute)) {
        seen.route = seenReturnRoute;
    }
    seen.lastHop = nodeId;

    // Keep the SEEN_ACK as an end-to-end transaction until the original sender
    // confirms receipt. This is deliberately independent from the normal
    // message ACK/retry cache so a manual SEEN action cannot silently disappear
    // at an intermediate relay.
    pendingSeenAck = seen;
    pendingSeenAckActive = true;
    pendingSeenAckCreatedAt = millis();
    pendingSeenAckNextAttemptAt = millis();
    pendingSeenAckAttempts = 0;

    processPendingSeenAck();
    if (pendingSeenAckActive) {
        setUiNotice(
            "MESSAGE SEEN",
            "ALERT STOPPED",
            "SEEN ACK QUEUED",
            "WAITING FOR SENDER",
            UI_SEEN_CONFIRM_DISPLAY_MS
        );
        log("user marked message SEEN; end-to-end SEEN_ACK transaction started | to=" +
            shortId(alertMessage.sender));
    }
}

void Node::processPendingSeenAck() {
    if (!isOnline || !pendingSeenAckActive || pendingSeenAck.messageId.length() == 0) return;

    const unsigned long now = millis();
    if (pendingSeenAckCreatedAt != 0 &&
        now - pendingSeenAckCreatedAt > SEEN_ACK_HOLD_TIMEOUT_MS) {
        log("[SEEN][DROP] end-to-end confirmation timed out | to=" +
            shortId(pendingSeenAck.receiver) + " | attempts=" +
            String((unsigned long)pendingSeenAckAttempts));
        pendingSeenAck = Message();
        pendingSeenAckActive = false;
        pendingSeenAckCreatedAt = 0;
        pendingSeenAckNextAttemptAt = 0;
        pendingSeenAckAttempts = 0;
        return;
    }

    if (pendingSeenAckAttempts >= SEEN_ACK_MAX_ATTEMPTS) {
        log("[SEEN][DROP] retry budget exhausted | to=" +
            shortId(pendingSeenAck.receiver));
        pendingSeenAck = Message();
        pendingSeenAckActive = false;
        pendingSeenAckCreatedAt = 0;
        pendingSeenAckNextAttemptAt = 0;
        pendingSeenAckAttempts = 0;
        return;
    }

    if ((long)(now - pendingSeenAckNextAttemptAt) < 0) return;

    // Do not queue another copy while the same logical SEEN_ACK is already in
    // the control queue. A failed radio transmission is handled by the control
    // queue locally, while this transaction remains responsible for retrying
    // end-to-end if the original sender never confirms it.
    for (const PendingControlTx& pending : pendingControlTx) {
        if (pending.message.messageId == pendingSeenAck.messageId) return;
    }

    std::vector<String> returnRoute = pendingSeenAck.route;
    int routeCost = 0;
    bool haveRoute = returnRoute.size() >= 2 &&
                     returnRoute.front() == nodeId &&
                     returnRoute.back() == pendingSeenAck.receiver &&
                     routeContains(returnRoute, nodeId);
    const bool preservedRouteUsable = haveRoute &&
                                      hasLiveNeighbor(returnRoute[1]) &&
                                      !isOutgoingLinkBlocked(returnRoute[1]);
    if (!preservedRouteUsable) {
        haveRoute = findTopologyRoute(pendingSeenAck.receiver, returnRoute, routeCost);
    }
    if (!haveRoute || returnRoute.size() < 2 ||
        returnRoute.front() != nodeId || returnRoute.back() != pendingSeenAck.receiver ||
        !hasLiveNeighbor(returnRoute[1]) || isOutgoingLinkBlocked(returnRoute[1])) {
        // A missing route is not counted as a transmission attempt. We simply
        // wake the transaction again with a bounded backoff so a returning
        // intermediate node can make the same SEEN action succeed later.
        pendingSeenAckNextAttemptAt = now + std::min(SEEN_ACK_RETRY_MAX_MS,
                                                     SEEN_ACK_RETRY_BASE_MS);
        return;
    }

    pendingSeenAck.route = returnRoute;
    pendingSeenAck.nextHop = returnRoute[1];
    pendingSeenAck.lastHop = nodeId;
    const int seenAckTtl = std::min((int)MAX_ROUTE_NODES,
                                    std::max(5, (int)returnRoute.size() + 2));
    pendingSeenAck.initialTtl = seenAckTtl;
    pendingSeenAck.ttl = seenAckTtl;
    pendingSeenAck.retryCount = 0;
    pendingSeenAck.maximumRetries = DEFAULT_MAX_RETRIES;
    pendingSeenAck.retrySameHop = false;

    const bool alreadyQueuedBefore = pendingSeenAckAttempts > 0;
    ++pendingSeenAckAttempts;
    const unsigned long backoff = std::min(
        SEEN_ACK_RETRY_MAX_MS,
        SEEN_ACK_RETRY_BASE_MS << (pendingSeenAckAttempts > 3 ? 3 : (pendingSeenAckAttempts - 1))
    );
    pendingSeenAckNextAttemptAt = now + backoff;

    queueControlTx(pendingSeenAck, fragmentTrafficActive() ? CONTROL_TX_QUIET_DELAY_MS : 0);
    setUiNetworkStatus(
        "SEEN ACK",
        pendingSeenAck.receiver,
        routePathText(returnRoute),
        String("ATTEMPT ") + String((unsigned long)pendingSeenAckAttempts) + "/" +
            String((unsigned long)SEEN_ACK_MAX_ATTEMPTS),
        3500UL
    );
    log("[SEEN][TX] end-to-end attempt " + String((unsigned long)pendingSeenAckAttempts) + "/" +
        String((unsigned long)SEEN_ACK_MAX_ATTEMPTS) +
        " | to=" + shortId(pendingSeenAck.receiver) +
        " | hops=" + String((unsigned long)(returnRoute.size() - 1)) +
        (alreadyQueuedBefore ? " | retry" : " | first"));
}

void Node::sendSeenAckConfirmation(const Message& seenAck) {
    if (!isOnline || seenAck.messageId.length() == 0 || seenAck.sender.length() == 0) return;

    Message confirm(nodeId, seenAck.sender, "SEEN_CONFIRM", 5);
    confirm.messageType = "SEEN_CONFIRM";
    confirm.priority = "HIGH";
    confirm.ackFor = seenAck.messageId;

    std::vector<String> confirmRoute;
    int confirmCost = 0;
    bool haveConfirmRoute = buildReturnRoute(seenAck.route, seenAck.sender, confirmRoute);
    const bool preservedConfirmUsable = haveConfirmRoute && confirmRoute.size() >= 2 &&
                                        confirmRoute.front() == nodeId &&
                                        confirmRoute.back() == seenAck.sender &&
                                        hasLiveNeighbor(confirmRoute[1]) &&
                                        !isOutgoingLinkBlocked(confirmRoute[1]);
    if (!preservedConfirmUsable) {
        haveConfirmRoute = findTopologyRoute(seenAck.sender, confirmRoute, confirmCost);
    }
    if (!haveConfirmRoute || confirmRoute.size() < 2 ||
        confirmRoute.front() != nodeId || confirmRoute.back() != seenAck.sender ||
        !hasLiveNeighbor(confirmRoute[1]) || isOutgoingLinkBlocked(confirmRoute[1])) {
        log("[SEEN][CONFIRM][HOLD] no usable return route | to=" + shortId(seenAck.sender));
        return;
    }

    confirm.route = confirmRoute;
    confirm.nextHop = confirmRoute[1];
    const int confirmTtl = std::min((int)MAX_ROUTE_NODES,
                                    std::max(5, (int)confirmRoute.size() + 2));
    confirm.initialTtl = confirmTtl;
    confirm.ttl = confirmTtl;
    confirm.lastHop = nodeId;
    queueControlTx(confirm, fragmentTrafficActive() ? CONTROL_TX_QUIET_DELAY_MS : 0);
    log("[SEEN][CONFIRM] sender acknowledged SEEN_ACK | to=" + shortId(seenAck.sender));
}

void Node::createAndSendAck(const Message& dataMessage) {
    Message ack(nodeId, dataMessage.sender, "ACK", 5);
    ack.messageType = "ACK";
    ack.priority = "NORMAL";
    ack.ackFor = dataMessage.messageId;

    int routeCost = 0;
    bool haveRoute = buildReturnRoute(dataMessage.route, dataMessage.sender, ack.route);
    if (!haveRoute || ack.route.size() < 2 ||
        !hasLiveNeighbor(ack.route[1]) || isOutgoingLinkBlocked(ack.route[1])) {
        haveRoute = findTopologyRoute(dataMessage.sender, ack.route, routeCost);
    }
    if (!haveRoute || ack.route.size() < 2 ||
        ack.route.front() != nodeId || ack.route.back() != dataMessage.sender ||
        !hasLiveNeighbor(ack.route[1]) || isOutgoingLinkBlocked(ack.route[1])) {
        log("[ACK][HOLD] return path unavailable | to=" + shortId(dataMessage.sender));
        return;
    }

    if (ack.route.size() > 1) {
        ack.nextHop = ack.route[1];
    }
    const int ackTtl = std::min((int)MAX_ROUTE_NODES,
                                std::max(5, (int)ack.route.size() + 2));
    ack.initialTtl = ackTtl;
    ack.ttl = ackTtl;

    ack.lastHop = nodeId;
    queueControlTx(ack, fragmentTrafficActive() ? CONTROL_TX_QUIET_DELAY_MS : 0);
}

void Node::sendCustodyAck(const Message& custodyMessage) {
    Message ack(nodeId, custodyMessage.sender, "CUSTODY_ACK", 5);
    ack.messageId = generateMessageId(nodeId, "CACK");
    ack.messageType = "CUSTODY_ACK";
    ack.priority = "HIGH";
    ack.ackFor = custodyMessage.messageId;

    int routeCost = 0;
    bool haveRoute = buildReturnRoute(custodyMessage.route, custodyMessage.sender, ack.route);
    if (!haveRoute || ack.route.size() < 2 ||
        !hasLiveNeighbor(ack.route[1]) || isOutgoingLinkBlocked(ack.route[1])) {
        haveRoute = findTopologyRoute(custodyMessage.sender, ack.route, routeCost);
    }
    if (!haveRoute || ack.route.size() < 2 ||
        ack.route.front() != nodeId || ack.route.back() != custodyMessage.sender ||
        !hasLiveNeighbor(ack.route[1]) || isOutgoingLinkBlocked(ack.route[1])) {
        log("[CUSTODY][ACK-HOLD] return path unavailable | to=" + shortId(custodyMessage.sender));
        return;
    }
    if (ack.route.size() > 1) ack.nextHop = ack.route[1];
    const int custodyAckTtl = std::min((int)MAX_ROUTE_NODES,
                                       std::max(5, (int)ack.route.size() + 2));
    ack.initialTtl = custodyAckTtl;
    ack.ttl = custodyAckTtl;
    ack.lastHop = nodeId;

    queueControlTx(ack, fragmentTrafficActive() ? CONTROL_TX_QUIET_DELAY_MS : 0);
    log("[CUSTODY][ACK-TX] id=" + shortId(custodyMessage.messageId) +
        " | holder=" + shortId(nodeId));
}

void Node::forwardMessage(Message message) {
    if (millis() - message.createdAt > messageTimeout(message)) {
        log("[DROP][AGE] id=" + shortId(message.messageId));
        return;
    }

    const bool retrySameHop = message.retrySameHop;

    if (message.ttl <= 0 || (!retrySameHop && message.ttl <= 1)) {
        log("[DROP][TTL] id=" + shortId(message.messageId));
        return;
    }

    // If this node knows the final destination as a direct neighbor but it is
    // currently offline, do not waste retries transmitting toward the dead final
    // hop. Immediately invoke custody/store selection. If the destination is not
    // locally known, a fresh topology route may still legitimately carry the
    // packet toward an intermediate node.
    if (message.messageType == "DATA" &&
        !hasLiveNeighbor(message.receiver) &&
        (hasKnownNeighbor(message.receiver) || !isTopologyOriginFresh(message.receiver))) {
        rerouteOrStore(message);
        return;
    }

    if (!prepareNextHop(message)) {
        rerouteOrStore(message);
        return;
    }

    // Snapshot the pre-transmission routing state. A same-hop retry and a local
    // radio failure must restore these exact values; only a physically successful
    // fresh hop consumes one TTL unit.
    const int ttlBeforeForward = message.ttl;
    const uint8_t hopsBeforeForward = message.hopCount;

    if (!retrySameHop) {
        message.ttl--;
        message.hopCount++;
    }
    message.retrySameHop = false;

    message.lastHop = nodeId;
    message.status = (message.messageType == "CUSTODY") ? "CUSTODY_FORWARDING" : "FORWARDING";

    setUiNetworkStatus(
        message.messageType == "CUSTODY" ? "CUSTODY" : "FORWARDING",
        message.receiver,
        routePathText(message.route),
        "NEXT: " + shortId(message.nextHop),
        message.messageType == "CUSTODY" ? 5000UL : 3500UL
    );

    const TxResult txResult = sendLoRaPacket(message);

    if (txResult == TX_ENCODING_FAILED) {
        // This route cannot carry the packet as currently encoded. Do not burn a
        // retry or TTL on a local encoding failure; reroute/store instead.
        message.ttl = ttlBeforeForward;
        message.hopCount = hopsBeforeForward;
        activeFragmentTxMessageId = message.fragmented ? "" : activeFragmentTxMessageId;
        rerouteOrStore(message);
        return;
    }

    if (txResult == TX_RADIO_FAILED) {
        // A failed local radio transmission is not a physical hop. Restore the
        // routing TTL/hop count and schedule the same-hop retry without waiting
        // for the normal ACK timeout.
        message.ttl = ttlBeforeForward;
        message.hopCount = hopsBeforeForward;
        message.retrySameHop = true;
        if (message.retryCount < message.maximumRetries) ++message.retryCount;
        if (message.nextHop.length() > 0 && message.retryCount >= LINK_REROUTE_AFTER_RETRIES) {
            recordOutgoingLinkFailure(message.nextHop);
        }
        message.status = "RETRY_QUEUED";
        message.lastSentAt = millis();
        if (!enqueuePriority(message)) {
            // The packet already has a sent-transport record. Remove that record
            // before handing the exact message to custody/store, otherwise a
            // later ACK-timeout pass could retransmit a copy that is already
            // being preserved elsewhere.
            for (int i = (int)sentMessages.size() - 1; i >= 0; --i) {
                if (sentMessages[i].messageId == message.messageId) {
                    sentMessages.erase(sentMessages.begin() + i);
                    break;
                }
            }
            message.status = "STORED";
            message.retrySameHop = false;
            rerouteOrStore(message);
        }
        return;
    }

    // Keep the source-side transmission record synchronized with the exact
    // copy that was actually transmitted. This is required for ACK timeout
    // and retry automation.
    for (Message& sent : sentMessages) {
        if (sent.messageId == message.messageId) {
            sent.lastHop = message.lastHop;
            sent.nextHop = message.nextHop;
            sent.ttl = message.ttl;
            sent.hopCount = message.hopCount;
            sent.retryCount = message.retryCount;
            sent.lastSentAt = message.lastSentAt;
            sent.status = message.status;
            break;
        }
    }
}

bool Node::prepareNextHop(Message& message) {
    int index = routeIndex(message.route, nodeId);
    if (index >= 0 && index + 1 < (int)message.route.size()) {
        String next = message.route[index + 1];
        if (hasLiveNeighbor(next) && !isOutgoingLinkBlocked(next)) {
            message.nextHop = next;
            return true;
        }
    }

    // Existing route is stale or broken. Re-plan immediately from the current
    // node using the distributed topology instead of waiting for another RREQ.
    std::vector<String> replacement;
    int replacementCost = 0;
    if (message.receiver.length() &&
        findTopologyRoute(message.receiver, replacement, replacementCost)) {
        std::vector<String> fullReplacement = composeRouteViaCurrent(message.route, replacement);
        if (fullReplacement.empty()) {
            if (!isSafeRouteReplacement(message.route, replacement)) return false;
            fullReplacement = replacement;
        }
        int replacementIndex = routeIndex(fullReplacement, nodeId);
        if (replacementIndex >= 0 && replacementIndex + 1 < (int)fullReplacement.size() &&
            hasLiveNeighbor(fullReplacement[replacementIndex + 1])) {
            message.route = fullReplacement;
            message.nextHop = fullReplacement[replacementIndex + 1];
            const String replacementPath = routePathText(fullReplacement);
            setUiNetworkStatus(
                "REROUTE",
                message.receiver,
                replacementPath,
                String("HOPS: ") + String((unsigned long)(replacement.size() - 1)) +
                " COST:" + String(replacementCost),
                6000UL
            );
            log("[ROUTE][REROUTE] dest=" + shortId(message.receiver) +
                " | path=" + replacementPath +
                " | hops=" + String((unsigned long)(replacement.size() - 1)) +
                " | cost=" + String(replacementCost));
            return true;
        }
    }

    return false;
}

void Node::rerouteOrStore(Message message) {
    if (message.fragmented && activeFragmentTxMessageId == message.messageId) {
        activeFragmentTxMessageId = "";
    }
    // A stored copy has not successfully crossed a physical hop at the time it
    // enters custody/store. Any later release is a fresh transmission and must
    // therefore use normal TTL accounting.
    message.retrySameHop = false;
    invalidateRoute(message.receiver);

    if (message.createdAt != 0 && millis() - message.createdAt > messageTimeout(message)) {
        log("[STORE][EXPIRED] id=" + shortId(message.messageId));
        return;
    }

    if (message.status == "FRAG_WAIT_ROUTE") {
        message.messageType = "DATA";
        message.status = "STORED";
        message.nextHop = "";
        // Preserve the authenticated path prefix through this node. It is used
        // later to rebuild an end-to-end return path for ACK/SEEN_ACK/FRAG_DONE.
        if (routeIndex(message.route, nodeId) < 0 && message.route.size() > 0) {
            message.route.clear();
            message.route.push_back(nodeId);
        }
        message.lastSentAt = millis();
        for (const Message& stored : storedMessages) {
            if (stored.messageId == message.messageId) return;
        }
        if (storedMessages.size() >= MAX_STORED) {
            message.status = "WAITING_STORE_CAPACITY";
            message.nextHop = "";
            if (pendingMessages.size() < MAX_PENDING) {
                bool alreadyPending = false;
                for (const Message& pending : pendingMessages) {
                    if (pending.messageId == message.messageId) {
                        alreadyPending = true;
                        break;
                    }
                }
                if (!alreadyPending) pendingMessages.push_back(message);
                log("[STORE][FULL] fragment waiting for custody capacity | id=" +
                    shortId(message.messageId));
            } else {
                log("[STORE][FULL][CRITICAL] fragment and pending capacity exhausted | id=" +
                    shortId(message.messageId));
            }
            return;
        }
        storedMessages.push_back(message);
        updateSentHistoryStatus(message, "STORED");
        setUiNetworkStatus(
            "STORED",
            message.receiver,
            "",
            "WAITING FOR ROUTE",
            5000UL
        );
        return;
    }

    // Custody-first fallback: if the destination is not directly reachable, try
    // the destination's last-known neighbors before keeping the packet locally.
    // This lets B hand C's packet to D when C is offline, even though B itself was
    // also a previous direct neighbor of C. CUSTODY packets are not recursively
    // re-selected; a failed custody route is retained at the current node.
    if (!hasLiveNeighbor(message.receiver) &&
        message.messageType != "CUSTODY") {
        std::vector<String> custodyRoute;
        String custodian;
        int custodyCost = 0;
        if (findCustodyRoute(message.receiver, custodyRoute, custodian, custodyCost)) {
            message.messageType = "CUSTODY";
            message.status = "CUSTODY_FORWARDING";
            std::vector<String> mergedCustodyRoute = composeRouteViaCurrent(message.route, custodyRoute);
            if (mergedCustodyRoute.empty() && !isSafeRouteReplacement(message.route, custodyRoute)) {
                log("[CUSTODY][ROUTE] rejected loop-prone replacement | id=" + shortId(message.messageId));
            } else {
                message.route = mergedCustodyRoute.empty() ? custodyRoute : mergedCustodyRoute;
            }
            message.lastHop = nodeId;
            // Preserve the remaining TTL. Changing DATA -> CUSTODY changes the
            // storage semantics, not the physical hop budget already consumed.
            if (prepareNextHop(message) && queueReadyMessage(message)) {
                const String custodyPath = routePathText(message.route);
                setUiNetworkStatus(
                    "CUSTODY",
                    message.receiver,
                    custodyPath,
                    "HOLDER: " + shortId(custodian),
                    7000UL
                );
                log("[CUSTODY][SEND] dest=" + shortId(message.receiver) +
                    " | holder=" + shortId(custodian) +
                    " | hops=" + String((unsigned long)(custodyRoute.size() - 1)) +
                    " | cost=" + String(custodyCost) +
                    " | id=" + shortId(message.messageId));
                return;
            }
        }

        // No remote custodian is available. If this node was one of the
        // destination's known direct neighbors, explicitly retain local custody;
        // otherwise the normal bounded store path below will hold the copy.
        if (hasKnownNeighbor(message.receiver)) {
            message.status = "STORED_CUSTODY";
            setUiNetworkStatus(
                "CUSTODY",
                message.receiver,
                nodeId,
                "WAITING FOR DEST",
                5000UL
            );
        }
    }

    if (message.fragmented) {
        FragmentSendSession* session = findFragmentSession(message.fragmentGroupId);
        if (session != nullptr) {
            // Preserve the exact fragment as the session's resume point. A stored
            // fragment must never allow the session to advance to the next index.
            session->nextIndex = message.fragmentIndex;
            session->activeFragmentIndex = message.fragmentIndex;
            session->activeFragmentMessageId = message.messageId;
            session->waitingForFragmentAck = false;
            session->waitingForStoredFragment = true;
            session->nextFragmentNotBefore = millis() + FRAGMENT_GUARD_MS;
            // When the final fragment is being recovered for FRAG_DONE, retain the
            // completion-wait state so the same fragment can be retransmitted.
            if (message.status == "WAITING_FRAG_DONE") session->waitingForCompletion = true;
        }
    }

    // Keep one stored copy of each message. Store-and-forward is bounded by
    // MAX_STORED and age-based cleanup, not by the retransmission counter.
    for (const Message& stored : storedMessages) {
        if (stored.messageId == message.messageId) {
            return;
        }
    }

    if (storedMessages.size() >= MAX_STORED) {
        // Do not silently convert a valid undelivered message into FAILED merely
        // because the bounded custody store is full. Keep it in the route-pending
        // queue when capacity exists; retry logic will reattempt custody/store as
        // soon as a slot becomes available.
        message.status = "WAITING_STORE_CAPACITY";
        message.nextHop = "";
        if (pendingMessages.size() < MAX_PENDING) {
            bool alreadyPending = false;
            for (const Message& pending : pendingMessages) {
                if (pending.messageId == message.messageId) { alreadyPending = true; break; }
            }
            if (!alreadyPending) pendingMessages.push_back(message);
            log("[STORE][FULL] holding message in pending capacity queue | id=" + shortId(message.messageId));
        } else {
            // Last resort: leave the existing transport record intact where one
            // exists so normal retry/expiry accounting continues instead of
            // silently dropping the packet.
            log("[STORE][FULL][CRITICAL] pending queue also full | id=" + shortId(message.messageId));
        }
        return;
    }

    const bool custodyHold = (message.status == "STORED_CUSTODY") ||
                             (message.messageType == "CUSTODY");
    message.messageType = "DATA";
    message.status = custodyHold ? "STORED_CUSTODY" : "STORED";
    message.nextHop = "";
    // Keep the route prefix instead of throwing it away. If this node later
    // becomes a custodian or forwards to the destination, the route can be
    // extended and reversed deterministically for ACK/SEEN_ACK/FRAG_DONE.
    if (routeIndex(message.route, nodeId) < 0) {
        message.route.clear();
        message.route.push_back(nodeId);
    }
    message.lastSentAt = millis();
    storedMessages.push_back(message);
    updateSentHistoryStatus(message, "STORED");
    if (custodyHold) {
        setUiNetworkStatus(
            "CUSTODY",
            message.receiver,
            nodeId,
            "STORED LOCALLY",
            6000UL
        );
        log("[CUSTODY][HOLD] local custody accepted | id=" + shortId(message.messageId));
    } else {
        setUiNetworkStatus(
            "STORED",
            message.receiver,
            "",
            "AUTO REROUTE",
            5000UL
        );
        log("[STORE][HOLD] automatic reroute | id=" + shortId(message.messageId));
    }
}

void Node::retryStoredMessages() {
    if (storedMessages.empty()) return;

    unsigned long now = millis();
    // A custodian may hold several fragments from one logical group. Never
    // release a second fragment while the first is still queued/in-flight, even
    // if another HELLO/topology event wakes the store logic again.
    std::vector<String> releasedFragmentGroups;
    auto releasedThisPass = [&](const String& groupId) {
        if (groupId.length() == 0) return false;
        for (const String& id : releasedFragmentGroups) {
            if (id == groupId) return true;
        }
        return false;
    };

    for (int i = (int)storedMessages.size() - 1; i >= 0; --i) {
        Message message = storedMessages[i];

        if (now - message.createdAt > messageTimeout(message)) {
            log("[STORE][EXPIRE] id=" + shortId(message.messageId));
            storedMessages.erase(storedMessages.begin() + i);
            continue;
        }

        // Direct destination has returned: release immediately, no RREQ.
        if (hasLiveNeighbor(message.receiver)) {
            std::vector<String> directTail = {nodeId, message.receiver};
            std::vector<String> preservedRoute = composeRouteViaCurrent(message.route, directTail);
            if (preservedRoute.empty()) preservedRoute = directTail;
            message.route = preservedRoute;
            if (prepareNextHop(message)) {
                message.status = "PENDING";
                message.lastSentAt = 0;
                message.storeRetryCount = 0;

                if (message.fragmented) {
                    if (releasedThisPass(message.fragmentGroupId) ||
                        fragmentGroupHasInFlightTransport(message.fragmentGroupId)) {
                        continue;
                    }
                    FragmentSendSession* session = findFragmentSession(message.fragmentGroupId);
                    if (session != nullptr) {
                        if (session->nextFragmentNotBefore != 0 &&
                            (long)(now - session->nextFragmentNotBefore) < 0) {
                            continue;
                        }
                        syncFragmentSessionRoute(session, message.route);
                        session->nextIndex = message.fragmentIndex;
                        session->activeFragmentIndex = message.fragmentIndex;
                        session->activeFragmentMessageId = "";
                        session->waitingForFragmentAck = false;
                        session->waitingForStoredFragment = true;
                        session->waitingForCompletion = false;
                        session->nextFragmentNotBefore = 0;
                    }
                    // A forwarded custody fragment may exist without a local source
                    // FragmentSendSession. It can still use the normal DATA+ACK path.
                    message.retryCount = 0;
                    message.retrySameHop = false;
                    message.acknowledged = false;
                    bool queuedFragment = queueReadyMessage(message);
                    if (queuedFragment) {
                        if (session != nullptr) {
                            session->activeFragmentIndex = message.fragmentIndex;
                            session->activeFragmentMessageId = message.messageId;
                            session->waitingForFragmentAck = true;
                            session->waitingForStoredFragment = false;
                            session->nextFragmentNotBefore = 0;
                        }
                        storedMessages.erase(storedMessages.begin() + i);
                        setUiNetworkStatus(
                            "DELIVERING",
                            message.receiver,
                            routePathText(message.route),
                            "FRAG " + String((unsigned long)(message.fragmentIndex + 1)) + "/" +
                            String((unsigned long)message.fragmentCount),
                            5000UL
                        );
                        log("[STORE][RELEASE] HELLO restored fragment | id=" + shortId(message.messageId));
                    }
                } else if (queueReadyMessage(message)) {
                    storedMessages.erase(storedMessages.begin() + i);
                    setUiNetworkStatus(
                        "DELIVERING",
                        message.receiver,
                        routePathText(message.route),
                        "DESTINATION ONLINE",
                        5000UL
                    );
                    log("[STORE][RELEASE] HELLO restored message | id=" + shortId(message.messageId));
                }
                continue;
            }
        }

        // The destination is still offline. Before waiting locally because it was
        // once a direct neighbor of this node, try to hand the stored copy to the
        // destination's best currently reachable last-known neighbor.
        if (!hasLiveNeighbor(message.receiver) && message.messageType != "CUSTODY") {
            std::vector<String> custodyRoute;
            String custodian;
            int custodyCost = 0;
            if (findCustodyRoute(message.receiver, custodyRoute, custodian, custodyCost)) {
                Message handoff = message;
                handoff.messageType = "CUSTODY";
                handoff.status = "CUSTODY_FORWARDING";
                std::vector<String> fullCustodyRoute = composeRouteViaCurrent(message.route, custodyRoute);
                const bool safeCustodyRoute = !fullCustodyRoute.empty() ||
                                               isSafeRouteReplacement(message.route, custodyRoute);
                if (!safeCustodyRoute) {
                    log("[CUSTODY][SEND] rejected loop-prone stored handoff | id=" + shortId(message.messageId));
                    continue;
                }
                handoff.route = fullCustodyRoute.empty() ? custodyRoute : fullCustodyRoute;
                handoff.lastHop = nodeId;
                if (prepareNextHop(handoff) && queueReadyMessage(handoff)) {
                    storedMessages.erase(storedMessages.begin() + i);
                    log("[CUSTODY][SEND] stored copy -> " + shortId(custodian) +
                        " | hops=" + String((unsigned long)(custodyRoute.size() - 1)) +
                        " | cost=" + String(custodyCost) +
                        " | id=" + shortId(message.messageId));
                    continue;
                }
            }
        }

        // Only wait locally after no better remote custodian was found.
        if (!hasLiveNeighbor(message.receiver) && hasKnownNeighbor(message.receiver)) {
            continue;
        }

        // Non-direct reroute attempts are deliberately rate-limited. The main
        // maintenance loop runs every 100 ms, but route/custody reconstruction
        // only needs to happen every STORE_RETRY_INTERVAL. A returning HELLO
        // still bypasses this gate above for immediate release.
        if (message.lastSentAt != 0 &&
            (unsigned long)(now - message.lastSentAt) < storeRetryInterval(message)) {
            continue;
        }
        message.lastSentAt = now;
        if (message.storeRetryCount < 8) ++message.storeRetryCount;
        storedMessages[i] = message;

        std::vector<String> topologyRoute;
        int topologyCost = 0;
        if (findTopologyRoute(message.receiver, topologyRoute, topologyCost)) {
            std::vector<String> fullRoute = composeRouteViaCurrent(message.route, topologyRoute);
            if (fullRoute.empty() && !isSafeRouteReplacement(message.route, topologyRoute)) {
                log("[STORE][RELEASE] topology route intersects travelled prefix | id=" + shortId(message.messageId));
                continue;
            }
            message.route = fullRoute.empty() ? topologyRoute : fullRoute;
            message.status = "PENDING";
            if (prepareNextHop(message)) {
                message.lastSentAt = 0;
                message.storeRetryCount = 0;

                if (message.fragmented) {
                    if (releasedThisPass(message.fragmentGroupId) ||
                        fragmentGroupHasInFlightTransport(message.fragmentGroupId)) {
                        continue;
                    }
                    FragmentSendSession* session = findFragmentSession(message.fragmentGroupId);
                    if (session != nullptr) {
                        if (session->nextFragmentNotBefore != 0 &&
                            (long)(now - session->nextFragmentNotBefore) < 0) {
                            continue;
                        }
                        syncFragmentSessionRoute(session, message.route);
                        session->nextIndex = message.fragmentIndex;
                        session->activeFragmentIndex = message.fragmentIndex;
                        session->activeFragmentMessageId = "";
                        session->waitingForFragmentAck = false;
                        session->waitingForStoredFragment = true;
                        session->waitingForCompletion = false;
                        session->nextFragmentNotBefore = 0;
                    }
                    message.retryCount = 0;
                    message.retrySameHop = false;
                    message.acknowledged = false;
                    bool queuedFragment = queueReadyMessage(message);
                    if (queuedFragment) {
                        if (session != nullptr) {
                            session->activeFragmentIndex = message.fragmentIndex;
                            session->activeFragmentMessageId = message.messageId;
                            session->waitingForFragmentAck = true;
                            session->waitingForStoredFragment = false;
                            session->nextFragmentNotBefore = 0;
                        }
                        storedMessages.erase(storedMessages.begin() + i);
                        releasedFragmentGroups.push_back(message.fragmentGroupId);
                        log("[STORE][RELEASE] topology route restored | fragment=" + shortId(message.messageId) +
                            " | cost=" + String(topologyCost));
                    }
                } else if (queueReadyMessage(message)) {
                    storedMessages.erase(storedMessages.begin() + i);
                    log("[STORE][RELEASE] topology route restored | message=" + shortId(message.messageId) +
                        " | hops=" + String((unsigned long)(topologyRoute.size() - 1)) +
                        " | cost=" + String(topologyCost));
                }
                continue;
            }
        }

        std::vector<String> route;
        if (findCachedRoute(message.receiver, route)) {
            std::vector<String> fullRoute = composeRouteViaCurrent(message.route, route);
            if (fullRoute.empty() && !isSafeRouteReplacement(message.route, route)) {
                log("[STORE][RELEASE] cached route intersects travelled prefix | id=" + shortId(message.messageId));
                continue;
            }
            message.route = fullRoute.empty() ? route : fullRoute;
            message.status = "PENDING";
            if (prepareNextHop(message)) {
                message.status = "PENDING";
                message.lastSentAt = 0;
                message.storeRetryCount = 0;

                if (message.fragmented) {
                    if (releasedThisPass(message.fragmentGroupId) ||
                        fragmentGroupHasInFlightTransport(message.fragmentGroupId)) {
                        continue;
                    }
                    FragmentSendSession* session = findFragmentSession(message.fragmentGroupId);
                    if (session != nullptr) {
                        if (session->nextFragmentNotBefore != 0 &&
                            (long)(now - session->nextFragmentNotBefore) < 0) {
                            continue;
                        }
                        syncFragmentSessionRoute(session, message.route);
                        session->nextIndex = message.fragmentIndex;
                        session->activeFragmentIndex = message.fragmentIndex;
                        session->activeFragmentMessageId = "";
                        session->waitingForFragmentAck = false;
                        session->waitingForStoredFragment = true;
                        session->waitingForCompletion = false;
                        session->nextFragmentNotBefore = 0;
                    }
                    message.retryCount = 0;
                    message.retrySameHop = false;
                    message.acknowledged = false;
                    bool queuedFragment = queueReadyMessage(message);
                    if (queuedFragment) {
                        if (session != nullptr) {
                            session->activeFragmentIndex = message.fragmentIndex;
                            session->activeFragmentMessageId = message.messageId;
                            session->waitingForFragmentAck = true;
                            session->waitingForStoredFragment = false;
                            session->nextFragmentNotBefore = 0;
                        }
                        storedMessages.erase(storedMessages.begin() + i);
                        releasedFragmentGroups.push_back(message.fragmentGroupId);
                        log("[STORE][RELEASE] cached route | fragment=" + shortId(message.messageId));
                    }
                } else if (queueReadyMessage(message)) {
                    storedMessages.erase(storedMessages.begin() + i);
                    log("[STORE][RELEASE] cached route | message=" + shortId(message.messageId));
                }
                continue;
            }
        }

        // Known destination but offline: remain stored and wait for HELLO.
        if (hasKnownNeighbor(message.receiver)) {
            continue;
        }

        // Unknown destination: periodically attempt distributed route discovery,
        // but do not exceed the message retry budget. The message remains stored
        // until it expires if no route is found.
        if (now - message.lastSentAt >= storeRetryInterval(message) &&
            message.retryCount < message.maximumRetries) {
            message.lastSentAt = now;
            message.retryCount++;
            initiateRouteDiscovery(message);
            storedMessages[i] = message;
        }
    }
}

void Node::retryUnacknowledgedMessages() {
    const unsigned long now = millis();

    // Do not range-iterate sentMessages while rerouteOrStore()/queueReadyMessage()
    // can replace or append entries. A snapshot of message IDs keeps retry logic
    // safe from std::vector reallocation and prevents rare heap corruption under
    // repeated timeouts/custody transitions.
    std::vector<String> retryIds;
    retryIds.reserve(sentMessages.size());
    for (const Message& item : sentMessages) retryIds.push_back(item.messageId);

    for (const String& retryId : retryIds) {
        int index = -1;
        for (int i = 0; i < (int)sentMessages.size(); ++i) {
            if (sentMessages[i].messageId == retryId) {
                index = i;
                break;
            }
        }
        if (index < 0) continue;

        Message& message = sentMessages[index];
        if (message.messageType != "DATA" && message.messageType != "CUSTODY") continue;
        if (message.status == "STORED" || message.status == "FAILED") continue;
        if (message.status == "RETRY_QUEUED") continue;

        FragmentSendSession* session = nullptr;
        if (message.fragmented) {
            session = findFragmentSession(message.fragmentGroupId);

            if (session == nullptr) {
                // Custodian/forwarder fragments intentionally do not own the
                // source's FragmentSendSession. They still need ordinary ACK
                // timeout/retry handling or a lost ACK would permanently drop
                // the forwarded fragment.
                if (message.lastSentAt == 0 ||
                    now - message.lastSentAt < ackTimeoutFor(message)) {
                    continue;
                }
                if (now - message.createdAt > messageTimeout(message)) {
                    sentMessages.erase(sentMessages.begin() + index);
                    if (activeFragmentTxMessageId == message.messageId) activeFragmentTxMessageId = "";
                    continue;
                }

                if (message.retryCount >= message.maximumRetries) {
                    Message held = message;
                    held.status = "STORED";
                    held.retrySameHop = false;
                    held.nextHop = "";
                    held.lastSentAt = now;
                    sentMessages.erase(sentMessages.begin() + index);
                    if (activeFragmentTxMessageId == message.messageId) activeFragmentTxMessageId = "";
                    rerouteOrStore(held);
                    log("[FRAG][FORWARD] retry budget exhausted; forwarded fragment stored | id=" +
                         shortId(held.messageId));
                    continue;
                }

                if (!prepareNextHop(message)) {
                    Message held = message;
                    held.status = "STORED";
                    held.retrySameHop = false;
                    held.nextHop = "";
                    held.lastSentAt = now;
                    sentMessages.erase(sentMessages.begin() + index);
                    if (activeFragmentTxMessageId == message.messageId) activeFragmentTxMessageId = "";
                    invalidateRoute(held.receiver);
                    rerouteOrStore(held);
                    continue;
                }

                message.retryCount++;
                message.status = "RETRY_QUEUED";
                message.retrySameHop = true;
                message.lastSentAt = now;
                if (!enqueuePriority(message)) {
                    sentMessages.erase(sentMessages.begin() + index);
                    message.status = "STORED";
                    message.retrySameHop = false;
                    message.nextHop = "";
                    rerouteOrStore(message);
                }
                continue;
            }

            const bool isActiveFragment =
                session->activeFragmentMessageId == message.messageId &&
                session->activeFragmentIndex == message.fragmentIndex;

            if (session->waitingForCompletion) {
                if (!isActiveFragment || message.status != "WAITING_FRAG_DONE") continue;
            } else {
                if (!session->waitingForFragmentAck || !isActiveFragment) continue;
            }
        }

        if (message.lastSentAt == 0) continue;
        if (now - message.lastSentAt < ackTimeoutFor(message)) continue;
        if (now - message.createdAt > messageTimeout(message)) {
            message.status = "FAILED";
            continue;
        }

        if (message.fragmented && message.status == "WAITING_FRAG_DONE") {
            if (session == nullptr) continue;

            if (message.nextHop.length() > 0 &&
                message.retryCount + 1 >= LINK_REROUTE_AFTER_RETRIES) {
                recordOutgoingLinkFailure(message.nextHop);
                if (tryAlternativeRouteAfterFailure(message, message.nextHop)) {
                    continue;
                }
            }

            if (message.retryCount >= message.maximumRetries) {
                Message held = message;
                held.status = "WAITING_FRAG_DONE";
                held.retrySameHop = false;
                held.lastSentAt = now;
                held.nextHop = "";

                session->waitingForCompletion = true;
                session->waitingForFragmentAck = false;
                session->waitingForStoredFragment = true;
                session->nextIndex = held.fragmentIndex;
                session->activeFragmentIndex = held.fragmentIndex;
                session->activeFragmentMessageId = held.messageId;
                session->nextFragmentNotBefore = now + FRAGMENT_GUARD_MS;

                sentMessages.erase(sentMessages.begin() + index);
                if (activeFragmentTxMessageId == held.messageId) activeFragmentTxMessageId = "";
                rerouteOrStore(held);
                log("FRAG_DONE retry budget exhausted; final fragment stored | group=" +
                    shortId(session->groupId));
                continue;
            }

            if (!prepareNextHop(message)) {
                Message held = message;
                held.status = "STORED";
                held.nextHop = "";
                held.lastSentAt = now;
                sentMessages.erase(sentMessages.begin() + index);
                invalidateRoute(held.receiver);
                rerouteOrStore(held);
                continue;
            }

            message.retryCount++;
            message.status = "RETRY_QUEUED";
            message.retrySameHop = true;
            message.lastSentAt = now;
            if (!enqueuePriority(message)) {
                sentMessages.erase(sentMessages.begin() + index);
                message.status = "STORED";
                message.retrySameHop = false;
                message.nextHop = "";
                rerouteOrStore(message);
            }
            continue;
        }

        if (message.acknowledged) continue;

        if (message.retryCount + 1 >= LINK_REROUTE_AFTER_RETRIES &&
            message.nextHop.length() > 0) {
            recordOutgoingLinkFailure(message.nextHop);
            if (tryAlternativeRouteAfterFailure(message, message.nextHop)) {
                continue;
            }
        }

        if (message.retryCount >= message.maximumRetries) {
            Message held = message;
            held.status = held.fragmented ? "STORED" : "FAILED";
            held.retrySameHop = false;
            held.lastSentAt = now;

            if (held.fragmented) {
                FragmentSendSession* heldSession = findFragmentSession(held.fragmentGroupId);
                const bool waitingForCompletion = (heldSession != nullptr && heldSession->waitingForCompletion);
                held.status = waitingForCompletion ? "WAITING_FRAG_DONE" : "STORED";

                if (heldSession != nullptr) {
                    heldSession->waitingForCompletion = waitingForCompletion;
                    heldSession->waitingForFragmentAck = false;
                    heldSession->waitingForStoredFragment = true;
                    heldSession->nextIndex = held.fragmentIndex;
                    heldSession->activeFragmentIndex = held.fragmentIndex;
                    heldSession->activeFragmentMessageId = held.messageId;
                    heldSession->nextFragmentNotBefore = now + FRAGMENT_GUARD_MS;
                }

                sentMessages.erase(sentMessages.begin() + index);
                if (activeFragmentTxMessageId == held.messageId) activeFragmentTxMessageId = "";
                rerouteOrStore(held);
                log("fragment retry budget exhausted; fragment stored for resume | group=" +
                    shortId(held.fragmentGroupId));
            } else {
                sentMessages.erase(sentMessages.begin() + index);
                if (activeFragmentTxMessageId == held.messageId) activeFragmentTxMessageId = "";
                held.status = "STORED";
                held.nextHop = "";
                held.retrySameHop = false;
                rerouteOrStore(held);
                log("retry budget exhausted; message stored for resume | id=" +
                    shortId(held.messageId));
            }
            continue;
        }

        if (!prepareNextHop(message)) {
            Message held = message;
            held.status = "STORED";
            held.retrySameHop = false;
            held.nextHop = "";
            held.lastSentAt = now;
            sentMessages.erase(sentMessages.begin() + index);
            invalidateRoute(held.receiver);
            rerouteOrStore(held);
            continue;
        }

        message.retryCount++;
        message.status = "RETRY_QUEUED";
        message.retrySameHop = true;
        // Start the retry timer from scheduling, not from an earlier failed copy.
        message.lastSentAt = now;
        if (!enqueuePriority(message)) {
            sentMessages.erase(sentMessages.begin() + index);
            message.status = "STORED";
            message.retrySameHop = false;
            message.nextHop = "";
            rerouteOrStore(message);
        }
    }
}

void Node::retryPendingRouteDiscovery() {
    unsigned long now = millis();

    for (int i = (int)pendingMessages.size() - 1; i >= 0; --i) {
        Message pending = pendingMessages[i];

        if (now - pending.createdAt > messageTimeout(pending)) {
            pendingMessages.erase(pendingMessages.begin() + i);
            continue;
        }

        // If the destination becomes a direct live neighbor while the RREQ is
        // pending, bypass discovery and deliver the message immediately.
        if (hasLiveNeighbor(pending.receiver)) {
            pending.route.clear();
            pending.route.push_back(nodeId);
            pending.route.push_back(pending.receiver);
            pending.nextHop = pending.receiver;
            if (queueReadyMessage(pending)) {
                pendingMessages.erase(pendingMessages.begin() + i);
                log("pending route replaced by direct neighbor: " + pending.receiver);
            }
            continue;
        }

        std::vector<String> topologyRoute;
        int topologyCost = 0;
        if (findTopologyRoute(pending.receiver, topologyRoute, topologyCost)) {
            pending.route = topologyRoute;
            if (prepareNextHop(pending) && queueReadyMessage(pending)) {
                pendingMessages.erase(pendingMessages.begin() + i);
                log("[ROUTE][PENDING->TOPO] dest=" + shortId(pending.receiver) +
                    " | path=" + routePathText(topologyRoute) +
                    " | hops=" + String((unsigned long)(topologyRoute.size() - 1)) +
                    " | cost=" + String(topologyCost));
                continue;
            }
        }

        if (pending.retryCount >= pending.maximumRetries) {
            pendingMessages.erase(pendingMessages.begin() + i);
            rerouteOrStore(pending);
            continue;
        }

        if (now - pending.lastSentAt >= ROUTE_DISCOVERY_TIMEOUT) {
            pending.retryCount++;

            Message rreq = makeRouteRequest(pending);
            pending.lastSentAt = now;
            addProcessedMessage(rreq.messageId);
            queueControlTx(rreq, fragmentTrafficActive() ? CONTROL_TX_QUIET_DELAY_MS : 0);
            pendingMessages[i] = pending;
        }
    }
}

void Node::cleanupExpiredState() {
    unsigned long now = millis();

    for (int i = (int)routes.size() - 1; i >= 0; --i) {
        if (now - routes[i].learnedAt > ROUTE_CACHE_TIMEOUT) {
            routes.erase(routes.begin() + i);
        }
    }

    for (int i = (int)messageQueue.size() - 1; i >= 0; --i) {
        if (messageQueue[i].createdAt == 0 || now - messageQueue[i].createdAt > messageTimeout(messageQueue[i])) {
            messageQueue.erase(messageQueue.begin() + i);
        }
    }

    for (int i = (int)pendingMessages.size() - 1; i >= 0; --i) {
        if (pendingMessages[i].createdAt == 0 || now - pendingMessages[i].createdAt > messageTimeout(pendingMessages[i])) {
            log("[EXPIRE][PENDING] id=" + shortId(pendingMessages[i].messageId));
            pendingMessages.erase(pendingMessages.begin() + i);
        }
    }

    for (int i = (int)storedMessages.size() - 1; i >= 0; --i) {
        if (storedMessages[i].createdAt == 0 || now - storedMessages[i].createdAt > messageTimeout(storedMessages[i])) {
            log("[EXPIRE][STORE] id=" + shortId(storedMessages[i].messageId));
            storedMessages.erase(storedMessages.begin() + i);
        }
    }

    for (int i = (int)sentMessages.size() - 1; i >= 0; --i) {
        const Message& sent = sentMessages[i];
        const bool done = sent.acknowledged || sent.status == "FAILED" || sent.status == "DELIVERED";
        if ((sent.createdAt == 0 || now - sent.createdAt > messageTimeout(sent)) ||
            (done && now - sent.lastSentAt > 10000UL)) {
            sentMessages.erase(sentMessages.begin() + i);
        }
    }

    if (processedMessageIds.size() > MAX_PROCESSED_IDS) {
        size_t drop = processedMessageIds.size() - MAX_PROCESSED_IDS;
        processedMessageIds.erase(processedMessageIds.begin(),
                                   processedMessageIds.begin() + drop);
    }

    cleanupTopologyState();
    cleanupReassemblyBuffers();
    for (int i = (int)fragmentSessions.size() - 1; i >= 0; --i) {
        unsigned long timeout = NORMAL_MESSAGE_TIMEOUT;
        if (fragmentSessions[i].priority == "SOS") timeout = SOS_MESSAGE_TIMEOUT;
        else if (fragmentSessions[i].priority == "HIGH") timeout = HIGH_MESSAGE_TIMEOUT;
        if (now - fragmentSessions[i].createdAt > timeout) {
            String expiredGroup = fragmentSessions[i].groupId;
            if (activeFragmentTxMessageId.startsWith(expiredGroup + "-F")) activeFragmentTxMessageId = "";
            log("[FRAG][EXPIRE] group=" + shortId(expiredGroup));
            for (int s = (int)storedMessages.size() - 1; s >= 0; --s) {
                if (sameFragmentGroup(storedMessages[s], expiredGroup)) {
                    storedMessages.erase(storedMessages.begin() + s);
                }
            }
            finishFragmentSession(expiredGroup);
        }
    }
}

void Node::cleanupTopologyState() {
    const unsigned long now = millis();

    for (int i = (int)topologyEdges.size() - 1; i >= 0; --i) {
        if (now - topologyEdges[i].lastUpdatedAt > TOPOLOGY_EDGE_TIMEOUT) {
            topologyEdges.erase(topologyEdges.begin() + i);
        }
    }

    for (int i = (int)topologyOrigins.size() - 1; i >= 0; --i) {
        if (now - topologyOrigins[i].lastUpdatedAt > TOPOLOGY_EDGE_TIMEOUT) {
            const String expiredOrigin = topologyOrigins[i].nodeId;
            topologyOrigins.erase(topologyOrigins.begin() + i);
            for (int e = (int)topologyEdges.size() - 1; e >= 0; --e) {
                if (topologyEdges[e].sourceNodeId == expiredOrigin) {
                    topologyEdges.erase(topologyEdges.begin() + e);
                }
            }
        }
    }

    for (int i = (int)topologySeenMessages.size() - 1; i >= 0; --i) {
        if (now - topologySeenMessages[i].lastSeenAt > TOPOLOGY_PACKET_MAX_AGE) {
            topologySeenMessages.erase(topologySeenMessages.begin() + i);
        }
    }
}

void Node::markNeighborStates() {
    const unsigned long now = millis();

    for (NeighborInfo& neighbor : neighbors) {
        const bool live = (unsigned long)(now - neighbor.lastSeen) <= NEIGHBOR_TIMEOUT;
        if (live) {
            neighbor.offlineSince = 0;
            neighbor.offlineSinceValid = false;
        } else if (neighbor.online || !neighbor.offlineSinceValid) {
            // Start the five-minute retention timer once, at the online-to-
            // offline transition. Repeated maintenance passes must not extend it.
            neighbor.offlineSince = now;
            neighbor.offlineSinceValid = true;
        }
        neighbor.online = live;
    }
}

bool Node::fragmentTrafficActive() const {
    // "Active" means the radio actually needs to stay quiet for a fragment
    // exchange. A session waiting in store-and-forward is not using the radio
    // and must never block ordinary messages, ACKs, or control traffic.
    if (activeFragmentTxMessageId.length()) return true;

    const unsigned long now = millis();
    for (const FragmentSendSession& session : fragmentSessions) {
        if (session.waitingForFragmentAck || session.waitingForCompletion) return true;
        if (session.nextFragmentNotBefore != 0 &&
            (long)(now - session.nextFragmentNotBefore) < 0) {
            return true;
        }
    }

    for (const ReassemblyBuffer& buffer : reassemblyBuffers) {
        if (buffer.complete && buffer.completionPending) return true;
    }
    return false;
}

bool Node::fragmentGroupHasInFlightTransport(const String& groupId) const {
    if (groupId.length() == 0) return false;

    // A queued or sent fragment from the same logical group means a custodian
    // must not release another fragment yet. Source-owned sessions waiting on
    // ACK/FRAG_DONE are covered by sentMessages; a session waiting for storage
    // is intentionally not considered in-flight.
    for (const Message& message : messageQueue) {
        if (message.fragmented && message.fragmentGroupId == groupId) return true;
    }
    for (const Message& message : sentMessages) {
        if (message.fragmented && message.fragmentGroupId == groupId) return true;
    }
    // Session state alone is not sufficient here: a source-owned final fragment
    // can legitimately be waiting for FRAG_DONE while its transport copy is
    // already stored for resume. The queue/sent-cache are the authoritative
    // indicators that a physical fragment is actually in flight.
    return false;
}

bool Node::radioBackgroundTxQuiet() const {
    return radioQuietUntil != 0 && (long)(millis() - radioQuietUntil) < 0;
}

void Node::maintenance() {
    const unsigned long now = millis();
    // Defer roster writes so packet reception/ACK/routing never performs flash I/O.
    if (knownNodeRosterDirty && knownNodeRosterSaveAt != 0 &&
        (long)(now - knownNodeRosterSaveAt) >= 0 && !fragmentTrafficActive()) {
        saveSettings();
        knownNodeRosterDirty = false;
        knownNodeRosterSaveAt = 0;
    }

    markNeighborStates();
    cleanupLinkPenalties();
    cleanupExpiredState();
    retryStoredMessages();
    retryPendingRouteDiscovery();
    retryUnacknowledgedMessages();
    processPendingSeenAck();
    advanceFragmentSessions();
    processQueue();
}

void Node::sendHello() {
    refreshAutomaticFriendlyName();
    Message hello(nodeId, "", "HELLO;NAME=" + friendlyName + ";NUM=" + String(nodeNumberForId(nodeId)), 1);
    hello.messageId = generateMessageId(nodeId, "HELLO");
    hello.messageType = "HELLO";
    hello.priority = "NORMAL";
    hello.sender = nodeId;
    hello.receiver = "";
    hello.lastHop = nodeId;
    hello.initialTtl = 1;
    hello.ttl = 1;

    broadcastPacket(hello);
}

void Node::queueControlTx(const Message& message, unsigned long delayMs) {
    if (!isOnline || message.messageId.length() == 0) return;

    // De-duplicate both exact control packets and repeated RREQs for the same
    // pending logical message. This prevents a long fragment transfer from
    // building a second control storm while the radio is intentionally quiet.
    for (PendingControlTx& pending : pendingControlTx) {
        const bool sameExact = pending.message.messageId == message.messageId;
        const bool sameRouteDiscovery =
            message.messageType == "RREQ" &&
            pending.message.messageType == "RREQ" &&
            pending.message.ackFor == message.ackFor;
        if (sameExact || sameRouteDiscovery) {
            if (delayMs == 0) pending.sendAt = millis();
            return;
        }
    }

    if (pendingControlTx.size() >= MAX_PENDING_CONTROL_TX) {
        // Control traffic is small and transient. Prefer retaining ACK/RREP
        // packets over repeated route-discovery broadcasts when the queue is full.
        int worst = 0;
        for (int i = 1; i < (int)pendingControlTx.size(); ++i) {
            const bool currentIsRreq = pendingControlTx[i].message.messageType == "RREQ";
            const bool worstIsRreq = pendingControlTx[worst].message.messageType == "RREQ";
            if (currentIsRreq && !worstIsRreq) { worst = i; continue; }
            if (!currentIsRreq && worstIsRreq) continue;
            if (pendingControlTx[i].sendAt < pendingControlTx[worst].sendAt) worst = i;
        }
        pendingControlTx.erase(pendingControlTx.begin() + worst);
    }

    PendingControlTx pending;
    pending.message = message;
    pending.sendAt = millis() + delayMs;
    pending.attempts = 0;
    pendingControlTx.push_back(pending);
}

void Node::processPendingControlTx() {
    if (!isOnline || pendingControlTx.empty()) return;

    // One radio: never put a control packet on air while a fragment is in its
    // stop-and-wait exchange. The packet will be sent as soon as the lane opens.
    if (fragmentTrafficActive()) return;

    const unsigned long now = millis();
    int sentThisPass = 0;

    for (int i = (int)pendingControlTx.size() - 1; i >= 0; --i) {
        PendingControlTx& pending = pendingControlTx[(size_t)i];
        if ((long)(now - pending.sendAt) < 0) continue;

        Message control = pending.message;
        const bool immediateResponse =
            control.messageType == "ACK" ||
            control.messageType == "CUSTODY_ACK" ||
            control.messageType == "FRAG_DONE" ||
            control.messageType == "SEEN_ACK" ||
            control.messageType == "SEEN_CONFIRM";
        if (radioBackgroundTxQuiet() && !immediateResponse) continue;
        if (control.createdAt != 0 &&
            now - control.createdAt > messageTimeout(control)) {
            log("[CTRL][EXPIRE] " + control.messageType + " | id=" + shortId(control.messageId));
            pendingControlTx.erase(pendingControlTx.begin() + i);
            continue;
        }
        const TxResult result = sendLoRaPacket(control);

        if (result == TX_SENT) {
            pendingControlTx.erase(pendingControlTx.begin() + i);
            if (++sentThisPass >= 1) break;
            continue;
        }

        // A local radio failure is different from an unavailable application
        // route. Before spending the small control-packet retry budget, try a
        // fresh route that avoids the failed next hop. This is particularly
        // important for SEEN_ACK/SEEN_CONFIRM because they are user-facing
        // acknowledgements rather than ordinary telemetry.
        if (result == TX_RADIO_FAILED && control.nextHop.length() > 0) {
            const String failedControlHop = control.nextHop;
            recordOutgoingLinkFailure(failedControlHop);
            std::vector<String> alternateRoute;
            int alternateCost = 0;
            if (findTopologyRoute(control.receiver, alternateRoute, alternateCost) &&
                alternateRoute.size() >= 2 && alternateRoute.front() == nodeId &&
                alternateRoute.back() == control.receiver &&
                alternateRoute[1] != control.nextHop &&
                hasLiveNeighbor(alternateRoute[1]) &&
                !isOutgoingLinkBlocked(alternateRoute[1])) {
                const std::vector<String> mergedRoute = composeRouteViaCurrent(control.route, alternateRoute);
                if (mergedRoute.empty() && !isSafeRouteReplacement(control.route, alternateRoute)) {
                    log("[CTRL][HOLD] alternate route would re-enter travelled prefix | type=" + control.messageType);
                    continue;
                }
                const std::vector<String> finalRoute = mergedRoute.empty() ? alternateRoute : mergedRoute;
                const int currentIndex = routeIndex(finalRoute, nodeId);
                if (currentIndex >= 0 && currentIndex + 1 < (int)finalRoute.size()) {
                    control.route = finalRoute;
                    control.nextHop = finalRoute[(size_t)currentIndex + 1];
                    control.lastHop = nodeId;
                    control.hopCount = 0;
                    const int newTtl = std::min((int)MAX_ROUTE_NODES,
                                                std::max(5, (int)finalRoute.size() + 2));
                    control.initialTtl = newTtl;
                    control.ttl = newTtl;
                    control.retryCount = 0;
                    control.retrySameHop = false;
                    pending.message = control;
                    pending.attempts = 0;
                    pending.sendAt = now + CONTROL_TX_RETRY_BASE_MS;
                    log("[CTRL][REROUTE] " + control.messageType +
                        " | failed=" + shortId(failedControlHop) +
                        " | next=" + shortId(control.nextHop) +
                        " | hops=" + String((unsigned long)(finalRoute.size() - 1)));
                    continue;
                }
            }
        }

        if (result == TX_ENCODING_FAILED || pending.attempts >= MAX_CONTROL_TX_ATTEMPTS - 1) {
            log("[CTRL][DROP] " + control.messageType + " | id=" + shortId(control.messageId) +
                " | reason=" + (result == TX_ENCODING_FAILED ? "ENCODE" : "RETRY_LIMIT"));
            pendingControlTx.erase(pendingControlTx.begin() + i);
            continue;
        }

        pending.attempts++;
        const unsigned long backoff = CONTROL_TX_RETRY_BASE_MS * (unsigned long)pending.attempts;
        pending.sendAt = now + backoff;
    }
}

void Node::scheduleBroadcastForward(const Message& message, unsigned long delayMs) {
    if (!isOnline || message.ttl <= 0) return;

    const unsigned long now = millis();
    for (PendingBroadcast& pending : pendingBroadcasts) {
        if (pending.message.messageId == message.messageId) {
            return;
        }
    }

    if (pendingBroadcasts.size() >= MAX_PENDING_BROADCASTS) {
        // Prefer the earliest scheduled broadcast. Drop the oldest queued
        // duplicate only; a newer distinct broadcast is still retained.
        size_t oldest = 0;
        for (size_t i = 1; i < pendingBroadcasts.size(); ++i) {
            if ((long)(pendingBroadcasts[i].sendAt - pendingBroadcasts[oldest].sendAt) < 0) oldest = i;
        }
        pendingBroadcasts.erase(pendingBroadcasts.begin() + oldest);
    }

    PendingBroadcast pending;
    pending.message = message;
    pending.sendAt = now + delayMs;
    pendingBroadcasts.push_back(pending);
}

void Node::processPendingBroadcasts() {
    if (!isOnline || pendingBroadcasts.empty()) return;
    if (radioBackgroundTxQuiet()) return;

    // Never inject a broadcast while a fragment is waiting on an ACK/FRAG_DONE.
    // Keeping the channel quiet during stop-and-wait removes a major source of
    // intermittent fragment delivery timeouts on 3+ node meshes.
    if (fragmentTrafficActive()) return;

    const unsigned long now = millis();
    for (int i = (int)pendingBroadcasts.size() - 1; i >= 0; --i) {
        PendingBroadcast& pending = pendingBroadcasts[(size_t)i];
        if ((long)(now - pending.sendAt) < 0) continue;

        Message message = pending.message;
        pendingBroadcasts.erase(pendingBroadcasts.begin() + i);

        if (message.ttl <= 0) continue;
        if (message.createdAt != 0 && now - message.createdAt > messageTimeout(message)) {
            log("[BCAST][EXPIRE] id=" + shortId(message.messageId));
            continue;
        }
        broadcastPacket(message);
        // One radio packet per tick keeps forwarding from starving HELLO/ACKs.
        break;
    }
}

void Node::broadcastPacket(Message& message) {
    if (!isOnline) return;

    message.lastHop = nodeId;
    String packet = messageToPacket(message);
    if (packet.length() == 0 || packet.length() > 255) {
        log("LoRa broadcast rejected: encoder returned an empty packet (encoding/authentication/size check); content_bytes=" + String(message.content.length()) + ", route_nodes=" + String(message.route.size()) + ", visited_nodes=" + String(message.visited.size()));
        return;
    }

    LoRa.beginPacket();
    LoRa.print(packet);
    int result = LoRa.endPacket();
    LoRa.receive();

    if (result == 0) {
        log("LoRa broadcast failed");
    }
}

Node::TxResult Node::sendLoRaPacket(Message& message) {
    if (!isOnline) return TX_RADIO_FAILED;

    const unsigned long now = millis();
    String packet = messageToPacket(message);
    if (packet.length() == 0 || packet.length() > SENTINELNET_MAX_WIRE_BYTES) {
        log("[TX][ENCODE_FAIL] type=" + message.messageType +
            " | id=" + shortId(message.messageId) +
            " | bytes=" + String(packet.length()));
        return TX_ENCODING_FAILED;
    }

    message.lastHop = nodeId;

    LoRa.beginPacket();
    LoRa.print(packet);
    int result = LoRa.endPacket();
    LoRa.receive();

    if (result == 0) {
        log("[TX][FAIL] " + message.messageType + " | id=" + shortId(message.messageId));
        return TX_RADIO_FAILED;
    }

    // Only a confirmed physical transmission starts the ACK timer. This prevents
    // local radio failures from pretending that a packet is merely waiting on an
    // ACK that could never arrive.
    message.lastSentAt = now;

    if (message.fragmented && (message.messageType == "DATA" || message.messageType == "CUSTODY")) {
        lastFragmentTxAt = millis();
    }

    String txLine = String("[TX] ") + message.messageType +
                    " | to=" + (message.nextHop.length() ? shortId(message.nextHop) : "ALL") +
                    " | p=" + message.priority +
                    " | id=" + shortId(message.messageId);
    if (message.fragmented) {
        txLine += " | f=" + String(message.fragmentIndex + 1) + "/" + String(message.fragmentCount);
    }
    if (message.retryCount) txLine += " | retry=" + String(message.retryCount);
    Serial.println(txLine);
    return TX_SENT;
}

void Node::addNeighbor(const String& neighborId, int rssi, float snr) {
    if (neighborId.length() == 0 || neighborId == nodeId) return;

    for (NeighborInfo& neighbor : neighbors) {
        if (neighbor.nodeId == neighborId) {
            neighbor.lastRssi = rssi;
            neighbor.lastSnr = snr;
            neighbor.lastSeen = millis();
            neighbor.offlineSince = 0;
            neighbor.offlineSinceValid = false;
            neighbor.online = true;
            return;
        }
    }

    if (neighbors.size() >= MAX_NEIGHBORS) {
        neighbors.erase(neighbors.begin());
    }

    NeighborInfo info;
    info.nodeId = neighborId;
    info.lastRssi = rssi;
    info.lastSnr = snr;
    info.lastSeen = millis();
    info.offlineSince = 0;
    info.lastHelloLogAt = 0;
    info.offlineSinceValid = false;
    info.online = true;
    neighbors.push_back(info);

    log("[LINK][UP] " + shortId(neighborId) +
        " | RSSI=" + String(rssi) + " dBm | SNR=" + String(snr, 1) + " dB");
}


unsigned long Node::ackTimeoutFor(const Message& message) const {
    size_t hops = message.route.size() > 1 ? message.route.size() - 1 : 1;
    unsigned long timeout = ACK_TIMEOUT_DIRECT + (unsigned long)(hops - 1) * ACK_TIMEOUT_PER_HOP;
    if (timeout > ACK_TIMEOUT_MAX) timeout = ACK_TIMEOUT_MAX;
    return timeout;
}

unsigned long Node::storeRetryInterval(const Message& message) const {
    uint8_t attempt = message.storeRetryCount > 4 ? 4 : message.storeRetryCount;
    unsigned long interval = STORE_RETRY_BASE_MS;
    while (attempt-- > 0 && interval < STORE_RETRY_MAX_MS) {
        interval *= 2UL;
        if (interval > STORE_RETRY_MAX_MS) interval = STORE_RETRY_MAX_MS;
    }
    return interval;
}

bool Node::isControlTraffic(const Message& message) const {
    return message.messageType == "HELLO" ||
           message.messageType == "TOPO" ||
           message.messageType == "RREQ" ||
           message.messageType == "RREP" ||
           message.messageType == "ACK" ||
           message.messageType == "CUSTODY_ACK" ||
           message.messageType == "SEEN_ACK" ||
           message.messageType == "SEEN_CONFIRM" ||
           message.messageType == "FRAG_DONE";
}

unsigned long Node::messageTimeout(const Message& message) const {
    String priority = normalizePriority(message.priority);
    if (priority == "SOS") return SOS_MESSAGE_TIMEOUT;
    if (priority == "HIGH") return HIGH_MESSAGE_TIMEOUT;
    return NORMAL_MESSAGE_TIMEOUT;
}

bool Node::hasKnownNeighbor(const String& neighborId) const {
    if (neighborId.length() == 0 || neighborId == nodeId) return false;

    for (const NeighborInfo& neighbor : neighbors) {
        if (neighbor.nodeId == neighborId) return true;
    }

    return false;
}

bool Node::hasLiveNeighbor(const String& neighborId) const {
    if (neighborId == nodeId) return true;

    unsigned long now = millis();

    for (const NeighborInfo& neighbor : neighbors) {
        // lastSeen is the authoritative liveness signal. The online flag is a
        // cached UI state and should never be able to hide a freshly heard peer.
        if (neighbor.nodeId == neighborId &&
            now - neighbor.lastSeen <= NEIGHBOR_TIMEOUT) {
            return true;
        }
    }

    return false;
}

bool Node::isTopologyOriginFresh(const String& destination) const {
    if (destination.length() == 0 || destination == nodeId) return false;

    const unsigned long now = millis();
    for (const TopologyOriginInfo& origin : topologyOrigins) {
        if (origin.nodeId != destination) continue;
        return (unsigned long)(now - origin.lastUpdatedAt) <= TOPOLOGY_ROUTE_MAX_AGE;
    }
    return false;
}

bool Node::isOutgoingLinkBlocked(const String& nextHop) const {
    if (nextHop.length() == 0 || nextHop == nodeId) return false;
    const unsigned long now = millis();
    for (const LinkPenaltyInfo& penalty : linkPenalties) {
        if (penalty.fromNodeId != nodeId || penalty.toNodeId != nextHop) continue;
        if ((long)(penalty.blockedUntil - now) > 0) return true;
    }
    return false;
}

void Node::recordOutgoingLinkFailure(const String& nextHop) {
    if (nextHop.length() == 0 || nextHop == nodeId) return;

    const unsigned long now = millis();
    for (LinkPenaltyInfo& penalty : linkPenalties) {
        if (penalty.fromNodeId != nodeId || penalty.toNodeId != nextHop) continue;

        if ((unsigned long)(now - penalty.lastFailureAt) > LINK_QUARANTINE_MAX_MS) {
            penalty.failureStreak = 0;
        }
        if (penalty.failureStreak < 8) ++penalty.failureStreak;
        const uint8_t exponent = penalty.failureStreak > 3 ? 3 : penalty.failureStreak - 1;
        unsigned long duration = LINK_QUARANTINE_BASE_MS;
        for (uint8_t i = 0; i < exponent; ++i) {
            if (duration >= LINK_QUARANTINE_MAX_MS / 2) {
                duration = LINK_QUARANTINE_MAX_MS;
                break;
            }
            duration *= 2UL;
        }
        if (duration > LINK_QUARANTINE_MAX_MS) duration = LINK_QUARANTINE_MAX_MS;
        penalty.lastFailureAt = now;
        penalty.blockedUntil = now + duration;
        return;
    }

    if (linkPenalties.size() >= MAX_LINK_PENALTIES) {
        size_t victim = 0;
        for (size_t i = 1; i < linkPenalties.size(); ++i) {
            if ((long)(linkPenalties[i].blockedUntil - linkPenalties[victim].blockedUntil) < 0) {
                victim = i;
            }
        }
        linkPenalties.erase(linkPenalties.begin() + victim);
    }

    LinkPenaltyInfo penalty;
    penalty.fromNodeId = nodeId;
    penalty.toNodeId = nextHop;
    penalty.failureStreak = 1;
    penalty.lastFailureAt = now;
    penalty.blockedUntil = now + LINK_QUARANTINE_BASE_MS;
    linkPenalties.push_back(penalty);
}

void Node::clearOutgoingLinkFailure(const String& nextHop) {
    if (nextHop.length() == 0) return;
    for (int i = (int)linkPenalties.size() - 1; i >= 0; --i) {
        if (linkPenalties[i].fromNodeId == nodeId && linkPenalties[i].toNodeId == nextHop) {
            linkPenalties.erase(linkPenalties.begin() + i);
        }
    }
}

bool Node::tryAlternativeRouteAfterFailure(Message& message, const String& failedNextHop) {
    if (message.receiver.length() == 0 || message.receiver == nodeId) return false;

    const std::vector<String> existingRoute = message.route;
    if (failedNextHop.length() > 0) {
        message.failedNextHop = failedNextHop;
    }

    invalidateRoute(message.receiver);

    std::vector<String> replacement;
    int replacementCost = 0;
    if (!findTopologyRoute(message.receiver, replacement, replacementCost)) return false;

    const std::vector<String> merged = composeRouteViaCurrent(existingRoute, replacement);
    if (merged.empty() && !isSafeRouteReplacement(existingRoute, replacement)) return false;
    const std::vector<String> finalRoute = merged.empty() ? replacement : merged;
    const int currentIndex = routeIndex(finalRoute, nodeId);
    if (currentIndex < 0 || currentIndex + 1 >= (int)finalRoute.size()) return false;

    const String newNextHop = finalRoute[(size_t)currentIndex + 1];
    if (newNextHop == failedNextHop || isOutgoingLinkBlocked(newNextHop) || !hasLiveNeighbor(newNextHop)) {
        return false;
    }

    message.route = finalRoute;
    message.nextHop = newNextHop;
    message.status = "RETRY_QUEUED";
    message.retryCount = 0;
    message.retrySameHop = false;
    message.failedNextHop = "";
    message.lastSentAt = millis();

    if (message.fragmented) {
        FragmentSendSession* session = findFragmentSession(message.fragmentGroupId);
        if (session != nullptr) {
            syncFragmentSessionRoute(session, finalRoute);
            session->activeFragmentIndex = message.fragmentIndex;
            session->activeFragmentMessageId = message.messageId;
            session->waitingForFragmentAck = true;
            session->waitingForStoredFragment = false;
            session->nextFragmentNotBefore = millis();
        }
    }

    if (!enqueuePriority(message)) {
        log("[ROUTE][FAILOVER] replacement route ready but TX queue is full | id=" + shortId(message.messageId));
        return false;
    }

    setUiNetworkStatus(
        "REROUTING",
        message.receiver,
        routePathText(finalRoute),
        "LINK FAILED | NEXT: " + shortId(newNextHop),
        5000UL
    );
    log("[ROUTE][FAILOVER] " + shortId(failedNextHop) + " failed | dest=" +
        shortId(message.receiver) + " | new path=" + routePathText(finalRoute));
    return true;
}

void Node::cleanupLinkPenalties() {
    const unsigned long now = millis();
    for (int i = (int)linkPenalties.size() - 1; i >= 0; --i) {
        if ((unsigned long)(now - linkPenalties[i].lastFailureAt) >
            LINK_QUARANTINE_MAX_MS * 2UL) {
            linkPenalties.erase(linkPenalties.begin() + i);
        }
    }
}

bool Node::findCustodyRoute(const String& destination,
                            std::vector<String>& route,
                            String& custodian,
                            int& totalCost) const {
    route.clear();
    custodian = "";
    totalCost = 0;

    if (destination.length() == 0 || destination == nodeId) return false;

    const unsigned long now = millis();
    int bestCost = 1000000000;
    std::vector<String> bestRoute;
    String bestCustodian;

    // The destination's own topology advertisements define the candidate
    // holding nodes. Their link-quality values describe the destination side of
    // the last known relationship, while findTopologyRoute() finds a currently
    // reachable path from this node to the candidate.
    for (const TopologyEdgeInfo& edge : topologyEdges) {
        if (edge.sourceNodeId != destination) continue;
        if ((unsigned long)(now - edge.lastUpdatedAt) > TOPOLOGY_CUSTODY_MAX_AGE) continue;
        if (edge.neighborNodeId.length() == 0 || edge.neighborNodeId == nodeId ||
            edge.neighborNodeId == destination) continue;

        std::vector<String> candidateRoute;
        int pathCost = 0;
        // Do not hand custody to a node that is only a stale topology artifact.
        // The candidate must either be directly live now or have a fresh topology
        // origin so we have a current path to it.
        const bool candidateLive = hasLiveNeighbor(edge.neighborNodeId);
        const bool candidateFresh = isTopologyOriginFresh(edge.neighborNodeId);
        if (!candidateLive && !candidateFresh) continue;

        if (!findTopologyRoute(edge.neighborNodeId, candidateRoute, pathCost)) continue;
        if (candidateRoute.size() < 2) continue;
        if (routeContains(candidateRoute, destination)) continue; // destination is presumed offline
        if (candidateRoute.back() != edge.neighborNodeId) continue;

        // Favor candidates that were last heard as stronger neighbors of the
        // destination, while keeping current path cost dominant.
        const int candidateCost = pathCost + topologyLinkCost(edge.lastRssi, edge.lastSnr);
        if (candidateCost < bestCost ||
            (candidateCost == bestCost && candidateRoute.size() < bestRoute.size())) {
            bestCost = candidateCost;
            bestRoute = candidateRoute;
            bestCustodian = edge.neighborNodeId;
        }
    }

    if (bestRoute.size() < 2 || bestCustodian.length() == 0) return false;

    route = bestRoute;
    custodian = bestCustodian;
    totalCost = bestCost;
    return true;
}

bool Node::findTopologyRoute(const String& destination,
                              std::vector<String>& route,
                              int& totalCost) const {
    route.clear();
    totalCost = 0;

    if (destination.length() == 0 || destination == nodeId) return false;

    const unsigned long now = millis();
    std::vector<String> graphNodes;
    graphNodes.reserve(MAX_TOPOLOGY_GRAPH_NODES);

    auto addNode = [&graphNodes](const String& id) -> int {
        if (id.length() == 0) return -1;
        for (size_t i = 0; i < graphNodes.size(); ++i) {
            if (graphNodes[i] == id) return (int)i;
        }
        if (graphNodes.size() >= MAX_TOPOLOGY_GRAPH_NODES) return -1;
        graphNodes.push_back(id);
        return (int)graphNodes.size() - 1;
    };

    const int sourceIndex = addNode(nodeId);
    const int destinationIndex = addNode(destination);
    if (sourceIndex < 0 || destinationIndex < 0) return false;

    for (const NeighborInfo& neighbor : neighbors) {
        if (!neighbor.online || now - neighbor.lastSeen > NEIGHBOR_TIMEOUT) continue;
        addNode(neighbor.nodeId);
    }

    for (const TopologyEdgeInfo& edge : topologyEdges) {
        if (now - edge.lastUpdatedAt > TOPOLOGY_ROUTE_MAX_AGE) continue;
        addNode(edge.sourceNodeId);
        addNode(edge.neighborNodeId);
    }

    const int n = (int)graphNodes.size();
    if (n <= 1) return false;

    const int INF = 1000000000;
    int distance[MAX_TOPOLOGY_GRAPH_NODES];
    int previous[MAX_TOPOLOGY_GRAPH_NODES];
    uint16_t hops[MAX_TOPOLOGY_GRAPH_NODES];
    bool used[MAX_TOPOLOGY_GRAPH_NODES];

    for (int i = 0; i < n; ++i) {
        distance[i] = INF;
        previous[i] = -1;
        hops[i] = 65535;
        used[i] = false;
    }
    distance[sourceIndex] = 0;
    hops[sourceIndex] = 0;

    for (int step = 0; step < n; ++step) {
        int current = -1;
        for (int i = 0; i < n; ++i) {
            if (used[i] || distance[i] == INF) continue;
            if (current < 0 || distance[i] < distance[current] ||
                (distance[i] == distance[current] && hops[i] < hops[current])) {
                current = i;
            }
        }
        if (current < 0) break;
        if (current == destinationIndex) break;
        used[current] = true;

        const String currentId = graphNodes[current];

        // The current node has direct, fresh RSSI/SNR measurements for its own
        // neighbors. These measurements are preferred to a remotely advertised
        // copy and also ensure the next physical hop is currently reachable.
        if (currentId == nodeId) {
            for (const NeighborInfo& neighbor : neighbors) {
                if (!neighbor.online || now - neighbor.lastSeen > NEIGHBOR_TIMEOUT) continue;
                if (isOutgoingLinkBlocked(neighbor.nodeId)) continue;
                int nextIndex = -1;
                for (int i = 0; i < n; ++i) {
                    if (graphNodes[i] == neighbor.nodeId) { nextIndex = i; break; }
                }
                if (nextIndex < 0 || used[nextIndex]) continue;

                const int candidateCost = distance[current] +
                                          topologyLinkCost(neighbor.lastRssi, neighbor.lastSnr);
                const uint16_t candidateHops = (uint16_t)(hops[current] + 1);
                if (candidateCost < distance[nextIndex] ||
                    (candidateCost == distance[nextIndex] && candidateHops < hops[nextIndex])) {
                    distance[nextIndex] = candidateCost;
                    previous[nextIndex] = current;
                    hops[nextIndex] = candidateHops;
                }
            }
        }

        // Remote directional edges are learned from authenticated topology
        // advertisements. They expire quickly for routing, even though the Part 1
        // topology store keeps them longer for status/history.
        //
        // CRITICAL FIRST-HOP RULE: when Dijkstra is running on this node, the
        // first physical hop must come ONLY from a currently live direct neighbor.
        // A stale self-origin topology edge must never resurrect a dead direct
        // link. The live-neighbor edges above are the authoritative local radio
        // view; remote topology remains useful only after the first hop.
        for (const TopologyEdgeInfo& edge : topologyEdges) {
            if (edge.sourceNodeId != currentId) continue;
            if (now - edge.lastUpdatedAt > TOPOLOGY_ROUTE_MAX_AGE) continue;
            if (currentId == nodeId) continue;

            int nextIndex = -1;
            for (int i = 0; i < n; ++i) {
                if (graphNodes[i] == edge.neighborNodeId) { nextIndex = i; break; }
            }
            if (nextIndex < 0 || used[nextIndex]) continue;

            const int candidateCost = distance[current] +
                                      topologyLinkCost(edge.lastRssi, edge.lastSnr);
            const uint16_t candidateHops = (uint16_t)(hops[current] + 1);
            if (candidateCost < distance[nextIndex] ||
                (candidateCost == distance[nextIndex] && candidateHops < hops[nextIndex])) {
                distance[nextIndex] = candidateCost;
                previous[nextIndex] = current;
                hops[nextIndex] = candidateHops;
            }
        }
    }

    if (distance[destinationIndex] == INF || previous[destinationIndex] < 0) return false;
    if (hops[destinationIndex] == 0 || hops[destinationIndex] > MAX_ROUTE_NODES - 1) return false;

    std::vector<String> reversed;
    int cursor = destinationIndex;
    while (cursor >= 0) {
        reversed.push_back(graphNodes[cursor]);
        if (cursor == sourceIndex) break;
        cursor = previous[cursor];
        if (reversed.size() > MAX_ROUTE_NODES) return false;
    }

    if (reversed.empty() || reversed.back() != nodeId) return false;

    route.reserve(reversed.size());
    for (int i = (int)reversed.size() - 1; i >= 0; --i) {
        route.push_back(reversed[i]);
    }

    totalCost = distance[destinationIndex];
    return route.size() >= 2 && route.back() == destination;
}

bool Node::findCachedRoute(const String& destination,
                           std::vector<String>& route) {
    unsigned long now = millis();

    int bestMetric = 9999;
    bool found = false;

    for (RouteEntry& entry : routes) {
        if (entry.destination != destination) continue;
        if (now - entry.learnedAt > ROUTE_CACHE_TIMEOUT) continue;
        if (routeIndex(entry.route, nodeId) < 0) continue;

        int index = routeIndex(entry.route, nodeId);
        if (index < 0 || index + 1 >= (int)entry.route.size()) continue;

        String next = entry.route[index + 1];
        if (!hasLiveNeighbor(next) || isOutgoingLinkBlocked(next)) continue;

        if (entry.metric < bestMetric) {
            bestMetric = entry.metric;
            route = entry.route;
            found = true;
        }
    }

    return found;
}

void Node::cacheRoute(const std::vector<String>& route) {
    if (route.size() < 2) return;
    if (routeIndex(route, nodeId) < 0) return;

    int metric = routeMetric(route);
    String destination = route.back();

    for (RouteEntry& entry : routes) {
        if (entry.destination == destination) {
            if (entry.metric >= metric || millis() - entry.learnedAt > ROUTE_CACHE_TIMEOUT) {
                entry.route = route;
                entry.learnedAt = millis();
                entry.metric = metric;
            }
            return;
        }
    }

    if (routes.size() >= MAX_ROUTE_CACHE) {
        routes.erase(routes.begin());
    }

    RouteEntry entry;
    entry.destination = destination;
    entry.route = route;
    entry.learnedAt = millis();
    entry.metric = metric;
    routes.push_back(entry);
}

void Node::invalidateRoute(const String& destination) {
    for (int i = (int)routes.size() - 1; i >= 0; --i) {
        if (routes[i].destination == destination) {
            routes.erase(routes.begin() + i);
        }
    }
}

bool Node::hasProcessedMessage(const String& messageId) const {
    for (const String& id : processedMessageIds) {
        if (id == messageId) return true;
    }
    return false;
}

bool Node::addProcessedMessage(const String& messageId) {
    if (messageId.length() == 0) return false;
    if (hasProcessedMessage(messageId)) return false;

    if (processedMessageIds.size() >= MAX_PROCESSED_IDS) {
        processedMessageIds.erase(processedMessageIds.begin());
    }

    processedMessageIds.push_back(messageId);
    return true;
}

bool Node::addTopologySeen(const String& messageId) {
    if (messageId.length() == 0) return false;

    const unsigned long now = millis();
    for (TopologySeenInfo& seen : topologySeenMessages) {
        if (seen.messageId == messageId) {
            return false;
        }
    }

    if (topologySeenMessages.size() >= MAX_TOPOLOGY_SEEN) {
        size_t oldest = 0;
        for (size_t i = 1; i < topologySeenMessages.size(); ++i) {
            if ((unsigned long)(now - topologySeenMessages[i].lastSeenAt) >
                (unsigned long)(now - topologySeenMessages[oldest].lastSeenAt)) {
                oldest = i;
            }
        }
        topologySeenMessages.erase(topologySeenMessages.begin() + oldest);
    }

    TopologySeenInfo seen;
    seen.messageId = messageId;
    seen.lastSeenAt = now;
    topologySeenMessages.push_back(seen);
    return true;
}

bool Node::addTopologyEdge(const String& sourceNodeId,
                            const String& neighborNodeId,
                            int rssi,
                            float snr,
                            uint32_t bootId,
                            uint32_t sequence) {
    if (sourceNodeId.length() == 0 || neighborNodeId.length() == 0 ||
        sourceNodeId == neighborNodeId || sourceNodeId == nodeId) {
        return false;
    }

    const unsigned long now = millis();

    for (TopologyEdgeInfo& edge : topologyEdges) {
        if (edge.sourceNodeId != sourceNodeId ||
            edge.neighborNodeId != neighborNodeId) {
            continue;
        }

        if (edge.bootId == bootId &&
            sequence != edge.sequence &&
            !topologySequenceNewer(sequence, edge.sequence)) {
            return false;
        }

        edge.lastRssi = rssi;
        edge.lastSnr = snr;
        edge.bootId = bootId;
        edge.sequence = sequence;
        edge.lastUpdatedAt = now;
        return true;
    }

    if (topologyEdges.size() >= MAX_TOPOLOGY_EDGES) {
        size_t oldest = 0;
        for (size_t i = 1; i < topologyEdges.size(); ++i) {
            if ((unsigned long)(now - topologyEdges[i].lastUpdatedAt) >
                (unsigned long)(now - topologyEdges[oldest].lastUpdatedAt)) {
                oldest = i;
            }
        }
        topologyEdges.erase(topologyEdges.begin() + oldest);
    }

    TopologyEdgeInfo edge;
    edge.sourceNodeId = sourceNodeId;
    edge.neighborNodeId = neighborNodeId;
    edge.lastRssi = rssi;
    edge.lastSnr = snr;
    edge.bootId = bootId;
    edge.sequence = sequence;
    edge.lastUpdatedAt = now;
    topologyEdges.push_back(edge);
    return true;
}

bool Node::addToVectorIfMissing(std::vector<String>& list, const String& value) {
    if (routeContains(list, value)) return false;
    list.push_back(value);
    return true;
}

bool Node::isDestination(const Message& message) const {
    return message.receiver == nodeId;
}

bool Node::isBroadcast(const Message& message) const {
    return message.messageType == "BROADCAST" || message.receiver.length() == 0;
}

void Node::printStatus() const {
    const unsigned long now = millis();
    int live = 0;
    for (const NeighborInfo& n : neighbors) if (n.online && now - n.lastSeen <= NEIGHBOR_TIMEOUT) live++;

    Serial.println();
    Serial.println("+================================================+");
    Serial.println("|              SENTINELNET STATUS                |");
    Serial.println("+================================================+");
    Serial.println(" Node      : " + nodeId);
    Serial.println(" Link      : " + String(live) + "/" + String(neighbors.size()) + " direct neighbors online");
    Serial.println(" Topology  : " + String(topologyEdges.size()) + " edges | " +
                   String(topologyOrigins.size()) + " origins | seq=" + String((unsigned long)topologySequence));
    Serial.println(" Routing   : " + String(routes.size()) + " cached routes | Dijkstra RSSI/SNR cost");
    Serial.println(" Storage   : queue=" + String(messageQueue.size()) +
                   " | stored=" + String(storedMessages.size()) +
                   " | pending=" + String(pendingMessages.size()));
    Serial.println(" Fragment  : TX=" + String(fragmentSessions.size()) +
                   " | RX=" + String(reassemblyBuffers.size()));

    Serial.println("------------------------------------------------");
    Serial.println(" DIRECT LINKS");
    if (neighbors.empty()) {
        Serial.println("  (none)");
    } else {
        for (const NeighborInfo& n : neighbors) {
            const unsigned long age = now - n.lastSeen;
            Serial.println("  " + shortId(n.nodeId) +
                           " | " + String(n.online && age <= NEIGHBOR_TIMEOUT ? "UP  " : "DOWN") +
                           " | RSSI=" + String(n.lastRssi) +
                           " | SNR=" + String(n.lastSnr, 1) +
                           " | age=" + String(age) + "ms");
        }
    }

    Serial.println("------------------------------------------------");
    Serial.println(" TOPOLOGY EDGES (up to 12)");
    if (topologyEdges.empty()) {
        Serial.println("  (none)");
    } else {
        size_t shown = 0;
        for (const TopologyEdgeInfo& edge : topologyEdges) {
            if (shown++ >= 12) break;
            Serial.println("  " + shortId(edge.sourceNodeId) + " -> " + shortId(edge.neighborNodeId) +
                           " | RSSI=" + String(edge.lastRssi) +
                           " | SNR=" + String(edge.lastSnr, 1) +
                           " | age=" + String(now - edge.lastUpdatedAt) + "ms");
        }
    }

    int custodyHeld = 0;
    for (const Message& m : storedMessages) if (m.status == "STORED_CUSTODY") custodyHeld++;
    Serial.println("------------------------------------------------");
    Serial.println(" CUSTODY   : " + String(custodyHeld) + " held locally");
    Serial.println(" Delivered : " + String(deliveredMessages.size()));
    Serial.println(" Alerts    : " + String(alertActive ? "ACTIVE" : "idle"));
    Serial.println("================================================");
}

void Node::setOnline(bool status) {
    isOnline = status;
}

void Node::reset() {
    noTone(SENTINELNET_BUZZER_PIN);
    digitalWrite(SENTINELNET_STATUS_LED_PIN, LOW);
    alertActive = false; alertToneOn = false;
    messageQueue.clear();
    storedMessages.clear();
    pendingMessages.clear();
    sentMessages.clear();
    sentHistory.clear();
    receivedHistory.clear();
    recentReceivedMessages.clear();
    processedMessageIds.clear();
    linkPenalties.clear();
    fragmentSessions.clear();
    reassemblyBuffers.clear();
    pendingBroadcasts.clear();
    pendingControlTx.clear();
    pendingSeenAck = Message();
    pendingSeenAckActive = false;
    pendingSeenAckCreatedAt = 0;
    pendingSeenAckNextAttemptAt = 0;
    pendingSeenAckAttempts = 0;
    activeFragmentTxMessageId = "";
    radioQuietUntil = 0;
    alertStartedAt = 0;
    alertPhaseAt = 0;
    alertDurationMs = 0;
    alertPulsePeriodMs = 0;
    alertFrequencyHz = 0;
    uiMenuActive = false;
    uiMessageViewActive = false;
    uiMode = UI_HOME;
    uiMenuIndex = 0;
    uiPriorityIndex = 0;
    uiMessageChoiceIndex = 0;
    uiActionIndex = 0;
    uiConfirmIndex = 0;
    uiViewMessagesIndex = 0;
    uiHistoryIndex = -1;
    uiSelectedHistoryMessageId = "";
    uiViewingSentHistory = false;
    uiViewingReceivedHistory = false;
    uiPendingContent = "";
    uiPendingPriority = "";
    uiPendingDestination = "";
    uiPendingBroadcast = false;
    uiReturnToMessageAfterTarget = false;
    uiDestinationFromMainMenu = false;
    uiNetworkMenuIndex = 0;
    uiNetworkListIndex = 0;
    uiNoticeActive = false;
    uiNetworkStatusActive = false;
    uiNetworkStatusUntil = 0;
    uiExpiryMessageId = "";
    uiExpiryLastSecond = ULONG_MAX;
    lastFragmentTxAt = 0;
    lastLocalMessageAt = 0;
    localMessageCooldownActive = false;
    lastDisplayAt = 0;
    uiMessageViewActive = false;
    uiReturnToMessageAfterTarget = false;
    uiMessagePage = 0;
    uiMessagePageCount = 1;
    uiMessageViewStartedAt = 0;
    uiMessageNextPageAt = 0;
    uiExpiryMessageId = "";
    uiExpiryLastSecond = ULONG_MAX;
    routes.clear();
    neighbors.clear();
    topologyEdges.clear();
    topologyOrigins.clear();
    topologySeenMessages.clear();
    deliveredMessages.clear();
    topologyBootId ^= (uint32_t)micros() ^ (uint32_t)random(1, 0x7FFFFFFF);
    if (topologyBootId == 0) topologyBootId = 1;
    topologySequence = 1;
    topologyPartIndex = 0;
    lastHelloAt = 0;
    nextHelloAt = millis() + 1000UL;
    lastTopologyAt = 0;
    nextTopologyAt = millis() + 1000UL;
    log("local state reset");
}

void Node::log(const String& text) const {
    const unsigned long seconds = millis() / 1000UL;
    Serial.println("[SN " + shortId(nodeId) + "][+" + String(seconds) + "s] " + text);
}
