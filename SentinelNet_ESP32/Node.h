#ifndef NODE_H
#define NODE_H

#include <Arduino.h>
#include <Preferences.h>
#include <vector>
#include "Message.h"
#include "Routing.h"
#include "Display.h"

struct NeighborInfo {
    String nodeId;
    int lastRssi;
    float lastSnr;
    unsigned long lastSeen;
    unsigned long offlineSince;
    unsigned long lastHelloLogAt;
    bool offlineSinceValid;
    bool online;
};

// Human-friendly display label learned from a node's HELLO packet.
// The technical node ID remains the authoritative network identity.
struct NodeLabelInfo {
    String nodeId;
    String friendlyName;
    unsigned long lastSeen;
};

// Short-lived local reliability memory for an outgoing RF link. A failed link is
// quarantined for a bounded interval instead of being treated as permanently dead.
struct LinkPenaltyInfo {
    String fromNodeId;
    String toNodeId;
    uint8_t failureStreak;
    unsigned long lastFailureAt;
    unsigned long blockedUntil;
};

// A topology edge is directional: sourceNodeId is the node that measured
// neighborNodeId. RSSI/SNR therefore describe sourceNodeId <- neighborNodeId,
// not a guaranteed symmetric radio link.
struct TopologyEdgeInfo {
    String sourceNodeId;
    String neighborNodeId;
    int lastRssi;
    float lastSnr;
    uint32_t bootId;
    uint32_t sequence;
    unsigned long lastUpdatedAt;
};

struct TopologyOriginInfo {
    String nodeId;
    uint32_t bootId;
    uint32_t latestSequence;
    unsigned long lastUpdatedAt;
    unsigned long lastLoggedAt;
};

struct TopologySeenInfo {
    String messageId;
    unsigned long lastSeenAt;
};

class Node {
public:

    struct FragmentSendSession {
        String groupId;
        String receiver;
        String priority;
        int initialTtl;
        unsigned long createdAt;
        std::vector<String> contents;
        std::vector<String> route;
        String transportType;
        bool broadcast;
        uint16_t nextIndex;
        uint16_t fragmentCount;
        uint16_t activeFragmentIndex;
        String activeFragmentMessageId;
        bool waitingForFragmentAck;
        bool waitingForStoredFragment;
        bool waitingForCompletion;
        unsigned long nextFragmentNotBefore;
        uint8_t maximumRetries;
    };

    struct ReassemblyBuffer {
        String groupId;
        String sender;
        String receiver;
        String priority;
        int initialTtl;
        unsigned long createdAt;
        unsigned long lastUpdatedAt;
        std::vector<String> fragments;
        std::vector<bool> received;
        uint16_t fragmentCount;
        uint16_t receivedCount;
        std::vector<String> route;
        uint8_t hopCount;
        bool complete;
        bool completionPending;
        unsigned long completionNotBefore;
    };

    // Lightweight UI history for recent user-originated sends. This is intentionally
    // separate from sentMessages: transport records are temporary ACK/retry state,
    // while this list is user-facing history and is not subject to message expiry.
    struct SentHistoryEntry {
        String messageId;
        String destination;
        String priority;
        String content;
        String status;
        unsigned long createdAt;
        bool broadcast;
    };
    // Persistent-for-runtime history for recently received logical messages.
    // These records are intentionally independent from alertMessage: alertMessage
    // is the live/expiring notification state, while receivedHistory is a user
    // history record that remains viewable until reset/power loss.
    struct ReceivedHistoryEntry {
        String messageId;
        String sender;
        String priority;
        String content;
        unsigned long createdAt;
        unsigned long receivedAt;
        bool fragmented;
        bool seen;
    };
    // Rolling home-screen counter. This is intentionally separate from the
    // 8-entry received-history list so the 30-minute count is not capped by
    // the amount of message history retained for browsing. Each logical
    // message is tracked once and naturally falls out 30 minutes after local
    // receipt.
    struct RecentReceivedRecord {
        String messageId;
        unsigned long receivedAt;
    };
    static const uint8_t MAX_NEIGHBORS = 32;
    static const uint8_t MAX_TOPOLOGY_EDGES = 64;
    static const uint8_t MAX_TOPOLOGY_ORIGINS = 24;
    static const uint8_t MAX_TOPOLOGY_SEEN = 48;
    static const uint8_t MAX_TOPOLOGY_RECORDS_PER_PACKET = 4;
    static const uint8_t MAX_TOPOLOGY_GRAPH_NODES = 64;
    static const uint8_t MAX_LINK_PENALTIES = 24;
    static const uint8_t MAX_ROUTE_NODES = 20;
    static const uint8_t MAX_ROUTE_CACHE = 16;
    static const uint16_t MAX_PROCESSED_IDS = 128;
    static const uint8_t MAX_QUEUE = 24;
    static const uint8_t MAX_STORED = 16;
    static const uint8_t MAX_PENDING = 12;
    static const uint8_t MAX_SENT = 24;
    static const uint8_t MAX_SENT_HISTORY = 8;
    static const uint8_t MAX_RECEIVED_HISTORY = 8;
    static const uint8_t MAX_RECENT_RECEIVED_TRACKED = 64;
    static const uint8_t MAX_FRAGMENT_SESSIONS = 3;
    static const uint8_t MAX_REASSEMBLY_BUFFERS = 4;
    static const uint16_t MAX_FRAGMENT_COUNT = SENTINELNET_MAX_FRAGMENT_COUNT;
    static const size_t MAX_REASSEMBLED_CONTENT_BYTES = SENTINELNET_MAX_LOGICAL_MESSAGE_BYTES;
    static const unsigned long REASSEMBLY_TIMEOUT = 900000; // upper bound; actual expiry follows priority

    String nodeId;
    String friendlyName;
    bool isOnline;

    std::vector<NeighborInfo> neighbors;
    std::vector<NodeLabelInfo> nodeLabels;
    std::vector<TopologyEdgeInfo> topologyEdges;
    std::vector<TopologyOriginInfo> topologyOrigins;
    std::vector<TopologySeenInfo> topologySeenMessages;
    std::vector<LinkPenaltyInfo> linkPenalties;
    std::vector<String> deliveredMessages;
    std::vector<Message> messageQueue;
    std::vector<Message> storedMessages;
    std::vector<Message> pendingMessages;
    std::vector<Message> sentMessages;
    std::vector<SentHistoryEntry> sentHistory;
    std::vector<ReceivedHistoryEntry> receivedHistory;
    std::vector<RecentReceivedRecord> recentReceivedMessages;
    std::vector<String> processedMessageIds;
    std::vector<RouteEntry> routes;

    // Persistent local configuration. These settings only affect the node's
    // user interface and alert hardware; transport/routing protocol constants
    // remain compiled and protected.
    bool settingsAutoName;
    String settingsCustomName;
    bool settingsBuzzerEnabled;
    bool settingsLedEnabled;
    bool settingsAlertRepeatEnabled;
    uint8_t settingsDisplayContrast;
    uint8_t settingsBatteryDisplayStyle;
    bool settingsAutoPageEnabled;
    uint8_t settingsPageSeconds;
    bool settingsShowExpiryEnabled;
    uint8_t settingsSendDelaySeconds;
    bool settingsTestAlertActive;
    unsigned long settingsTestAlertUntil;
    std::vector<String> knownNodeRoster;
    bool knownNodeRosterDirty;
    unsigned long knownNodeRosterSaveAt;

    Node();

    void beginRadio(long frequency = 433E6, int ss = 5, int rst = 14, int dio0 = 26);
    void tick();
    void receivePacket(const String& packet);
    void receiveMessage(Message message);

    Message createAndSend(const String& receiver,
                          const String& content,
                          const String& requestedPriority = "",
                          int ttl = -1);

    Message createAndBroadcast(const String& content,
                                const String& requestedPriority = "",
                                int ttl = 5);

    void sendMessage(Message& message);
    void printStatus() const;
    void setOnline(bool status);
    void reset();
    void acknowledgeCurrentAlert();
    void processPendingSeenAck();

    // Friendly UI name. This never replaces nodeId on the wire.
    void setFriendlyName(const String& name);
    String getFriendlyName() const;

    // Five-button OLED UI controls. PREV/NEXT navigate, SELECT confirms,
    // BACK cancels/returns, and SOS is handled as a dedicated emergency hold.
    void uiPreviousDestination();
    void uiNextDestination();
    void uiSelectDestination();
    void uiBack();
    void uiTriggerEmergencySOS();
    void uiSelectOrAcknowledge(); // compatibility wrapper
    String uiSelectedDestination() const;
    bool uiSelectionActive() const;

private:
    std::vector<FragmentSendSession> fragmentSessions;
    std::vector<ReassemblyBuffer> reassemblyBuffers;

    static const unsigned long HELLO_INTERVAL = 5000;
    static const unsigned long TOPOLOGY_INTERVAL = 12000;
    static const unsigned long TOPOLOGY_EDGE_TIMEOUT = 120000;
    static const unsigned long TOPOLOGY_PACKET_MAX_AGE = 60000;
    static const unsigned long TOPOLOGY_ROUTE_MAX_AGE = 60000;
    static const unsigned long TOPOLOGY_CUSTODY_MAX_AGE = 600000; // 10 min last-known-neighbor memory
    static const unsigned long NEIGHBOR_TIMEOUT = 45000; // direct RF liveness: HELLO every 5s, tolerate missed/contended intervals
    static const unsigned long KNOWN_OFFLINE_RETENTION_MS = 300000UL; // keep offline direct peers visible for 5 min after going offline
    static const unsigned long NORMAL_MESSAGE_TIMEOUT = 600000; // 10 min
    static const unsigned long HIGH_MESSAGE_TIMEOUT = 900000;   // 15 min
    static const unsigned long SOS_MESSAGE_TIMEOUT = 300000;    // 5 min
    static const unsigned long ACK_TIMEOUT_DIRECT = 2200;
    static const unsigned long ACK_TIMEOUT_PER_HOP = 650;
    static const unsigned long ACK_TIMEOUT_MAX = 5000;
    static const uint8_t DEFAULT_MAX_RETRIES = 6;
    // Guard interval between an ACK and the next DATA fragment. Tuned for
    // faster stop-and-wait delivery while retaining collision protection.
    static const unsigned long FRAGMENT_GUARD_MS = 350;
    static const uint8_t ROUTE_DISCOVERY_TTL = MAX_ROUTE_NODES - 1;
    static const unsigned long ROUTE_DISCOVERY_TIMEOUT = 3000;
    static const unsigned long STORE_RETRY_BASE_MS = 2000;
    static const unsigned long STORE_RETRY_MAX_MS = 30000;
    static const unsigned long ROUTE_CACHE_TIMEOUT = 30000;
    static const unsigned long MAINTENANCE_INTERVAL = 100;
    // Human-readable OLED timing: give each message page enough time to read.
    static const unsigned long UI_SEEN_ACK_DISPLAY_MS = 10000;
    static const unsigned long UI_SEEN_CONFIRM_DISPLAY_MS = 6000;
    static const unsigned long UI_DESTINATION_CONFIRM_DISPLAY_MS = 3000;
    // User-originated application messages are rate-limited to prevent
    // accidental spam/congestion. SOS is allowed through immediately.
    static const unsigned long DEFAULT_LOCAL_MESSAGE_COOLDOWN_MS = 10000;
    static const unsigned long SOS_HOLD_MS = 1500;
    // Short RF quiet window after receiving a fragment. Immediate ACK/CUSTODY_ACK
    // responses may transmit during this window; background/control traffic waits.
    static const unsigned long RF_QUIET_WINDOW_MS = 450;
    static const unsigned long SEEN_ACK_HOLD_TIMEOUT_MS = 120000;
    // End-to-end SEEN reliability. The same logical SEEN_ACK transaction is
    // retried with a fresh return route, so an intermediate hop may recover
    // from a lost control packet without making the user press SEEN again.
    static constexpr uint8_t SEEN_ACK_MAX_ATTEMPTS = 4;
    static constexpr unsigned long SEEN_ACK_RETRY_BASE_MS = 1000;
    static constexpr unsigned long SEEN_ACK_RETRY_MAX_MS = 4000;
    // After three unanswered ACK timeouts, try a different route before burning
    // through the full retry budget. This gives a slightly unreliable LoRa link
    // more chances to recover while still failing over well before max retries.
    static const uint8_t LINK_REROUTE_AFTER_RETRIES = 3;
    static const unsigned long LINK_QUARANTINE_BASE_MS = 20000;
    static const unsigned long LINK_QUARANTINE_MAX_MS = 60000;

    // Battery monitor: 98k/98k divider into GPIO34. The calibration factor
    // was measured against the actual prototype battery/ESP32 ADC setup.
    static const uint8_t BATTERY_ADC_PIN = 34;
    static const uint8_t BATTERY_ADC_SAMPLES = 32;
    static const unsigned long BATTERY_UPDATE_INTERVAL_MS = 5000;
    static constexpr float BATTERY_VOLTAGE_CAL_FACTOR = 2.027f;

    long radioFrequency;
    int radioSs;
    int radioRst;
    int radioDio0;
    unsigned long lastHelloAt;
    unsigned long nextHelloAt;
    unsigned long lastTopologyAt;
    unsigned long nextTopologyAt;
    unsigned long lastTopologyLogAt;
    size_t lastTopologyLoggedLiveCount;
    uint32_t topologyBootId;
    uint32_t topologySequence;
    uint8_t topologyPartIndex;
    unsigned long lastMaintenanceAt;
    unsigned long lastBatteryReadAt;
    float batteryVoltage;
    uint8_t batteryPercent;
    bool batteryReadingValid;
    unsigned long lastFragmentTxAt;
    unsigned long lastLocalMessageAt;
    bool localMessageCooldownActive;
    unsigned long radioQuietUntil;
    String activeFragmentTxMessageId;
    bool alertActive;
    bool alertToneOn;
    // Local delivery time for the currently displayed/alerted message. This is
    // deliberately separate from Message::createdAt, which remains the original
    // transport timestamp used for store-and-forward expiry.
    unsigned long alertStartedAt;
    unsigned long alertPhaseAt;
    unsigned long alertDurationMs;
    unsigned long alertPulsePeriodMs;
    unsigned int alertFrequencyHz;
    Message alertMessage;
    Message pendingSeenAck;
    bool pendingSeenAckActive;
    unsigned long pendingSeenAckCreatedAt;
    unsigned long pendingSeenAckNextAttemptAt;
    uint8_t pendingSeenAckAttempts;
    SentinelDisplay display;
    unsigned long lastDisplayAt;

    static const uint8_t MAX_UI_DESTINATIONS = 32;
    static const uint8_t MAX_NODE_LABELS = 32;
    String uiCommittedDestination;
    int uiHighlightIndex;
    bool uiMenuActive;
    std::vector<String> uiDestinations;

    // Level 3 message viewer state. The existing alertMessage holds the
    // completed logical message, so no second full-size message buffer is
    // allocated just for the OLED.
    bool uiMessageViewActive;
    size_t uiMessagePage;
    size_t uiMessagePageCount;
    unsigned long uiMessageViewStartedAt;
    unsigned long uiMessageNextPageAt;

    // Level 5 network-status display. This is a lightweight UI overlay; it
    // never owns or duplicates the message-routing state.
    bool uiNetworkStatusActive;
    String uiNetworkState;
    String uiNetworkDestination;
    String uiNetworkRoute;
    String uiNetworkDetail;
    unsigned long uiNetworkStatusUntil;

    // Human-readable, persistent notice overlay used for confirmations such as
    // SEEN_ACK. It has priority over transient network/idle status until it
    // expires or the user interacts with the UI.
    bool uiNoticeActive;
    String uiNoticeTitle;
    String uiNoticeLine1;
    String uiNoticeLine2;
    String uiNoticeLine3;
    unsigned long uiNoticeUntil;

    // Level 4 stored/custody expiration display. The timer is derived from the
    // same createdAt + priority timeout already enforced by the store logic.
    String uiExpiryMessageId;
    unsigned long uiExpiryLastSecond;

    enum UiMode : uint8_t {
        UI_HOME = 0,
        UI_MAIN_MENU,
        UI_VIEW_MESSAGES_MENU,
        UI_RECEIVED_HISTORY_LIST,
        UI_RECENT_RECEIVED_LIST,
        UI_SENT_HISTORY_LIST,
        UI_DESTINATION_MENU,
        UI_PRIORITY_MENU,
        UI_MESSAGE_MENU,
        UI_CONFIRM_MENU,
        UI_MESSAGE_VIEW,
        UI_MESSAGE_ACTIONS,
        UI_NETWORK_SCREEN,
        UI_NETWORK_OVERVIEW,
        UI_DIRECT_NODES_LIST,
        UI_KNOWN_NODES_LIST,
        UI_STORED_MESSAGES_LIST,
        UI_FRAGMENT_LIST,
        UI_ROUTES_LIST,
        UI_SETTINGS_SCREEN,
        UI_SETTINGS_IDENTITY,
        UI_SETTINGS_ALERTS,
        UI_SETTINGS_DISPLAY,
        UI_SETTINGS_MESSAGE_UI,
        UI_SETTINGS_SYSTEM,
        UI_SETTINGS_ABOUT,
        UI_CUSTOM_MESSAGE_HELP
    };
    UiMode uiMode;
    int uiMenuIndex;
    int uiPriorityIndex;
    int uiMessageChoiceIndex;
    int uiActionIndex;
    int uiConfirmIndex;
    int uiViewMessagesIndex;
    int uiHistoryIndex;
    String uiSelectedHistoryMessageId;
    bool uiViewingSentHistory;
    bool uiViewingReceivedHistory;
    bool uiOpenedFromRecentReceived;
    String uiPendingContent;
    String uiPendingPriority;
    String uiPendingDestination;
    bool uiPendingBroadcast;
    bool uiReturnToMessageAfterTarget;
    bool uiDestinationFromMainMenu;
    int uiNetworkMenuIndex;
    int uiNetworkListIndex;
    int uiSettingsSectionIndex;
    int uiSettingsItemIndex;

    void rebuildUiDestinations();
    void renderUiMode();
    void renderUiViewMessagesMenu();
    void renderUiReceivedHistoryList();
    void renderUiRecentReceivedList();
    void renderUiSentHistoryList();
    void openUiHistoryMessage(size_t index);
    void openUiReceivedHistoryMessage(size_t index);
    void openUiRecentReceivedMessage(size_t recentIndex);
    std::vector<size_t> recentReceivedHistoryIndices() const;
    int recentReceivedCount() const;
    void recordSentHistory(const Message& message);
    void recordReceivedHistory(const Message& message);
    void recordRecentReceivedMessage(const String& messageId, unsigned long receivedAt);
    void updateSentHistoryStatus(const Message& message, const String& status);
    bool isActiveUnseenReceivedHistory(const ReceivedHistoryEntry& entry) const;
    void markReceivedHistorySeen(const String& historyId);
    void renderUiList(const String& title, const std::vector<String>& items, int selected, const String& footer = "P/N MOVE  SEL OK");
    void beginUiSendFlow(bool broadcast);
    void chooseUiPriority();
    void chooseUiMessage();
    void showUiConfirm();
    void executeUiSend();
    void renderUiMainMenu();
    void renderUiNetworkScreen();
    void renderUiNetworkOverview();
    void renderUiDirectNodesList();
    void renderUiKnownNodesList();
    void renderUiStoredMessagesList();
    void renderUiFragmentList();
    void renderUiRoutesList();
    void renderUiSettingsScreen();
    void renderUiSettingsIdentity();
    void renderUiSettingsAlerts();
    void renderUiSettingsDisplay();
    void renderUiSettingsMessageUi();
    void renderUiSettingsSystem();
    void renderUiSettingsAbout();
    void updateBatteryMonitor(bool force = false);
    float batteryPercentFromVoltage(float voltage) const;
    void handleUiSettingsSelect();
    void handleUiSettingsValueCycle(int direction);
    int settingsSectionItemCount() const;
    int settingsItemCount(UiMode mode) const;
    void loadSettings();
    void saveSettings() const;
    void resetSettingsToDefaults();
    void applySettingsToDisplay();
    void runSettingsAlertTest();
    void updateSettingsTestAlert();
    unsigned long messagePageIntervalMs() const;
    unsigned long messageSendDelayMs() const;
    void rememberKnownNode(const String& id);
    int nodeNumberForId(const String& id) const;
    String autoNodeLabelForId(const String& id) const;
    void refreshAutomaticFriendlyName();
    int knownNodeCountForUi() const;
    std::vector<String> knownNodeIdsForUi() const;
    unsigned long offlineNeighborRemainingSeconds(const String& id) const;
    int networkUiItemCount(UiMode mode) const;
    void showUiNetworkItemDetails();
    String uiQuickMessage(size_t index) const;
    size_t uiQuickMessageCount() const;
    void renderUiDestinationMenu();
    void renderUiMessagePage();
    bool renderUiExpiryCountdown();
    bool renderUiNetworkStatus();
    bool renderUiNotice();
    void setUiNotice(const String& title,
                     const String& line1 = "",
                     const String& line2 = "",
                     const String& line3 = "",
                     unsigned long durationMs = 5000UL);
    void setUiNetworkStatus(const String& state,
                            const String& destination = "",
                            const String& route = "",
                            const String& detail = "",
                            unsigned long durationMs = 5000UL);

    void sendHello();
    void learnNodeLabel(const String& id, const String& name);
    String displayNodeLabel(const String& id) const;
    String displayRouteLabels(const String& route) const;
    std::vector<String> composeRouteViaCurrent(const std::vector<String>& existingRoute,
                                               const std::vector<String>& tailRoute) const;
    bool isSafeRouteReplacement(const std::vector<String>& existingRoute,
                                const std::vector<String>& candidateRoute) const;
    bool buildReturnRoute(const std::vector<String>& forwardRoute,
                          const String& originalSender,
                          std::vector<String>& returnRoute) const;
    void maintenance();

    struct PendingBroadcast {
        Message message;
        unsigned long sendAt;
    };
    struct PendingControlTx {
        Message message;
        unsigned long sendAt;
        uint8_t attempts;
    };
    static const uint8_t MAX_PENDING_BROADCASTS = 6;
    static const uint8_t MAX_PENDING_CONTROL_TX = 8;
    static const uint8_t MAX_CONTROL_TX_ATTEMPTS = 3;
    static const unsigned long CONTROL_TX_RETRY_BASE_MS = 120;
    static const unsigned long CONTROL_TX_QUIET_DELAY_MS = 60;
    std::vector<PendingBroadcast> pendingBroadcasts;
    std::vector<PendingControlTx> pendingControlTx;
    void updateReceiverAlert();
    void startReceiverAlert(const Message& message);

    void handleHello(const Message& message, int rssi, float snr);
    void handleTopology(Message message);
    void sendTopology();
    void releaseStoredForReachableNeighbor(const String& neighborId);
    void handleRouteRequest(Message message);
    void handleRouteReply(Message message);
    void handleData(Message message);
    void handleAck(Message message);
    void sendSeenAckConfirmation(const Message& seenAck);
    void sendCustodyAck(const Message& custodyMessage);
    void handleBroadcast(Message message);

    void initiateRouteDiscovery(Message& message);
    Message makeRouteRequest(const Message& original);
    Message makeRouteReply(const Message& request);

    bool findCachedRoute(const String& destination, std::vector<String>& route);
    bool findTopologyRoute(const String& destination, std::vector<String>& route, int& totalCost) const;
    bool isOutgoingLinkBlocked(const String& nextHop) const;
    void recordOutgoingLinkFailure(const String& nextHop);
    void clearOutgoingLinkFailure(const String& nextHop);
    bool tryAlternativeRouteAfterFailure(Message& message, const String& failedNextHop);
    bool findCustodyRoute(const String& destination, std::vector<String>& route, String& custodian, int& totalCost) const;
    bool isTopologyOriginFresh(const String& destination) const;
    void cacheRoute(const std::vector<String>& route);
    void invalidateRoute(const String& destination);

    bool prepareNextHop(Message& message);
    bool hasLiveNeighbor(const String& neighborId) const;
    bool hasKnownNeighbor(const String& neighborId) const;
    unsigned long messageTimeout(const Message& message) const;
    void addNeighbor(const String& neighborId, int rssi, float snr);
    bool hasProcessedMessage(const String& messageId) const;
    bool isDestination(const Message& message) const;
    bool isBroadcast(const Message& message) const;

    bool enqueuePriority(Message message);
    void processQueue();
    bool getNextMessage(Message& selected);

    bool queueReadyMessage(Message& message);
    bool startFragmentSession(Message& message);
    bool buildFragmentContents(const Message& message, std::vector<String>& parts);
    bool queueNextFragment(FragmentSendSession& session);
    void advanceFragmentSessions();
    FragmentSendSession* findFragmentSession(const String& groupId);
    void finishFragmentSession(const String& groupId);
    void handleFragmentAtDestination(const Message& message);
    void handleBroadcastFragment(Message message);
    void scheduleFragmentCompletion(ReassemblyBuffer& buffer);
    void processPendingFragmentCompletions();
    void sendFragmentCompletion(const ReassemblyBuffer& buffer);
    ReassemblyBuffer* findReassemblyBuffer(const String& groupId, const String& sender);
    void cleanupReassemblyBuffers();

    void deliverMessage(const Message& message, bool sendAck = true);
    void createAndSendAck(const Message& dataMessage);
    void forwardMessage(Message message);
    void rerouteOrStore(Message message);

    void retryUnacknowledgedMessages();
    void retryStoredMessages();
    void retryPendingRouteDiscovery();

    void cleanupExpiredState();
    void cleanupTopologyState();
    void markNeighborStates();
    bool fragmentTrafficActive() const;
    bool fragmentGroupHasInFlightTransport(const String& groupId) const;
    bool radioBackgroundTxQuiet() const;

    void broadcastPacket(Message& message);
    void scheduleBroadcastForward(const Message& message, unsigned long delayMs);
    void processPendingBroadcasts();
    void queueControlTx(const Message& message, unsigned long delayMs = 0);
    void processPendingControlTx();
    enum TxResult : uint8_t { TX_SENT = 1, TX_RADIO_FAILED = 2, TX_ENCODING_FAILED = 3 };
    TxResult sendLoRaPacket(Message& message);
    unsigned long ackTimeoutFor(const Message& message) const;
    unsigned long storeRetryInterval(const Message& message) const;
    bool isControlTraffic(const Message& message) const;

    String buildAutomaticNodeId() const;
    String shortId(const String& id) const;

    bool addProcessedMessage(const String& messageId);
    bool addTopologySeen(const String& messageId);
    bool addTopologyEdge(const String& sourceNodeId,
                         const String& neighborNodeId,
                         int rssi,
                         float snr,
                         uint32_t bootId,
                         uint32_t sequence);
    void cleanupLinkPenalties();
    bool addToVectorIfMissing(std::vector<String>& list, const String& value);

    void log(const String& text) const;
};

#endif
