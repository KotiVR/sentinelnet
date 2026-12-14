#ifndef MESSAGE_H
#define MESSAGE_H

#include <Arduino.h>
#include <vector>

// Transport-level limits shared by sender planning and receiver validation.
// 32 raw UTF-8 bytes leave substantial room for v2 metadata, HMAC,
// route/visited fields, and percent-encoding expansion.
static const size_t SENTINELNET_DEFAULT_FRAGMENT_PAYLOAD_BYTES = 32;
// The logical message ceiling is intentionally aligned with the bounded
// reassembly RAM budget in Node. Oversized logical messages fail before any
// fragment is transmitted instead of failing part-way through reassembly.
static const size_t SENTINELNET_MAX_LOGICAL_MESSAGE_BYTES = 4096;
static const uint16_t SENTINELNET_MAX_FRAGMENT_COUNT = 128;

struct Message {
    String messageId;
    String sender;
    String receiver;
    String nextHop;
    String lastHop;
    String content;
    std::vector<String> visited;
    std::vector<String> route;
    String status;
    bool acknowledged;
    uint8_t broadcastReceivedCount;
    String messageType;
    String ackFor;

    // Fragment transport metadata (included in the authenticated wire body).
    String fragmentGroupId;
    uint16_t fragmentIndex;   // zero-based
    uint16_t fragmentCount;
    bool fragmented;
    String priority;
    int ttl;
    int initialTtl;
    unsigned long createdAt;
    unsigned long lastSentAt;
    uint8_t hopCount;
    uint8_t maximumRetries;
    uint8_t retryCount;

    // Runtime-only marker: a retransmission from this same node must not consume
    // another routing TTL hop. This field is intentionally not serialized.
    bool retrySameHop;

    // Runtime-only counter for store-and-forward backoff. This is not serialized
    // and is reset when a stored packet is actually released for transmission.
    uint8_t storeRetryCount;

    // Runtime-only: the next hop that most recently failed for this copy. It is
    // not serialized. The current forwarding node uses the value as a short-lived
    // per-message hint so an immediate reroute does not select the same bad hop.
    String failedNextHop;

    Message();
    Message(const String& srcSender, const String& dstReceiver, const String& body, int initialTtl = 5);
};

String normalizePriority(const String& priority);
String classifyPriority(const String& content, const String& requestedPriority = "");
int priorityValue(const String& priority);
String generateMessageId(const String& nodeId, const char* prefix = "MSG");

// Returns the number of UTF-8 code points in text.
size_t utf8CodePointCount(const String& text);

// Splits text without breaking a UTF-8 sequence. maxChars is a Unicode
// code-point limit and is retained for compatibility with the earlier helper.
std::vector<String> splitMessageText(const String& text, size_t maxChars = 70);

// Splits text into raw UTF-8 byte-budgeted chunks. A chunk never ends in the
// middle of a UTF-8 code point. This is the preferred transport helper because
// the LoRa wire limit is byte-oriented, not character-oriented.
std::vector<String> splitMessageUtf8Bytes(
    const String& text,
    size_t maxBytes = SENTINELNET_DEFAULT_FRAGMENT_PAYLOAD_BYTES
);

// Builds independent DATA messages from an original logical message.
// The original message is not modified. Each returned fragment has:
//   - a shared fragmentGroupId (the original message ID by default)
//   - a unique messageId for per-fragment ACK/retry tracking
//   - zero-based fragmentIndex
//   - the total fragmentCount
//   - fragmented=true
// The route/priority/TTL metadata is copied from the original so later
// transport stages can reuse the normal routing machinery.
std::vector<Message> buildMessageFragments(
    const Message& original,
    size_t maxPayloadBytes = SENTINELNET_DEFAULT_FRAGMENT_PAYLOAD_BYTES
);

#endif
