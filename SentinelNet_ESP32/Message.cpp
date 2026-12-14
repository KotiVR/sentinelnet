#include "Message.h"

// Count the number of bytes occupied by one UTF-8 code point.
static size_t utf8Width(uint8_t c) {
    if ((c & 0x80) == 0) return 1;
    if ((c & 0xE0) == 0xC0) return 2;
    if ((c & 0xF0) == 0xE0) return 3;
    if ((c & 0xF8) == 0xF0) return 4;
    return 1;
}

static bool hasValidUtf8Continuation(const String& text, size_t start, size_t width) {
    if (start + width > text.length()) return false;
    for (size_t i = 1; i < width; ++i) {
        uint8_t c = (uint8_t)text[start + i];
        if ((c & 0xC0) != 0x80) return false;
    }
    return true;
}

size_t utf8CodePointCount(const String& text) {
    size_t count = 0;
    for (size_t i = 0; i < text.length();) {
        size_t width = utf8Width((uint8_t)text[i]);
        if (width == 0 || i + width > text.length() || !hasValidUtf8Continuation(text, i, width)) {
            width = 1;
        }
        i += width;
        ++count;
    }
    return count;
}

std::vector<String> splitMessageText(const String& text, size_t maxChars) {
    std::vector<String> parts;
    if (maxChars == 0) return parts;

    String part;
    size_t count = 0;

    for (size_t i = 0; i < text.length();) {
        size_t width = utf8Width((uint8_t)text[i]);
        if (width == 0 || i + width > text.length() || !hasValidUtf8Continuation(text, i, width)) {
            width = 1;
        }

        if (count >= maxChars) {
            parts.push_back(part);
            part = "";
            count = 0;
        }

        part += text.substring(i, i + width);
        i += width;
        ++count;
    }

    if (part.length() || parts.empty()) parts.push_back(part);
    return parts;
}

std::vector<String> splitMessageUtf8Bytes(const String& text, size_t maxBytes) {
    std::vector<String> parts;
    if (maxBytes == 0) return parts;

    String part;
    size_t partBytes = 0;

    for (size_t i = 0; i < text.length();) {
        size_t width = utf8Width((uint8_t)text[i]);
        if (width == 0 || i + width > text.length() || !hasValidUtf8Continuation(text, i, width)) {
            width = 1;
        }

        // Do not split a multi-byte code point, and do not emit an empty part.
        if (partBytes > 0 && partBytes + width > maxBytes) {
            parts.push_back(part);
            part = "";
            partBytes = 0;
        }

        // If maxBytes is smaller than one code point, keep the code point intact
        // rather than corrupting UTF-8. With the project default (32), this path
        // is only relevant to an explicitly tiny caller-provided limit.
        part += text.substring(i, i + width);
        partBytes += width;
        i += width;

        if (partBytes >= maxBytes && i < text.length()) {
            parts.push_back(part);
            part = "";
            partBytes = 0;
        }
    }

    if (part.length() || parts.empty()) parts.push_back(part);
    return parts;
}

static uint32_t messageCounter = 0;

static String upperCopy(String value) {
    value.toUpperCase();
    return value;
}

String normalizePriority(const String& priority) {
    String p = upperCopy(priority);
    if (p == "SOS") return "SOS";
    if (p == "HIGH") return "HIGH";
    return "NORMAL";
}

int priorityValue(const String& priority) {
    String p = normalizePriority(priority);
    if (p == "SOS") return 3;
    if (p == "HIGH") return 2;
    return 1;
}

String classifyPriority(const String& content, const String& requestedPriority) {
    if (requestedPriority.length() > 0) return normalizePriority(requestedPriority);

    String text = upperCopy(content);

    const char* sosWords[] = {
        "SOS", "CRITICAL", "LIFE THREAT", "LIFE-THREAT",
        "UNCONSCIOUS", "NOT BREATHING", "SEVERE BLEEDING",
        "FIRE", "TRAPPED", "CARDIAC"
    };

    for (const char* word : sosWords) {
        if (text.indexOf(word) >= 0) return "SOS";
    }

    const char* highWords[] = {
        "URGENT", "INJURED", "ACCIDENT", "EMERGENCY",
        "HELP", "DANGER", "MEDICAL"
    };

    for (const char* word : highWords) {
        if (text.indexOf(word) >= 0) return "HIGH";
    }

    return "NORMAL";
}

String generateMessageId(const String& nodeId, const char* prefix) {
    ++messageCounter;
    // Keep IDs compact: sender identity is already authenticated in the S field.
    // Counter + millis + random suffix reduce collision risk across nodes.
    (void)nodeId;
    return String(prefix) + "-" + String(millis()) + "-" +
           String(messageCounter) + "-" + String(random(1000, 9999));
}

static unsigned long sentinelCreatedAt() {
    const unsigned long now = millis();
    // millis()==0 is a valid first boot tick, but the transport uses 0 as its
    // historical "unset" sentinel. Keep real message timestamps non-zero.
    return now == 0 ? 1UL : now;
}

Message::Message() {
    messageId = "";
    sender = "";
    receiver = "";
    nextHop = "";
    lastHop = "";
    content = "";
    visited.clear();
    route.clear();
    status = "PENDING";
    acknowledged = false;
    broadcastReceivedCount = 0;
    messageType = "DATA";
    ackFor = "";
    fragmentGroupId = "";
    fragmentIndex = 0;
    fragmentCount = 1;
    fragmented = false;
    priority = "NORMAL";
    ttl = 5;
    initialTtl = 5;
    createdAt = sentinelCreatedAt();
    lastSentAt = 0;
    hopCount = 0;
    maximumRetries = 6;
    retryCount = 0;
    retrySameHop = false;
    storeRetryCount = 0;
    failedNextHop = "";
}

Message::Message(const String& srcSender, const String& dstReceiver, const String& body, int initialTtlValue) {
    this->sender = srcSender;
    this->receiver = dstReceiver;
    this->nextHop = "";
    this->lastHop = "";
    this->content = body;
    this->visited.clear();
    this->route.clear();
    this->status = "PENDING";
    this->acknowledged = false;
    this->broadcastReceivedCount = 0;
    this->messageType = "DATA";
    this->ackFor = "";
    this->fragmentGroupId = "";
    this->fragmentIndex = 0;
    this->fragmentCount = 1;
    this->fragmented = false;
    this->priority = classifyPriority(body);
    this->ttl = initialTtlValue;
    this->initialTtl = initialTtlValue;
    this->createdAt = sentinelCreatedAt();
    this->lastSentAt = 0;
    this->hopCount = 0;
    this->maximumRetries = 6;
    this->retryCount = 0;
    this->retrySameHop = false;
    this->storeRetryCount = 0;
    this->failedNextHop = "";
    messageId = generateMessageId(srcSender);
}

std::vector<Message> buildMessageFragments(const Message& original, size_t maxPayloadBytes) {
    std::vector<Message> fragments;
    if (maxPayloadBytes == 0) return fragments;

    const std::vector<String> chunks = splitMessageUtf8Bytes(original.content, maxPayloadBytes);
    if (chunks.empty()) return fragments;

    String groupId = original.fragmentGroupId.length() ?
                     original.fragmentGroupId : original.messageId;
    if (groupId.length() == 0) groupId = generateMessageId(original.sender, "GRP");

    fragments.reserve(chunks.size());

    const uint16_t total = (uint16_t)chunks.size();
    for (size_t i = 0; i < chunks.size(); ++i) {
        Message fragment = original;
        fragment.content = chunks[i];
        fragment.fragmentGroupId = groupId;
        fragment.fragmentIndex = (uint16_t)i;
        fragment.fragmentCount = total;
        fragment.fragmented = true;
        // Preserve custody transport when a custody handoff itself must be
        // fragmented. This lets the selected holder ACK and store each fragment.
        fragment.messageType = (original.messageType == "CUSTODY") ? "CUSTODY" : "DATA";
        fragment.acknowledged = false;
        fragment.status = "PENDING";
        fragment.retryCount = 0;
        fragment.retrySameHop = false;
        fragment.failedNextHop = "";

        // Keep the original logical ID in the group field and give every fragment
        // its own transport ID so the existing ACK/retry/duplicate machinery can
        // distinguish individual fragments.
        fragment.messageId = groupId + "-F" + String((unsigned long)i);
        fragments.push_back(fragment);
    }

    return fragments;
}
