#ifndef PACKET_H
#define PACKET_H

#include <Arduino.h>
#include "Message.h"

// LoRa's current project-level encoded payload ceiling.
static const size_t SENTINELNET_MAX_WIRE_BYTES = 255;

String messageToPacket(const Message& message);
Message packetToMessage(const String& packet);
bool isValidPacket(const Message& message, const String& rawPacket);

// Returns the encoded wire length. A return value of 0 means encoding failed.
size_t packetWireLength(const Message& message);

// Convenience check used by later transport stages before LoRa.endPacket().
bool packetFitsWireLimit(const Message& message, size_t maxBytes = SENTINELNET_MAX_WIRE_BYTES);

#endif
