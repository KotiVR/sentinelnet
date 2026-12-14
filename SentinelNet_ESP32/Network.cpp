#include "Network.h"

Network::Network(Node& localNode) : node(localNode) {}

Message Network::sendMessage(const String& receiver,
                             const String& content,
                             const String& priority,
                             int ttl) {
    return node.createAndSend(receiver, content, priority, ttl);
}

Message Network::sendEmergency(const String& content,
                               const String& priority,
                               int ttl) {
    return node.createAndBroadcast(content, priority, ttl);
}

Message Network::broadcast(const String& content,
                           const String& priority,
                           int ttl) {
    return node.createAndBroadcast(content, priority, ttl);
}

void Network::tick() {
    node.tick();
}

void Network::printStatus() {
    node.printStatus();
}

void Network::reset() {
    node.reset();
}

void Network::setNodeStatus(bool status) {
    node.setOnline(status);
}
