#ifndef NETWORK_H
#define NETWORK_H

#include <Arduino.h>
#include "Node.h"

class Network {
public:
    explicit Network(Node& localNode);

    Message sendMessage(const String& receiver,
                        const String& content,
                        const String& priority = "",
                        int ttl = -1);

    Message sendEmergency(const String& content,
                          const String& priority = "",
                          int ttl = 5);

    Message broadcast(const String& content,
                      const String& priority = "",
                      int ttl = 5);

    void tick();
    void printStatus();
    void reset();
    void setNodeStatus(bool status);

private:
    Node& node;
};

#endif
