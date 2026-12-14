#ifndef ROUTING_H
#define ROUTING_H

#include <Arduino.h>
#include <vector>

struct RouteEntry {
    String destination;
    std::vector<String> route;
    unsigned long learnedAt;
    int metric;
};

bool routeContains(const std::vector<String>& route, const String& nodeId);
int routeIndex(const std::vector<String>& route, const String& nodeId);
void reverseRoute(const std::vector<String>& input, std::vector<String>& output);
bool sameRoute(const std::vector<String>& a, const std::vector<String>& b);

#endif
