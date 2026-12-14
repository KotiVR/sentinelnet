#include "Routing.h"

bool routeContains(const std::vector<String>& route, const String& nodeId) {
    for (const String& node : route) {
        if (node == nodeId) return true;
    }
    return false;
}

int routeIndex(const std::vector<String>& route, const String& nodeId) {
    for (size_t i = 0; i < route.size(); ++i) {
        if (route[i] == nodeId) return (int)i;
    }
    return -1;
}

void reverseRoute(const std::vector<String>& input, std::vector<String>& output) {
    output.clear();
    output.reserve(input.size());
    for (int i = (int)input.size() - 1; i >= 0; --i) {
        output.push_back(input[i]);
    }
}

bool sameRoute(const std::vector<String>& a, const std::vector<String>& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i) {
        if (a[i] != b[i]) return false;
    }
    return true;
}
