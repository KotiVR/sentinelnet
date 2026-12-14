#include "Packet.h"
#include <mbedtls/md.h>
#include <string.h>
#include <stdio.h>

// All nodes must use the same 32-byte key. Replace before deployment.
#ifndef SENTINELNET_HMAC_KEY_HEX
#define SENTINELNET_HMAC_KEY_HEX "63d8db30ad0a1ae8d7116fa5757362601ad4bccba901d8158f506037f9d5fd77"
#endif

// Compact v2 wire format: short field names + 128-bit truncated HMAC-SHA256.
// All nodes must be upgraded together; this is intentionally not v1-compatible.
static const size_t MAX_WIRE_BYTES = SENTINELNET_MAX_WIRE_BYTES;
static const size_t MAC_BYTES = 16; // 128-bit authentication tag

static bool hexToBytes(const char* hex, uint8_t* out, size_t n) {
  if (!hex || strlen(hex) != n * 2) return false;
  for (size_t i=0; i<n; ++i) {
    unsigned int v=0;
    if (sscanf(hex + 2*i, "%2x", &v) != 1) return false;
    out[i]=(uint8_t)v;
  }
  return true;
}
static String packetMac(const String& body) {
  uint8_t key[32], mac[32];
  if (!hexToBytes(SENTINELNET_HMAC_KEY_HEX,key,sizeof(key))) return "";
  const mbedtls_md_info_t* info=mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
  if (!info || mbedtls_md_hmac(info,key,sizeof(key),
      (const unsigned char*)body.c_str(),body.length(),mac)!=0) return "";
  static const char* hx="0123456789abcdef";
  String out; out.reserve(MAC_BYTES*2);
  for (size_t i=0;i<MAC_BYTES;i++){out+=hx[mac[i]>>4];out+=hx[mac[i]&15];}
  return out;
}
static String enc(String v) {
  v.replace("%", "%25"); v.replace("|", "%7C");
  v.replace(",", "%2C"); v.replace("\n", "%0A"); v.replace("\r", "%0D");
  return v;
}
static String dec(String v) {
  // Decode percent last to avoid interpreting encoded escape sequences twice.
  v.replace("%2C", ","); v.replace("%7C", "|");
  v.replace("%0A", "\n"); v.replace("%0D", "\r"); v.replace("%25", "%");
  return v;
}
static void addList(String& p, const char* key, const std::vector<String>& v) {
  p += "|"; p += key; p += "=";
  for (size_t i=0;i<v.size();++i) { if(i) p += ","; p += enc(v[i]); }
}
static void readList(const String& v, std::vector<String>& out) {
  out.clear(); int at=0;
  while(at < (int)v.length()) {
    int end=v.indexOf(',',at); if(end<0) end=(int)v.length();
    if(end>at) out.push_back(dec(v.substring(at,end)));
    at=end+1;
  }
}
String messageToPacket(const Message& m) {
  String p; p.reserve(220);
  // V2 compact form: omit optional empty/redundant fields. Decoder restores
  // N from D when the next hop is the final destination.
  p += "V=2|I=" + enc(m.messageId);
  p += "|S=" + enc(m.sender); p += "|D=" + enc(m.receiver);
  if (m.nextHop.length() && m.nextHop != m.receiver) p += "|N=" + enc(m.nextHop);
  if (m.lastHop.length()) p += "|L=" + enc(m.lastHop);
  p += "|C=" + enc(m.content); p += "|T=" + enc(m.messageType);
  p += "|P=" + normalizePriority(m.priority);
  p += "|Q=" + String(m.ttl); p += "|U=" + String(m.initialTtl);
  if (m.hopCount) p += "|H=" + String(m.hopCount);
  if (m.ackFor.length()) p += "|A=" + enc(m.ackFor);
  if (m.fragmented) {
    p += "|F=" + enc(m.fragmentGroupId);
    p += "|X=" + String(m.fragmentIndex);
    p += "|Y=" + String(m.fragmentCount);
  }
  if (!m.route.empty()) addList(p,"R",m.route);
  if (!m.visited.empty()) addList(p,"W",m.visited);
  const unsigned long nowForAge = millis();
  const unsigned long age = (nowForAge == 0 && m.createdAt == 1) ? 0UL :
                            (unsigned long)(nowForAge - m.createdAt);
  p += "|G=" + String(age);
  if (m.broadcastReceivedCount) p += "|B=" + String(m.broadcastReceivedCount);
  if (m.fragmented && (m.fragmentGroupId.length() == 0 ||
      m.fragmentCount == 0 || m.fragmentCount > SENTINELNET_MAX_FRAGMENT_COUNT ||
      m.fragmentIndex >= m.fragmentCount)) return "";
  String mac=packetMac(p); if(mac.length()!=MAC_BYTES*2) return "";
  p += "|M=" + mac;
  if(p.length()>MAX_WIRE_BYTES) return "";
  return p;
}

static bool verify(const String& raw) {
  int pos=raw.lastIndexOf("|M=");
  if(pos<0 || raw.length()-pos-3 != (int)(MAC_BYTES*2)) return false;
  String body=raw.substring(0,pos), supplied=raw.substring(pos+3);
  String expected=packetMac(body); if(expected.length()!=supplied.length()) return false;
  uint8_t diff=0; for(size_t i=0;i<supplied.length();++i) diff |= (uint8_t)(expected[i]^supplied[i]);
  return diff==0;
}
Message packetToMessage(const String& p) {
  Message m; int at=0;
  while(at<(int)p.length()) {
    int end=p.indexOf('|',at); if(end<0) end=(int)p.length();
    String f=p.substring(at,end); int eq=f.indexOf('=');
    if(eq>0) {
      String k=f.substring(0,eq), v=f.substring(eq+1);
      if(k!="M") v=dec(v);
      if(k=="I") m.messageId=v; else if(k=="S") m.sender=v;
      else if(k=="D") m.receiver=v; else if(k=="N") m.nextHop=v;
      else if(k=="L") m.lastHop=v; else if(k=="C") m.content=v;
      else if(k=="T") m.messageType=v; else if(k=="P") m.priority=normalizePriority(v);
      else if(k=="Q") m.ttl=(int)v.toInt(); else if(k=="U") m.initialTtl=(int)v.toInt();
      else if(k=="H") m.hopCount=(uint8_t)v.toInt(); else if(k=="A") m.ackFor=v;
      else if(k=="F") { m.fragmentGroupId=v; m.fragmented=true; }
      else if(k=="X") m.fragmentIndex=(uint16_t)v.toInt();
      else if(k=="Y") m.fragmentCount=(uint16_t)v.toInt();
      else if(k=="R") readList(v,m.route); else if(k=="W") readList(v,m.visited);
      else if(k=="G") {
        const unsigned long decodedNow = millis();
        m.createdAt = decodedNow - (unsigned long)v.toInt();
        if (m.createdAt == 0) m.createdAt = 1;
      }
      else if(k=="B") m.broadcastReceivedCount=(uint8_t)v.toInt();
    }
    at=end+1;
  }
  if (m.nextHop.length() == 0) m.nextHop = m.receiver;
  return m;
}
bool isValidPacket(const Message& m, const String& raw) {
  if(raw.length()==0 || raw.length()>MAX_WIRE_BYTES || !raw.startsWith("V=2|")) return false;
  if(!verify(raw)) return false;
  if(m.messageId.length()==0 || m.sender.length()==0 || m.messageType.length()==0) return false;
  if(m.ttl<0 || m.ttl>255 || m.initialTtl<0 || m.initialTtl>255) return false;
  if(m.messageType.length()>24 || m.messageId.length()>64 || m.sender.length()>48) return false;
  if (m.fragmented && (m.fragmentGroupId.length()==0 || m.fragmentCount==0 ||
      m.fragmentCount > SENTINELNET_MAX_FRAGMENT_COUNT || m.fragmentIndex>=m.fragmentCount)) return false;
  return true;
}

size_t packetWireLength(const Message& message) {
  String packet = messageToPacket(message);
  return packet.length();
}

bool packetFitsWireLimit(const Message& message, size_t maxBytes) {
  String packet = messageToPacket(message);
  return packet.length() > 0 && packet.length() <= maxBytes;
}
