SENTINELNET ESP32 - CLEAN PROJECT
=================================

Arduino project folder: SentinelNet_ESP32
Flash the same firmware to every ESP32 node. Each node derives its own ID
from the ESP32 eFuse MAC; do not hard-code a node ID.

MAIN FEATURES
-------------
- HELLO neighbor discovery and liveness
- Distributed topology sharing with RSSI/SNR
- Adaptive multi-hop routing and route repair
- Priority handling: SOS > HIGH > NORMAL
- UTF-8-safe unicast fragmentation/reassembly with stop-and-wait ACK, RX recovery, and non-blocking 350 ms guard
- Store-and-forward and offline-destination custody
- Priority-aware message expiry: NORMAL 10 min, HIGH 15 min, SOS 5 min
- Configurable local user-send delay (0/5/10/15/30/60 s) for NORMAL/HIGH/broadcast traffic; SOS bypasses delay
- Message expiry is measured from the original logical message creation time and is preserved across forwarding, retries, and store-and-forward; forwarding does not reset the lifetime.
- Duplicate/TTL suppression
- TTL broadcast propagation with optional authenticated broadcast fragmentation for oversized messages
- SSD1306 OLED UI
- Five-button OLED UI: PREV/NEXT/SELECT/BACK/SOS
- Destination, priority, quick-message and send-confirm flows
- Long-message viewer and message actions
- User-facing RAM history of the 8 most recent sent messages plus the 8 most recent received messages (separate lists; cleared by reset/power cycle)
- Hold PREV/NEXT auto-scroll and 1500 ms SOS emergency hold
- Network menu with separate Direct Nodes and Known Nodes views
- Network/status screens and friendly labels
- Friendly node names (default: unique `Node XXXX`; override with `NAME <name>`; empty NAME restores the unique default) plus technical SN IDs


LONG-RANGE CUSTODY / STORE-AND-FORWARD
---------------------------------------
When a destination is currently offline, SentinelNet first inspects the destination's
recent topology advertisements to find its last-known neighbors. It selects the best
currently reachable custodian using the route cost to that candidate plus the
destination-side RSSI/SNR relationship. The candidate must have a live direct link or
a fresh topology origin; stale-only candidates are rejected.

Example:
  A -> B -> C   (normal route while C is online)

If C goes offline and C previously reported D as a strong neighbor:
  A -> B -> D -> [STORE]

When C returns and its HELLO is received by D:
  D -> C -> DELIVERED

Fragmented messages use the same custody model but release one fragment at a time
with normal ACK/retry ordering. If no suitable custodian is reachable, the current
node retains the message locally until a better path/custodian becomes available.
Normal fresh multihop routing remains preferred whenever the final destination is
reachable; custody is an offline-destination fallback, not a replacement for routing.

MESSAGE / FRAGMENT LIMITS
-------------------------
- Maximum logical message size: 4096 bytes.
- Maximum authenticated fragment count: 128.
- Unicast fragmentation uses stop-and-wait ACK with an event-driven 350 ms guard.
- Broadcasts that exceed one wire packet are fragmented and forwarded best-effort
  using the same 350 ms inter-fragment guard; broadcast delivery has no end-to-end
  ACK because there is no single destination.

PIN MAP
-------
LoRa SS       GPIO 5
LoRa RST      GPIO 14
LoRa DIO0     GPIO 26
LoRa SCK      GPIO 18
LoRa MISO     GPIO 19
LoRa MOSI     GPIO 23
LoRa frequency 433 MHz

OLED SSD1306 I2C
SDA           GPIO 21
SCL           GPIO 22
VCC           3.3V
GND           GND
Address       0x3C

BUTTONS (5-button OLED UI, active LOW)
-----------------------------------
PREV          GPIO 16
NEXT          GPIO 17
SELECT        GPIO 13
BACK          GPIO 27
SOS           GPIO 25

All five buttons use ESP32 internal pull-ups. Wire each button between its GPIO
pin and GND. Released = HIGH; pressed = LOW. No external pull-up is required.
GPIO16/17 are regular GPIO inputs in this firmware; do not use UART2 on those
pins at the same time.

OLED UI FLOW
------------
HOME -> SELECT -> MAIN MENU
  SEND MESSAGE -> DESTINATION -> PRIORITY -> QUICK MESSAGE -> CONFIRM SEND
  VIEW MESSAGES -> MESSAGE VIEW -> MESSAGE ACTIONS
  BROADCAST -> PRIORITY -> QUICK MESSAGE -> CONFIRM SEND
  NETWORK -> Direct Nodes / Known Nodes
  SETTINGS -> name/help/about information

PREV/NEXT short press moves one item. Holding for 500 ms starts automatic
scrolling every 170 ms. SELECT opens/confirms. BACK cancels/goes back.
Hold SOS for 1500 ms to send an immediate SOS broadcast; SOS bypasses the
normal user-send delay configured in Settings (default 10 seconds).

STATUS LED     GPIO 2
BUZZER         GPIO 4

IMPORTANT
---------
GPIO16/17 are being used as normal GPIO buttons, so do not use UART2 on
those same pins at the same time.
GPIO34 is input-only and is used by the optional battery monitor.
Battery monitor wiring: Battery+ -> 98k approx -> GPIO34 -> 98k approx -> GND.
Battery- and ESP32 GND must be common. The current firmware uses the calibrated
ADC voltage conversion for this divider and shows a battery percentage on HOME.
Do not connect battery+ directly to GPIO34.

ARDUINO IDE
-----------
Open SentinelNet_ESP32/SentinelNet_ESP32.ino as the sketch.
Select your ESP32 board (for example DOIT ESP32 DEVKIT V1) and upload the
same firmware image to each node.

The project has also been source-checked with a host compatibility build in
this development workflow. Final Arduino-ESP32 compilation and RF/OLED
hardware behavior must be verified on the actual ESP32 hardware.

SERIAL OUTPUT POLISH
--------------------
HELLO packets are still transmitted every 5 seconds for liveness, and authenticated RF packets also refresh direct-neighbor liveness. The 45-second neighbor timeout tolerates several missed/contended HELLO intervals while keeping DIRECT status from becoming stale quickly. Their
Serial Monitor lines are throttled to at most once every 60 seconds per peer.
Topology packets are suppressed when there is no live direct neighbor and the
[TOPO][TX]/[TOPO][RX] diagnostics are throttled unless the topology changes.
Friendly names are sanitized to printable ASCII before appearing on the OLED
or Serial Monitor.


Runtime hardening (2026-09-24): authenticated RF activity now refreshes direct-neighbor liveness; same-hop retransmissions no longer consume routing TTL; custody conversion preserves remaining TTL; OLED idle status distinguishes DIRECT links from KNOWN destinations.

Transport reliability/speed hardening (2026-09-25): fragmented unicast traffic uses one
radio-owned stop-and-wait lane per node; fragment sizing converges on the real fragment
count instead of reserving metadata for 128 fragments, significantly reducing fragment
count on typical messages. ACK timeout scales with route length, store retries use bounded
exponential backoff, and failed local RF transmission restores TTL/hop state instead of
counting as a hop. ACK/RREP/CUSTODY_ACK/SEEN_ACK/FRAG_DONE control packets are deferred
while the fragment radio lane is busy and retried a small bounded number of times if the
local radio reports failure. Stored fragmented custody copies release one fragment at a
time, and a stored/offline fragment session does not block normal application traffic.
Reassembly eviction is priority-aware so lower-priority work yields first under RAM pressure.
Receiver alert LED/buzzer lifetime starts when the destination accepts the message,
while transport/store-and-forward expiry still uses the original logical message creation time;
SEEN still stops the alert immediately.


Final audit hardening (2026-09-25)
-----------------------------------
- Forwarded/custodian fragments without a source fragment session now use the normal ACK timeout/retry/store path, so a lost ACK cannot strand them permanently.
- Route discovery TTL is independent of the application message TTL and can use the configured maximum route depth.
- First-boot timestamp handling avoids a zero-timestamp message being mistaken for an uninitialized/expired message.
- RESET clears the active fragment lane, RF quiet window, alert timing, UI overlays, and scheduler state.
- Fragment ACK UI now reports the actual 350 ms guard rather than the old 1 s wording.

UI + Serial usability (2026-09-25)
-----------------------------------
- PREV/NEXT keep their one-click behavior and now support press-and-hold navigation. Hold for 500 ms to start auto-repeat; the selector advances every 170 ms until release.
- If PREV/NEXT opens the destination menu, continued holding automatically scrolls through the known destinations.
- The destination OLED menu explicitly shows HOLD PREV/NEXT.
- Serial Monitor prints a readable guide at startup and when HELP is entered. It explains the major log families, buttons, hold timing, serial commands, and the +Ns elapsed-time prefix.
- Unknown serial commands now produce a concise warning.


OLED SELECT flow (current):
- When a received message is visible, SELECT opens the destination menu without discarding the message.
- SELECT again commits the highlighted destination.
- When the menu was opened from a message, a short target-confirmation notice is shown and the same message automatically returns if it is still within its expiry.
- PREV/NEXT continue to page the message while the viewer is active.
- SEEN still stops the alert and cancels the pending message-return flow.

OLED USER-FRIENDLY UI (2026-09-25)
----------------------------------
- The idle screen now separates the node label, readiness, selected target, direct links, stored messages, known destinations, and active fragments.
- The destination selector is written as a simple "SEND MESSAGE TO" list with a clear selection arrow.
- PREV/NEXT one-click navigation and the 500 ms hold-to-scroll behavior are shown directly on the OLED.
- Message pages use a compact header with priority, remaining lifetime, and page number, followed by the sender and message body.
- Sending/network screens use plain-language states such as SENDING, WAITING, STORED, HELD, and DELIVERED instead of exposing internal transport names where possible.
- Expiry screens show the destination, priority, and remaining time in a consistent layout.
- Target confirmation screens tell the user what to press next.

OLED UI redesign (2026-09-25): converted the interface to a five-button workflow with explicit Main Menu, Destination, Priority, Quick Message, Confirm Send, Message Actions, Network, and Settings screens. Normal navigation uses PREV/NEXT + SELECT + BACK; SOS remains a dedicated 1500 ms emergency hold.

UI MESSAGE HISTORY (2026-09-29)
- View Messages is intentionally split into two lists: RECEIVED and SENT.
- RECEIVED keeps the 8 most recent logical messages received by this node.
- SENT keeps the 8 most recent logical messages created by this node.
- The 8+8 history records are RAM-only and remain available for the entire ESP32 runtime.
- Transport TTL/expiry applies to live delivery, alerts, queues, custody, fragmentation and reassembly; it does NOT delete a history record.
- When a live received message expires, its historical copy remains selectable in RECEIVED.
- RESET or power loss clears both history lists.
- Eight entries per direction is the recommended balance: at the 4096-byte logical-message ceiling, content alone is bounded to about 64 KB across both lists, before String/vector overhead.
- Selecting a history entry opens a non-expiring paged viewer; history screens show SENT/RECEIVED labels instead of a live countdown.

RECEIVED MESSAGE SEEN / HISTORY
- Live received alerts expire according to a fresh NORMAL/HIGH/SOS receiver-local lifetime that starts when the destination accepts the message.
- Transport/store-and-forward expiry remains anchored to the original logical message creation time; receiving a late-but-still-valid message does not extend its network delivery lifetime.
- History is independent of expiry and remains available for the current ESP32 runtime.
- An active unseen received message can be marked SEEN from View Messages > Received even after backing out of the live viewer.
- The received-history list shows NEW for the currently active unseen message and SEEN after acknowledgement.

ROUTING PART 1 - ACK / SEEN_ACK / PATH RELIABILITY (2026-09-30)
------------------------------------------------------------------
- Route-discovery OLED state now reports PATH: SEARCHING instead of PATH: - while a route is being discovered.
- DATA forward routes are preserved end-to-end when custody/storage/rerouting extends a path, so destination ACK, SEEN_ACK and FRAG_DONE can reverse the real source-to-destination route without needing fresh topology at the moment of acknowledgement.
- ACK, CUSTODY_ACK and FRAG_DONE now build their return path from the preserved forward route first, with topology/direct fallback only when the route is unavailable.
- SEEN_ACK follows the same deterministic return-route logic. If no return route is temporarily available, the SEEN acknowledgement is held for up to 120 seconds and retried when a usable route appears, while the local alert remains stopped and the history record remains SEEN.
- Late ACK recovery rebuilds toward the ACK's original receiver, preventing a custody-side ACK from accidentally routing back toward the node that generated the ACK.
- Sent history is updated to SEEN even when the short-lived transport record has already been removed.
- Part 1 intentionally does not change direct-link failure rerouting. That is reserved for Routing Part 2.

Routing Part 3: DIRECT is based on live authenticated RF neighbors (15s liveness window); KNOWN remains broader topology/history knowledge. The current node never uses stale self-origin topology as its first hop; remote topology is used only after a live local first hop.


ROUTING PART 1 - SEEN ACK END-TO-END RELIABILITY + NETWORK VIEWS (2026-09-30)
--------------------------------------------------------------------------------
- SEEN_ACK now stores a real return route in transmit direction (destination -> original sender) instead of reversing the route on every retry.
- SEEN_ACK is an end-to-end transaction with 4 attempts, using bounded 1s / 2s / 4s / 4s retry timing. A missing route does not consume an attempt; the node keeps trying for up to 120s while topology/liveness can recover.
- The original sender replies with SEEN_CONFIRM. A duplicate SEEN_ACK causes the sender to confirm again, so a lost SEEN_CONFIRM does not require the user to press SEEN again.
- Intermediate nodes validate the next hop for ACK-family traffic and can rebuild an alternate route while preserving the existing end-to-end route prefix. This applies to SEEN_ACK and SEEN_CONFIRM as well as the existing ACK/CUSTODY_ACK/FRAG_DONE paths.
- Network in the Main Menu now exposes separate Direct Nodes and Known Nodes screens. Direct Nodes shows live authenticated RF neighbors with RSSI/SNR. Known Nodes includes fresh multi-hop destinations and remembers a direct peer for five minutes after it goes offline; retained offline peers show an MM:SS expiry countdown and then disappear from the Known count/list.
- DIRECT status remains based on live authenticated RF activity; stale topology cannot turn an offline destination into a direct first hop.

HOME SCREEN — RECENT MESSAGE INDICATOR (2026-09-30)
----------------------------------------------------
The SentinelNet Home screen is intentionally kept compact:
  SENTINELNET
  NODE: <friendly label>
  TO: <selected target>
  DIRECT:<N> STORE:<N>
  Known: <N>
  Recent Msgs: <N>

Recent Msgs is a rolling 30-minute count of logical messages received by the
node. It is tracked independently of the 8-entry received-message history, so
the count can represent more messages than the history browser retains.
Each logical message is counted once, and its local 30-minute window starts when
the destination accepts the message. The display refreshes once per second, so
messages naturally fall out of the count at their exact 30-minute boundary.

Battery display styles now include VERTICAL + CHARGE% (vertical icon on the left, charge percentage on the right).
