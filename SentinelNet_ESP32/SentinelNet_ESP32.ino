#include <Arduino.h>
#include "Node.h"
#include "Network.h"

// IDENTICAL FIRMWARE FOR EVERY ESP32.
// Each board derives its own stable node ID from its ESP32 hardware identity.

#define LORA_SS      5
#define LORA_RST     14
#define LORA_DIO0    26
#define LORA_FREQ    433E6

// Five-button OLED UI: active LOW with internal pull-ups.
#define BTN_PREV       16
#define BTN_NEXT       17
#define BTN_SELECT     13
#define BTN_BACK       27
#define BTN_SOS        25

#define STATUS_LED     2
#define BUZZER_PIN     4

Node node;
Network network(node);

struct DebouncedButton {
    uint8_t pin;
    bool stableState;
    bool lastReading;
    bool pressArmed;
    unsigned long changedAt;
    unsigned long pressedAt;
    unsigned long nextRepeatAt;
    bool holdRepeating;
};

static DebouncedButton btnPrev      = {BTN_PREV, HIGH, HIGH, true, 0, 0, 0, false};
static DebouncedButton btnNext      = {BTN_NEXT, HIGH, HIGH, true, 0, 0, 0, false};
static DebouncedButton btnSelect    = {BTN_SELECT, HIGH, HIGH, true, 0, 0, 0, false};
static DebouncedButton btnBack      = {BTN_BACK, HIGH, HIGH, true, 0, 0, 0, false};
static DebouncedButton btnSos       = {BTN_SOS, HIGH, HIGH, true, 0, 0, 0, false};

static const unsigned long BUTTON_DEBOUNCE_MS = 45;
// PREV/NEXT: one normal click changes one item/page. Holding for 500 ms
// starts auto-repeat at 170 ms per step. This is fast enough for a 32-node
// selector without making short holds skip several entries at once.
static const unsigned long NAV_HOLD_START_MS = 500;
static const unsigned long NAV_REPEAT_MS = 170;

void startLocalAlert(unsigned int toneHz, unsigned long durationMs) {
    digitalWrite(STATUS_LED, HIGH);
    tone(BUZZER_PIN, toneHz, durationMs);
}

void stopLocalAlert() {
    noTone(BUZZER_PIN);
    digitalWrite(STATUS_LED, LOW);
}

void setupButton(DebouncedButton& button) {
    pinMode(button.pin, INPUT_PULLUP);
    button.stableState = digitalRead(button.pin);
    button.lastReading = button.stableState;
    button.pressArmed = (button.stableState == HIGH);
    button.changedAt = millis();
    button.pressedAt = 0;
    button.nextRepeatAt = 0;
    button.holdRepeating = false;
}

bool buttonTriggered(DebouncedButton& button, bool allowHold) {
    const bool reading = digitalRead(button.pin);
    const unsigned long now = millis();

    if (reading != button.lastReading) {
        button.lastReading = reading;
        button.changedAt = now;
    }

    if (reading != button.stableState &&
        now - button.changedAt >= BUTTON_DEBOUNCE_MS) {
        button.stableState = reading;

        if (reading == HIGH) {
            button.pressArmed = true;
            button.holdRepeating = false;
            button.pressedAt = 0;
            button.nextRepeatAt = 0;
            return false;
        }

        if (button.pressArmed) {
            button.pressArmed = false;
            button.pressedAt = now;
            button.nextRepeatAt = now + NAV_HOLD_START_MS;
            button.holdRepeating = false;
            return true;
        }
    }

    // pressArmed is false while the button is physically held. Do not use
    // pressedAt==0 as a sentinel because millis() can legitimately be 0 at boot.
    if (!allowHold || button.stableState != LOW || button.pressArmed) return false;

    if (!button.holdRepeating && (unsigned long)(now - button.pressedAt) >= NAV_HOLD_START_MS) {
        button.holdRepeating = true;
        button.nextRepeatAt = now + NAV_REPEAT_MS;
        return true;
    }

    if (button.holdRepeating && (long)(now - button.nextRepeatAt) >= 0) {
        button.nextRepeatAt = now + NAV_REPEAT_MS;
        return true;
    }

    return false;
}

bool buttonPressed(DebouncedButton& button) {
    return buttonTriggered(button, false);
}

bool buttonHeldOnce(DebouncedButton& button, unsigned long holdMs) {
    const bool reading = digitalRead(button.pin);
    const unsigned long now = millis();
    if (reading != button.lastReading) {
        button.lastReading = reading;
        button.changedAt = now;
    }
    if (reading != button.stableState && now - button.changedAt >= BUTTON_DEBOUNCE_MS) {
        button.stableState = reading;
        if (reading == HIGH) {
            button.pressArmed = true;
            button.holdRepeating = false;
            button.pressedAt = 0;
            button.nextRepeatAt = 0;
            return false;
        }
        if (button.pressArmed) {
            button.pressArmed = false;
            button.pressedAt = now;
            button.holdRepeating = false;
        }
    }
    if (button.stableState == LOW && !button.pressArmed && !button.holdRepeating &&
        (unsigned long)(now - button.pressedAt) >= holdMs) {
        button.holdRepeating = true;
        return true;
    }
    return false;
}

void printSerialGuide() {
    Serial.println();
    Serial.println("================ SERIAL MONITOR GUIDE ================");
    Serial.println("[INFO] System and general information");
    Serial.println("[LINK] Direct radio neighbors: UP/DOWN + RSSI/SNR");
    Serial.println("[ROUTE] Path discovery, cached routes and custody routing");
    Serial.println("[SEND] Outgoing message/fragment transmission");
    Serial.println("[RX] Incoming radio traffic / accepted packet flow");
    Serial.println("[FRAG] Fragment start/progress/ACK/retry/completion");
    Serial.println("[STORE] Store-and-forward while a destination is unavailable");
    Serial.println("[ALERT] Receiver buzzer/LED notification state");
    Serial.println("[UI] OLED/menu/message viewer actions");
    Serial.println("[WARN] Recoverable problem; [ERROR] startup/hardware problem");
    Serial.println("[TIME] +Ns after this node booted");
    Serial.println();
    Serial.println("BUTTONS");
    Serial.println("  PREV/NEXT   : move; HOLD 500ms -> auto-scroll every 170ms");
    Serial.println("  SELECT      : open / choose / confirm / message actions");
    Serial.println("  BACK        : cancel / previous screen / HOME");
    Serial.println("  SOS         : HOLD 1500ms -> emergency SOS broadcast");
    Serial.println();
    Serial.println("SERIAL COMMANDS");
    Serial.println("  SEND <NODE_ID> <message>");
    Serial.println("  BROADCAST <message>");
    Serial.println("  NAME <friendly-name>  -> custom name (persistent)");
    Serial.println("  NAME AUTO             -> automatic Node N naming");
    Serial.println("  STATUS      -> detailed node/radio/storage status");
    Serial.println("  RESET       -> clear local runtime state");
    Serial.println("  HELP        -> show this guide again");
    Serial.println("========================================================");
}

void handleButtons() {
    if (buttonTriggered(btnPrev, true)) node.uiPreviousDestination();
    if (buttonTriggered(btnNext, true)) node.uiNextDestination();
    if (buttonPressed(btnSelect)) node.uiSelectDestination();
    if (buttonPressed(btnBack)) node.uiBack();
    if (buttonHeldOnce(btnSos, 1500UL)) node.uiTriggerEmergencySOS();
}

void handleSerialCommand() {
    if (!Serial.available()) return;

    String command = Serial.readStringUntil('\n');
    command.trim();

    if (command.length() == 0) return;

    if (command.startsWith("SEND ")) {
        int firstSpace = command.indexOf(' ', 5);

        if (firstSpace > 5) {
            String destination = command.substring(5, firstSpace);
            String content = command.substring(firstSpace + 1);
            Message sent = network.sendMessage(destination, content);
            if (sent.status == "COOLDOWN") {
                Serial.println("[SERIAL][COOLDOWN] wait the configured send delay between user messages (SOS bypasses delay)");
            }
        }

        return;
    }

    if (command.startsWith("NAME ")) {
        node.setFriendlyName(command.substring(5));
        Serial.println("[NAME] set. New label will be advertised in the next HELLO.");
        return;
    }

    if (command.startsWith("BROADCAST ")) {
        Message sent = network.broadcast(command.substring(10));
        if (sent.status == "COOLDOWN") {
            Serial.println("[SERIAL][COOLDOWN] wait the configured send delay between user messages (SOS bypasses delay)");
        }
        return;
    }

    if (command == "STATUS") {
        network.printStatus();
        return;
    }

    if (command == "RESET") {
        network.reset();
        return;
    }

    if (command == "HELP") {
        printSerialGuide();
        return;
    }

    Serial.println("[WARN] Unknown command. Type HELP for the available commands.");
}

void setup() {
    Serial.begin(115200);
    Serial.setTimeout(30);

    setupButton(btnPrev);
    setupButton(btnNext);
    setupButton(btnSelect);
    setupButton(btnBack);
    setupButton(btnSos);

    pinMode(STATUS_LED, OUTPUT);
    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(STATUS_LED, LOW);

    digitalWrite(STATUS_LED, LOW);
    noTone(BUZZER_PIN);

    node.beginRadio(LORA_FREQ, LORA_SS, LORA_RST, LORA_DIO0);

    Serial.println("[INFO] INPUT: PREV=16 NEXT=17 SELECT=13 BACK=27 SOS=25");
    Serial.println("[INFO] NAVIGATION: hold PREV/NEXT 500ms, then 170ms per step | SOS hold 1500ms");
    Serial.println("[INFO] ALERT: STATUS_LED=GPIO2 | BUZZER=GPIO4");
    printSerialGuide();
}

void loop() {
    node.tick();
    handleSerialCommand();
    handleButtons();
    delay(2);
}