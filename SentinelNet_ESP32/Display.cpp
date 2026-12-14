#include "Display.h"
#include <string.h>

namespace {

static const char kFontChars[] = " ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-:./>=+%";
static const uint8_t kFont[sizeof(kFontChars) - 1][7] = {
    {0, 0, 0, 0, 0, 0, 0},
    {14, 17, 17, 31, 17, 17, 17},
    {30, 17, 17, 30, 17, 17, 30},
    {15, 16, 16, 16, 16, 16, 15},
    {30, 17, 17, 17, 17, 17, 30},
    {31, 16, 16, 30, 16, 16, 31},
    {31, 16, 16, 30, 16, 16, 16},
    {15, 16, 16, 23, 17, 17, 15},
    {17, 17, 17, 31, 17, 17, 17},
    {31, 4, 4, 4, 4, 4, 31},
    {1, 1, 1, 1, 17, 17, 14},
    {17, 18, 20, 24, 20, 18, 17},
    {16, 16, 16, 16, 16, 16, 31},
    {17, 27, 21, 17, 17, 17, 17},
    {17, 25, 21, 19, 17, 17, 17},
    {14, 17, 17, 17, 17, 17, 14},
    {30, 17, 17, 30, 16, 16, 16},
    {14, 17, 17, 17, 21, 18, 13},
    {30, 17, 17, 30, 20, 18, 17},
    {15, 16, 16, 14, 1, 1, 30},
    {31, 4, 4, 4, 4, 4, 4},
    {17, 17, 17, 17, 17, 17, 14},
    {17, 17, 17, 17, 17, 10, 4},
    {17, 17, 17, 17, 21, 27, 17},
    {17, 17, 10, 4, 10, 17, 17},
    {17, 17, 10, 4, 4, 4, 4},
    {31, 1, 2, 4, 8, 16, 31},
    {14, 17, 19, 21, 25, 17, 14},
    {4, 12, 4, 4, 4, 4, 14},
    {14, 17, 1, 2, 4, 8, 31},
    {30, 1, 1, 14, 1, 1, 30},
    {2, 6, 10, 18, 31, 2, 2},
    {31, 16, 16, 30, 1, 1, 30},
    {14, 16, 16, 30, 17, 17, 14},
    {31, 1, 2, 4, 8, 8, 8},
    {14, 17, 17, 14, 17, 17, 14},
    {14, 17, 17, 15, 1, 1, 14},
    {0, 0, 0, 31, 0, 0, 0},
    {0, 4, 0, 0, 4, 0, 0},
    {0, 0, 0, 0, 0, 4, 0},
    {1, 2, 2, 4, 8, 8, 16},
    {16, 8, 4, 0, 4, 8, 16},
    {0, 31, 0, 31, 0, 0, 0},
    {0, 4, 4, 31, 4, 4, 0},
    {0, 18, 4, 8, 16, 9, 18}
};

static int fontIndex(char c) {
    for (size_t i = 0; i < sizeof(kFontChars) - 1; ++i) {
        if (kFontChars[i] == c) return (int)i;
    }
    return 0; // space
}

static String formatRemaining(unsigned long seconds) {
    const unsigned long minutes = seconds / 60UL;
    const unsigned long secs = seconds % 60UL;
    String out;
    if (minutes < 10UL) out += "0";
    out += String(minutes);
    out += ":";
    if (secs < 10UL) out += "0";
    out += String(secs);
    return out;
}

}

namespace {

// Build up to four 21-column display lines for the requested page. Words are
// kept intact where possible; a single overlong token is hard-split.
static void buildMessagePageLines(const String& text, size_t pageIndex, String lines[4]) {
    for (int i = 0; i < 4; ++i) lines[i] = "";

    const size_t columns = 21;
    const size_t linesPerPage = 4;
    size_t globalLine = 0;
    size_t pos = 0;
    String current = "";

    auto emitLine = [&]() {
        const size_t page = globalLine / linesPerPage;
        const size_t row = globalLine % linesPerPage;
        if (page == pageIndex && row < linesPerPage) {
            lines[row] = current;
        }
        ++globalLine;
        current = "";
    };

    while (pos < text.length()) {
        // Preserve explicit line breaks.
        if (text[pos] == '\n' || text[pos] == '\r') {
            emitLine();
            if (text[pos] == '\r' && pos + 1 < text.length() && text[pos + 1] == '\n') ++pos;
            ++pos;
            continue;
        }

        // Skip horizontal whitespace between words.
        while (pos < text.length() && (text[pos] == ' ' || text[pos] == '\t')) ++pos;
        if (pos >= text.length()) break;

        size_t wordStart = pos;
        while (pos < text.length() && text[pos] != ' ' && text[pos] != '\t' &&
               text[pos] != '\n' && text[pos] != '\r') {
            ++pos;
        }
        String word = text.substring(wordStart, pos);

        while (word.length() > 0) {
            const size_t prefix = current.length() > 0 ? 1 : 0;
            const size_t room = current.length() < columns ? columns - current.length() : 0;

            if (prefix > room) {
                emitLine();
                continue;
            }

            const size_t available = room - prefix;
            if (word.length() <= available) {
                if (prefix) current += ' ';
                current += word;
                word = "";
                continue;
            }

            // A normal word does not fit on this line. Move it to the next line
            // unless the current line is empty, in which case hard-split it.
            if (current.length() > 0) {
                emitLine();
                continue;
            }

            const size_t take = word.length() > columns ? columns : word.length();
            current = word.substring(0, take);
            word = word.substring(take);
            emitLine();
        }
    }

    // Render the final partial line, but do not create a spurious blank page.
    if (current.length() > 0 || (text.length() > 0 &&
        (text[text.length() - 1] == '\n' || text[text.length() - 1] == '\r'))) {
        emitLine();
    }
}

// Simpler bounded line builder used for page counting. It intentionally uses
// the same 21-column/4-line rules as buildMessagePageLines.
static size_t countMessagePages(const String& text) {
    const size_t columns = 21;
    size_t lineCount = 0;
    size_t pos = 0;
    String current = "";

    auto emitLine = [&]() {
        ++lineCount;
        current = "";
    };

    while (pos < text.length()) {
        if (text[pos] == '\n' || text[pos] == '\r') {
            emitLine();
            if (text[pos] == '\r' && pos + 1 < text.length() && text[pos + 1] == '\n') ++pos;
            ++pos;
            continue;
        }

        while (pos < text.length() && (text[pos] == ' ' || text[pos] == '\t')) ++pos;
        if (pos >= text.length()) break;

        size_t wordStart = pos;
        while (pos < text.length() && text[pos] != ' ' && text[pos] != '\t' &&
               text[pos] != '\n' && text[pos] != '\r') ++pos;
        String word = text.substring(wordStart, pos);

        while (word.length() > 0) {
            const size_t prefix = current.length() > 0 ? 1 : 0;
            const size_t room = current.length() < columns ? columns - current.length() : 0;
            if (prefix > room) {
                emitLine();
                continue;
            }

            const size_t available = room - prefix;
            if (word.length() <= available) {
                if (prefix) current += ' ';
                current += word;
                word = "";
                continue;
            }

            if (current.length() > 0) {
                emitLine();
                continue;
            }

            const size_t take = word.length() > columns ? columns : word.length();
            current = word.substring(0, take);
            word = word.substring(take);
            emitLine();
        }
    }

    if (current.length() > 0 || (text.length() > 0 &&
        (text[text.length() - 1] == '\n' || text[text.length() - 1] == '\r'))) {
        emitLine();
    }

    if (lineCount == 0) lineCount = 1;
    return (lineCount + 3) / 4;
}

} // namespace

SentinelDisplay::SentinelDisplay()
    : i2cAddress(SENTINELNET_OLED_I2C_ADDRESS), ready(false) {
    clearBuffer();
    for (auto& state : marqueeStates) {
        state.x = -1;
        state.y = -1;
        state.text = "";
        state.startedAt = 0;
    }
}

bool SentinelDisplay::begin(uint8_t address, int sda, int scl) {
    i2cAddress = address;
    Wire.begin(sda, scl);
    Wire.setClock(400000UL);

    static const uint8_t initCommands[] = {
        0xAE,       // display off
        0xD5, 0x80, // clock divide / oscillator
        0xA8, 0x3F, // multiplex 1/64
        0xD3, 0x00, // display offset
        0x40,       // start line = 0
        0x8D, 0x14, // charge pump on
        0x20, 0x00, // horizontal addressing mode
        0xA1,       // segment remap
        0xC8,       // COM scan direction remapped
        0xDA, 0x12, // COM pins
        0x81, 0xCF, // contrast
        0xD9, 0xF1, // pre-charge
        0xDB, 0x40, // VCOM detect
        0xA4,       // display follows RAM
        0xA6,       // normal display
        0xAF        // display on
    };

    Wire.beginTransmission(i2cAddress);
    Wire.write((uint8_t)0x00);
    Wire.write(initCommands, sizeof(initCommands));
    ready = (Wire.endTransmission() == 0);
    if (!ready) return false;

    clear();
    return true;
}

bool SentinelDisplay::isReady() const {
    return ready;
}

void SentinelDisplay::setContrast(uint8_t contrast) {
    if (!ready) return;

    // SSD1306: 0x81 selects contrast, followed by the 0x00..0xFF value.
    // Keep the command and value in one transaction and explicitly re-enable
    // the display so a module that was previously in a non-display state does
    // not leave the new contrast unapplied visually.
    Wire.beginTransmission(i2cAddress);
    Wire.write((uint8_t)0x00);
    Wire.write((uint8_t)0x81);
    Wire.write(contrast);
    Wire.endTransmission();

    // DISPLAY ON (normal RAM display). This is harmless when already enabled
    // and makes runtime contrast changes deterministic on the SSD1306.
    command(0xAF);
}

void SentinelDisplay::command(uint8_t value) {
    if (!ready) return;
    Wire.beginTransmission(i2cAddress);
    Wire.write((uint8_t)0x00);
    Wire.write(value);
    Wire.endTransmission();
}

void SentinelDisplay::clearBuffer() {
    memset(buffer, 0, sizeof(buffer));
}

void SentinelDisplay::clear() {
    if (!ready) return;
    clearBuffer();
    update();
}

void SentinelDisplay::update() {
    if (!ready) return;

    // Send 32-byte data chunks to stay safely within common Wire buffer sizes.
    for (uint8_t page = 0; page < PAGES; ++page) {
        for (uint8_t start = 0; start < WIDTH; start += 32) {
            uint8_t end = (uint8_t)(start + 31);

            command(0x21); // column address
            command(start);
            command(end);
            command(0x22); // page address
            command(page);
            command(page);

            Wire.beginTransmission(i2cAddress);
            Wire.write((uint8_t)0x40);
            for (uint8_t x = start; x <= end; ++x) {
                Wire.write(buffer[page * WIDTH + x]);
            }
            Wire.endTransmission();
        }
    }
}

void SentinelDisplay::drawChar(int16_t x, int16_t y, char c) {
    if (!ready) return;
    if (x < 0 || y < 0 || x >= WIDTH || y >= HEIGHT) return;

    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    int idx = fontIndex(c);

    for (int row = 0; row < 7; ++row) {
        const uint8_t pattern = kFont[idx][row];
        for (int col = 0; col < 5; ++col) {
            if (((pattern >> col) & 0x01U) == 0)
                continue;
            // A1 segment remap mirrors the RAM horizontally on this OLED.
            // Reverse the 5-pixel glyph here so the final text reads normally.
            const int px = x + (4 - col);
            const int py = y + row;
            if (px >= 0 && px < WIDTH && py >= 0 && py < HEIGHT) {
                buffer[(py / 8) * WIDTH + px] |= (uint8_t)(1U << (py % 8));
            }
        }
    }
}

String SentinelDisplay::animatedLine(const String& text, int16_t x, int16_t y, size_t maxChars) {
    if (text.length() <= maxChars) {
        for (MarqueeState& state : marqueeStates) {
            if (state.x == x && state.y == y) {
                state.text = "";
                state.startedAt = 0;
            }
        }
        return text;
    }

    MarqueeState* selected = nullptr;
    for (MarqueeState& state : marqueeStates) {
        if (state.x == x && state.y == y) { selected = &state; break; }
    }
    if (selected == nullptr) {
        for (MarqueeState& state : marqueeStates) {
            if (state.x < 0 || state.y < 0) { selected = &state; break; }
        }
    }
    if (selected == nullptr) selected = &marqueeStates[0];

    if (selected->x != x || selected->y != y || selected->text != text) {
        selected->x = x;
        selected->y = y;
        selected->text = text;
        selected->startedAt = millis();
    }

    const unsigned long elapsed = millis() - selected->startedAt;
    const unsigned long STEP_MS = 700UL;
    const unsigned long HOLD_MS = 900UL;

    // First show the beginning of the line, then reveal it one character at a
    // time. Once the display is full, transition into a gentle left/right
    // marquee. This state belongs to the individual OLED line, so adjacent
    // lines are never shifted or changed.
    const size_t revealStart = maxChars > 6 ? maxChars - 2 : maxChars;
    const unsigned long revealSteps = maxChars > revealStart ? (unsigned long)(maxChars - revealStart) : 0UL;
    const unsigned long revealDuration = revealSteps * STEP_MS;

    size_t visible = maxChars;
    if (elapsed < revealDuration) {
        visible = revealStart + (size_t)(elapsed / STEP_MS);
        if (visible > maxChars) visible = maxChars;
    } else if (elapsed < revealDuration + HOLD_MS) {
        visible = maxChars;
    } else {
        const unsigned long scrollElapsed = elapsed - revealDuration - HOLD_MS;
        const size_t maxStart = text.length() - maxChars;
        if (maxStart == 0) return text.substring(0, maxChars);
        const unsigned long scrollStep = scrollElapsed / STEP_MS;
        const unsigned long cycle = (unsigned long)maxStart * 2UL;
        const unsigned long phase = cycle ? (scrollStep % (cycle + 2UL)) : 0UL;
        size_t start = 0;
        if (phase <= maxStart) start = (size_t)phase;
        else if (phase <= cycle) start = maxStart - (size_t)(phase - maxStart);
        else start = 0;
        return text.substring(start, start + maxChars);
    }

    return text.substring(0, visible);
}

void SentinelDisplay::drawBatteryIcon(int16_t x, int16_t y, uint8_t percent, bool valid) {
    if (!ready) return;

    // 14x7 compact battery glyph for the 128x64 Home title row.
    const int16_t bodyW = 13;
    const int16_t bodyH = 7;
    const int16_t tipX = x + bodyW;
    const int16_t tipY = y + 2;

    // Outline.
    for (int16_t px = 0; px < bodyW; ++px) {
        const int16_t topX = x + px;
        const int16_t bottomX = x + px;
        if (topX >= 0 && topX < WIDTH && y >= 0 && y < HEIGHT) {
            buffer[(y / 8) * WIDTH + topX] |= (uint8_t)(1U << (y % 8));
        }
        const int16_t by = y + bodyH - 1;
        if (bottomX >= 0 && bottomX < WIDTH && by >= 0 && by < HEIGHT) {
            buffer[(by / 8) * WIDTH + bottomX] |= (uint8_t)(1U << (by % 8));
        }
    }
    for (int16_t py = 0; py < bodyH; ++py) {
        const int16_t leftX = x;
        const int16_t rightX = x + bodyW - 1;
        const int16_t yy = y + py;
        if (yy < 0 || yy >= HEIGHT) continue;
        if (leftX >= 0 && leftX < WIDTH) {
            buffer[(yy / 8) * WIDTH + leftX] |= (uint8_t)(1U << (yy % 8));
        }
        if (rightX >= 0 && rightX < WIDTH) {
            buffer[(yy / 8) * WIDTH + rightX] |= (uint8_t)(1U << (yy % 8));
        }
    }

    // Terminal.
    if (tipX >= 0 && tipX < WIDTH && tipY >= 0 && tipY < HEIGHT) {
        buffer[(tipY / 8) * WIDTH + tipX] |= (uint8_t)(1U << (tipY % 8));
        if (tipY + 1 < HEIGHT) {
            buffer[((tipY + 1) / 8) * WIDTH + tipX] |= (uint8_t)(1U << ((tipY + 1) % 8));
        }
    }

    if (!valid) return;
    if (percent > 100) percent = 100;
    const int16_t innerLeft = x + 2;
    const int16_t innerRight = x + 10;
    const int16_t innerWidth = innerRight - innerLeft + 1;
    int16_t fillWidth = (int16_t)((((unsigned long)percent * innerWidth) + 50UL) / 100UL);
    if (percent > 0 && fillWidth < 1) fillWidth = 1;
    for (int16_t px = 0; px < fillWidth; ++px) {
        const int16_t xx = innerLeft + px;
        for (int16_t py = y + 2; py <= y + 4; ++py) {
            if (xx >= 0 && xx < WIDTH && py >= 0 && py < HEIGHT) {
                buffer[(py / 8) * WIDTH + xx] |= (uint8_t)(1U << (py % 8));
            }
        }
    }
}

void SentinelDisplay::drawVerticalBatteryIcon(int16_t x, int16_t y, uint8_t percent, bool valid) {
    if (!ready) return;
    if (percent > 100) percent = 100;

    const int16_t bodyW = 6;
    const int16_t bodyH = 13;

    // Vertical battery outline.
    for (int16_t px = 0; px < bodyW; ++px) {
        const int16_t xx = x + px;
        const int16_t topY = y;
        const int16_t bottomY = y + bodyH - 1;
        if (xx >= 0 && xx < WIDTH) {
            if (topY >= 0 && topY < HEIGHT) buffer[(topY / 8) * WIDTH + xx] |= (uint8_t)(1U << (topY % 8));
            if (bottomY >= 0 && bottomY < HEIGHT) buffer[(bottomY / 8) * WIDTH + xx] |= (uint8_t)(1U << (bottomY % 8));
        }
    }
    for (int16_t py = 0; py < bodyH; ++py) {
        const int16_t yy = y + py;
        if (yy < 0 || yy >= HEIGHT) continue;
        if (x >= 0 && x < WIDTH) buffer[(yy / 8) * WIDTH + x] |= (uint8_t)(1U << (yy % 8));
        if (x + bodyW - 1 >= 0 && x + bodyW - 1 < WIDTH) buffer[(yy / 8) * WIDTH + (x + bodyW - 1)] |= (uint8_t)(1U << (yy % 8));
    }

    // Top terminal.
    const int16_t tipY = y - 1;
    for (int16_t px = 2; px <= 3; ++px) {
        const int16_t xx = x + px;
        if (xx >= 0 && xx < WIDTH && tipY >= 0 && tipY < HEIGHT) buffer[(tipY / 8) * WIDTH + xx] |= (uint8_t)(1U << (tipY % 8));
    }

    if (!valid) return;

    const int16_t innerTop = y + 2;
    const int16_t innerBottom = y + bodyH - 3;
    const int16_t innerH = innerBottom - innerTop + 1;
    int16_t fillH = (int16_t)((((unsigned long)percent * innerH) + 50UL) / 100UL);
    if (percent > 0 && fillH < 1) fillH = 1;

    const int16_t fillTop = innerBottom - fillH + 1;
    for (int16_t py = fillTop; py <= innerBottom; ++py) {
        for (int16_t px = x + 2; px <= x + bodyW - 3; ++px) {
            if (px >= 0 && px < WIDTH && py >= 0 && py < HEIGHT) {
                buffer[(py / 8) * WIDTH + px] |= (uint8_t)(1U << (py % 8));
            }
        }
    }
}

void SentinelDisplay::drawText(int16_t x, int16_t y, const String& text) {
    if (text.length() == 0) return;

    const int maxPixel = WIDTH - 5;
    const size_t maxChars = (maxPixel - x >= 0) ? (size_t)((maxPixel - x) / 6 + 1) : 0;
    if (maxChars == 0) return;

    // Footer rows and titles stay static; content rows may scroll independently.
    const bool canMarquee = (y >= 8 && y <= 49);
    const String rendered = (text.length() > maxChars)
        ? (canMarquee ? animatedLine(text, x, y, maxChars) : text.substring(0, maxChars))
        : text;

    int16_t cursor = x;
    for (size_t i = 0; i < rendered.length(); ++i) {
        if (cursor > WIDTH - 5) break;
        drawChar(cursor, y, rendered[i]);
        cursor += 6;
    }
}

String SentinelDisplay::fitLine(const String& text) const {
    // Keep the complete string here; drawText() is the single place that applies
    // the OLED width policy, including per-line marquee behavior.
    return text;
}

static String displayStateLabel(const String& state) {
    if (state == "FRAG" || state == "FRAG TX") return "SENDING";
    if (state == "PENDING") return "WAITING";
    if (state == "STORED") return "STORED";
    if (state == "CUSTODY") return "HELD";
    if (state == "SENT") return "SENT";
    if (state == "DELIVERED") return "DELIVERED";
    return state;
}

static String displayPriorityLabel(const String& priority) {
    if (priority == "NORMAL") return "NORMAL";
    if (priority == "HIGH") return "HIGH";
    if (priority == "SOS") return "SOS";
    return priority.length() ? priority : "NORMAL";
}

void SentinelDisplay::showBoot(const String& nodeId, bool radioReady) {
    if (!ready) return;
    clearBuffer();
    drawText(0, 0, "SENTINELNET");
    drawText(0, 10, "NODE: " + fitLine(nodeId));
    drawText(0, 20, radioReady ? "RADIO: READY" : "RADIO: CHECK");
    drawText(0, 30, "MESH: STARTING");
    drawText(0, 40, "OLED: READY");
    drawText(0, 50, radioReady ? "PLEASE WAIT..." : "CHECK LORA");
    update();
}

void SentinelDisplay::showIdle(const String& nodeId,
                               size_t liveNeighbors,
                               size_t storedMessages,
                               size_t activeFragments,
                               bool online,
                               size_t knownDestinations,
                               size_t recentReceivedMessages,
                               const String& selectedDestination,
                               uint8_t batteryPercent,
                               uint8_t batteryDisplayStyle) {
    if (!ready) return;
    clearBuffer();
    drawText(0, 0, "SENTINELNET");

    const bool batteryValid = batteryPercent <= 100;
    const String batteryText = batteryValid ? String((unsigned long)batteryPercent) + "%" : "--%";

    // Battery display styles:
    // 0 = percent only
    // 1 = horizontal icon + percent
    // 2 = percent + horizontal icon (legacy/default)
    // 3 = horizontal icon only
    // 4 = vertical icon + percent (icon on right)
    // 5 = vertical icon only
    // 6 = vertical icon + charge percent (icon on left)
    switch (batteryDisplayStyle) {
        case 0:
            drawText(100, 0, batteryText);
            break;
        case 1:
            drawBatteryIcon(76, 0, batteryPercent, batteryValid);
            drawText(94, 0, batteryText);
            break;
        case 3:
            drawBatteryIcon(112, 0, batteryPercent, batteryValid);
            break;
        case 4:
            drawVerticalBatteryIcon(121, 1, batteryPercent, batteryValid);
            drawText(94, 0, batteryText);
            break;
        case 5:
            drawVerticalBatteryIcon(121, 1, batteryPercent, batteryValid);
            break;
        case 6:
            drawVerticalBatteryIcon(84, 1, batteryPercent, batteryValid);
            drawText(94, 0, batteryText);
            break;
        case 2:
        default:
            drawText(88, 0, batteryText);
            drawBatteryIcon(112, 0, batteryPercent, batteryValid);
            break;
    }

    drawText(0, 10, "NODE: " + fitLine(nodeId));
    drawText(0, 20, "TO: " + fitLine(selectedDestination.length() ? selectedDestination : "CHOOSE TARGET"));
    drawText(0, 30, "DIRECT:" + String((unsigned long)liveNeighbors) +
                     " STORE:" + String((unsigned long)storedMessages));
    drawText(0, 40, "Known: " + String((unsigned long)knownDestinations));
    drawText(0, 50, "Recent Msgs: " + String((unsigned long)recentReceivedMessages));
    update();
}

void SentinelDisplay::showDestinationMenu(const String& first,
                                          const String& second,
                                          const String& third,
                                          size_t totalDestinations,
                                          uint8_t selectedRow) {
    if (!ready) return;
    clearBuffer();

    if (selectedRow > 2) selectedRow = 0;

    drawText(0, 0, "SEND MESSAGE TO");

    const String firstPrefix = (selectedRow == 0) ? "> " : "  ";
    const String secondPrefix = (selectedRow == 1) ? "> " : "  ";
    const String thirdPrefix = (selectedRow == 2) ? "> " : "  ";

    if (first.length()) drawText(0, 9, firstPrefix + fitLine(first));
    if (second.length()) drawText(0, 18, secondPrefix + fitLine(second));
    if (third.length()) drawText(0, 27, thirdPrefix + fitLine(third));

    drawText(0, 36, "KNOWN: " + String((unsigned long)totalDestinations));
    drawText(0, 45, "HOLD P/N = SCROLL");
    drawText(0, 54, "SEL = OK   BACK = HOME");
    update();
}

void SentinelDisplay::showDestinationSelected(const String& destination) {
    showUiNotice("TARGET READY",
                 fitLine(destination),
                 "SEL = CHOOSE PRIORITY",
                 "BACK = HOME");
}

void SentinelDisplay::showExpiryCountdown(const String& state,
                                           const String& destination,
                                           const String& priority,
                                           unsigned long remainingSeconds) {
    if (!ready) return;

    clearBuffer();
    drawText(0, 0, "MESSAGE STATUS");
    drawText(0, 10, displayStateLabel(state));
    drawText(0, 20, "TO: " + fitLine(destination));
    drawText(0, 30, displayPriorityLabel(priority) + " PRIORITY");
    drawText(0, 40, "TIME LEFT: " + formatRemaining(remainingSeconds));
    drawText(0, 50, "P/N PAGE  SEL MENU");
    update();
}

void SentinelDisplay::showNetworkStatus(const String& state,
                                         const String& destination,
                                         const String& route,
                                         const String& detail) {
    if (!ready) return;

    clearBuffer();
    drawText(0, 0, displayStateLabel(state));
    drawText(0, 9, "TO: " + fitLine(destination.length() ? destination : "-"));

    String routeLine1 = route;
    String routeLine2 = "";
    if (routeLine1.length() > TEXT_COLUMNS) {
        int split = -1;
        const int maxIndex = (int)TEXT_COLUMNS;
        for (int i = 0; i <= maxIndex && i < (int)routeLine1.length(); ++i) {
            if (routeLine1[i] == ' ' && i > 1) split = i;
        }
        if (split <= 0) split = maxIndex;
        routeLine2 = routeLine1.substring(split);
        routeLine1 = routeLine1.substring(0, split);
        routeLine2.trim();
    }

    if (routeLine1.length()) drawText(0, 19, "PATH: " + fitLine(routeLine1));
    else drawText(0, 19, "PATH: DIRECT");
    if (routeLine2.length()) drawText(0, 29, fitLine(routeLine2));

    const int detailY = routeLine2.length() ? 40 : 30;
    drawText(0, detailY, fitLine(detail));
    drawText(0, 54, "SEL = MENU");
    update();
}

size_t SentinelDisplay::messagePageCount(const String& text) const {
    return countMessagePages(text);
}

void SentinelDisplay::showMessagePage(const String& sender,
                                      const String& priority,
                                      const String& text,
                                      size_t pageIndex,
                                      size_t pageCount,
                                      unsigned long remainingSeconds,
                                      bool outgoing,
                                      bool historyItem,
                                      bool showExpiry) {
    if (!ready) return;

    if (pageCount == 0) pageCount = 1;
    if (pageIndex >= pageCount) pageIndex = pageCount - 1;

    String lines[4];
    buildMessagePageLines(text, pageIndex, lines);

    clearBuffer();
    String header;
    if (historyItem) {
        header = displayPriorityLabel(priority) +
                 (outgoing ? " SENT " : " RECEIVED ") +
                 String((unsigned long)(pageIndex + 1)) + "/" +
                 String((unsigned long)pageCount);
    } else if (outgoing) {
        header = displayPriorityLabel(priority) +
                 " SENT " +
                 String((unsigned long)(pageIndex + 1)) + "/" +
                 String((unsigned long)pageCount);
    } else if (showExpiry) {
        header = displayPriorityLabel(priority) +
                 " " + formatRemaining(remainingSeconds) +
                 " " + String((unsigned long)(pageIndex + 1)) + "/" +
                 String((unsigned long)pageCount);
    } else {
        header = displayPriorityLabel(priority) +
                 " " + String((unsigned long)(pageIndex + 1)) + "/" +
                 String((unsigned long)pageCount);
    }
    drawText(0, 0, fitLine(header));
    drawText(0, 9, String(outgoing ? "TO: " : "FROM: ") + fitLine(sender));
    if (lines[0].length()) drawText(0, 19, lines[0]);
    if (lines[1].length()) drawText(0, 29, lines[1]);
    if (lines[2].length()) drawText(0, 39, lines[2]);
    if (lines[3].length()) drawText(0, 49, lines[3]);
    drawText(0, 57, "P/N PAGE  SEL ACT  BACK");
    update();
}

void SentinelDisplay::showListMenu(const String& title,
                                   const String& first,
                                   const String& second,
                                   const String& third,
                                   size_t totalItems,
                                   uint8_t selectedRow,
                                   size_t selectedItemIndex,
                                   const String& footer) {
    if (!ready) return;
    clearBuffer();
    if (selectedRow > 2) selectedRow = 0;
    drawText(0, 0, fitLine(title));
    const String rows[3] = { first, second, third };
    for (uint8_t row = 0; row < 3; ++row) {
        if (!rows[row].length()) continue;
        const String prefix = (row == selectedRow) ? "> " : "  ";
        drawText(0, 10 + (row * 10), prefix + fitLine(rows[row]));
    }
    if (totalItems > 3) {
        // selectedItemIndex is the actual list position; selectedRow is only
        // the row inside the three-item viewport. Using selectedRow here made
        // long lists appear stuck at 1/8, 2/8, 3/8 while the selection moved.
        drawText(0, 40, "ITEM " + String((unsigned long)(selectedItemIndex + 1)) + "/" + String((unsigned long)totalItems));
    }
    drawText(0, 52, fitLine(footer));
    update();
}

void SentinelDisplay::showConfirmSend(const String& destination,
                                      const String& priority,
                                      const String& messagePreview,
                                      uint8_t selectedRow) {
    if (!ready) return;
    clearBuffer();
    drawText(0, 0, "CONFIRM SEND");
    drawText(0, 10, "TO: " + fitLine(destination));
    drawText(0, 20, "PRIORITY: " + fitLine(priority));
    drawText(0, 30, fitLine(messagePreview.length() ? messagePreview : "MESSAGE"));
    drawText(0, 40, (selectedRow == 0 ? "> YES" : "  YES") + String("     ") + (selectedRow == 1 ? "> NO" : "  NO"));
    drawText(0, 52, "P/N CHANGE  SEL OK");
    update();
}

void SentinelDisplay::showNetworkSummary(size_t directCount, size_t knownCount,
                                         size_t storedCount, size_t activeFragments) {
    if (!ready) return;
    clearBuffer();
    drawText(0, 0, "NETWORK STATUS");
    drawText(0, 12, "DIRECT: " + String((unsigned long)directCount));
    drawText(0, 23, "KNOWN : " + String((unsigned long)knownCount));
    drawText(64, 12, "STORE: " + String((unsigned long)storedCount));
    drawText(64, 23, "FRAG : " + String((unsigned long)activeFragments));
    drawText(0, 40, "MESH ROUTING READY");
    drawText(0, 52, "BACK = HOME");
    update();
}

void SentinelDisplay::showSimpleScreen(const String& title,
                                       const String& line1,
                                       const String& line2,
                                       const String& line3,
                                       const String& footer) {
    if (!ready) return;
    clearBuffer();
    drawText(0, 0, fitLine(title));
    if (line1.length()) drawText(0, 14, fitLine(line1));
    if (line2.length()) drawText(0, 26, fitLine(line2));
    if (line3.length()) drawText(0, 38, fitLine(line3));
    drawText(0, 52, fitLine(footer));
    update();
}

void SentinelDisplay::showUiNotice(const String& title,
                                    const String& line1,
                                    const String& line2,
                                    const String& line3) {
    if (!ready) return;
    clearBuffer();
    drawText(0, 0, fitLine(title));
    if (line1.length()) drawText(0, 18, fitLine(line1));
    if (line2.length()) drawText(0, 30, fitLine(line2));
    if (line3.length()) drawText(0, 42, fitLine(line3));
    drawText(0, 54, "P/N = CHANGE  SEL = OK");
    update();
}

