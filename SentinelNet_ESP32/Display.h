#ifndef SENTINEL_DISPLAY_H
#define SENTINEL_DISPLAY_H

#include <Arduino.h>
#include <Wire.h>

// Level 1 OLED hardware defaults.
#ifndef SENTINELNET_OLED_SDA_PIN
#define SENTINELNET_OLED_SDA_PIN 21
#endif

#ifndef SENTINELNET_OLED_SCL_PIN
#define SENTINELNET_OLED_SCL_PIN 22
#endif

#ifndef SENTINELNET_OLED_I2C_ADDRESS
#define SENTINELNET_OLED_I2C_ADDRESS 0x3C
#endif

class SentinelDisplay {
public:
    SentinelDisplay();

    // Small self-contained SSD1306 128x64 I2C driver. No external graphics
    // library is required for the OLED layer.
    bool begin(uint8_t address = SENTINELNET_OLED_I2C_ADDRESS,
               int sda = SENTINELNET_OLED_SDA_PIN,
               int scl = SENTINELNET_OLED_SCL_PIN);

    bool isReady() const;
    void setContrast(uint8_t contrast);
    void showBoot(const String& nodeId, bool radioReady);
    void showIdle(const String& nodeId,
                  size_t liveNeighbors,
                  size_t storedMessages,
                  size_t activeFragments,
                  bool online,
                  size_t knownDestinations = 0,
                  size_t recentReceivedMessages = 0,
                  const String& selectedDestination = "",
                  uint8_t batteryPercent = 255,
                  uint8_t batteryDisplayStyle = 2);
    void showDestinationMenu(const String& first,
                             const String& second,
                             const String& third,
                             size_t totalDestinations,
                             uint8_t selectedRow);
    void showDestinationSelected(const String& destination);
    void showListMenu(const String& title,
                      const String& first,
                      const String& second,
                      const String& third,
                      size_t totalItems,
                      uint8_t selectedRow,
                      size_t selectedItemIndex,
                      const String& footer = "P/N MOVE  SEL OK");
    void showConfirmSend(const String& destination,
                         const String& priority,
                         const String& messagePreview,
                         uint8_t selectedRow);
    void showNetworkSummary(size_t directCount, size_t knownCount,
                            size_t storedCount, size_t activeFragments);
    void showSimpleScreen(const String& title,
                          const String& line1 = "",
                          const String& line2 = "",
                          const String& line3 = "",
                          const String& footer = "BACK = HOME");
    void showExpiryCountdown(const String& state,
                             const String& destination,
                             const String& priority,
                             unsigned long remainingSeconds);
    void showNetworkStatus(const String& state,
                           const String& destination,
                           const String& route,
                           const String& detail);

    // Long-message viewer. The message body is paged to fit the 128x64 screen.
    // pageIndex is zero-based; pageCount is the total number of available pages.
    size_t messagePageCount(const String& text) const;
    void showMessagePage(const String& sender,
                         const String& priority,
                         const String& text,
                         size_t pageIndex,
                         size_t pageCount,
                         unsigned long remainingSeconds = 0,
                         bool outgoing = false,
                         bool historyItem = false,
                         bool showExpiry = true);

    void showUiNotice(const String& title,
                      const String& line1 = "",
                      const String& line2 = "",
                      const String& line3 = "");
    void clear();

private:
    static const uint8_t WIDTH = 128;
    static const uint8_t HEIGHT = 64;
    static const uint8_t PAGES = 8;
    static const uint8_t TEXT_COLUMNS = 21;

    uint8_t i2cAddress;
    bool ready;
    uint8_t buffer[WIDTH * PAGES];

    void command(uint8_t value);
    void update();
    void clearBuffer();
    void drawChar(int16_t x, int16_t y, char c);
    void drawText(int16_t x, int16_t y, const String& text);
    void drawBatteryIcon(int16_t x, int16_t y, uint8_t percent, bool valid);
    void drawVerticalBatteryIcon(int16_t x, int16_t y, uint8_t percent, bool valid);
    struct MarqueeState {
        int16_t x;
        int16_t y;
        String text;
        unsigned long startedAt;
    };
    MarqueeState marqueeStates[8];
    String animatedLine(const String& text, int16_t x, int16_t y, size_t maxChars);
    String fitLine(const String& text) const;
};

#endif
