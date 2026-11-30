#pragma once

#include <Arduino.h>
#include <string.h>

// Driver for LGL VFD Studio 8-digit 5x7 dot-matrix VFD
// (Futaba 8-MD-06INKM / chip-in-glass SPI-compatible controller)
// Protocol: software SPI Mode 3 (CPOL=1, CPHA=1), LSB-first.
// Supports 180-degree rotation in software using all 8 CGRAM slots (1 per digit).
class VfdDisplay {
public:
    static constexpr uint8_t DIGITS = 8;
    static constexpr char CHAR_DEGREE = 0x01; // Non-zero marker for degree symbol

    VfdDisplay(int csPin, int rstPin, int clkPin, int dinPin, bool rotate180 = true)
        : _csPin(csPin),
          _rstPin(rstPin),
          _clkPin(clkPin),
          _dinPin(dinPin),
          _rotate180(rotate180) {
        memset(_lastFrame, 0, sizeof(_lastFrame));
    }

    void begin(uint8_t brightness = 0xC0) {
        pinMode(_csPin, OUTPUT);
        pinMode(_clkPin, OUTPUT);
        pinMode(_dinPin, OUTPUT);
        digitalWrite(_csPin, HIGH);
        digitalWrite(_clkPin, HIGH);
        digitalWrite(_dinPin, LOW);

        if (_rstPin >= 0) {
            pinMode(_rstPin, OUTPUT);
            digitalWrite(_rstPin, LOW);
            delay(20);
            digitalWrite(_rstPin, HIGH);
            delay(50);
        }

        sendCommand(CMD_NUM_DIGITS, DIGITS - 1);
        setBrightness(brightness);

        if (_rotate180) {
            // Bind physical digits 0..7 to CGRAM slots 0..7
            static const uint8_t blank[5] = {0, 0, 0, 0, 0};
            for (uint8_t i = 0; i < DIGITS; i++) {
                defineChar(i, blank);
                writeDigit(i, i);
            }
        } else {
            // Upload 5x7 degree symbol to CGRAM slot 1
            static const uint8_t degreeGlyph[5] = {0x00, 0x02, 0x05, 0x02, 0x00};
            defineChar(static_cast<uint8_t>(CHAR_DEGREE), degreeGlyph);
        }

        clear();
        setDisplayOn(true);
    }

    void setBrightness(uint8_t brightness) {
        sendCommand(CMD_DIMMING, brightness);
    }

    void setDisplayOn(bool on) {
        sendCommand(on ? CMD_DISPLAY_ON : CMD_ALL_OFF);
    }

    void setAllOn() {
        sendCommand(CMD_ALL_ON);
    }

    void setRawPins(bool cs, bool rst, bool clk, bool din) {
        digitalWrite(_csPin, cs ? HIGH : LOW);
        if (_rstPin >= 0) digitalWrite(_rstPin, rst ? HIGH : LOW);
        digitalWrite(_clkPin, clk ? HIGH : LOW);
        digitalWrite(_dinPin, din ? HIGH : LOW);
    }

    void defineChar(uint8_t slot, const uint8_t cols[5]) {
        if (slot >= 8) return;
        digitalWrite(_csPin, LOW);
        delayMicroseconds(2);
        writeByte(CMD_CGRAM_WRITE | slot);
        for (uint8_t i = 0; i < 5; i++) {
            writeByte(cols[i]);
        }
        delayMicroseconds(2);
        digitalWrite(_csPin, HIGH);
        delayMicroseconds(2);
    }

    void clear() {
        memset(_lastFrame, 0, sizeof(_lastFrame));
        print("        ");
    }

    // Displays up to 8 characters, right-padded with spaces.
    // Skips bus writes when the frame matches the previous frame.
    void print(const char* text) {
        char frame[DIGITS];
        size_t len = text ? strlen(text) : 0;
        for (uint8_t i = 0; i < DIGITS; i++) {
            frame[i] = (i < len) ? text[i] : ' ';
        }

        if (memcmp(_lastFrame, frame, DIGITS) == 0) {
            return;
        }

        if (_rotate180) {
            for (uint8_t i = 0; i < DIGITS; i++) {
                if (_lastFrame[i] == frame[i]) continue;
                uint8_t rotated[5];
                const uint8_t* glyph = getGlyph(frame[i]);
                for (uint8_t c = 0; c < 5; c++) {
                    rotated[c] = reverse7Bits(glyph[4 - c]);
                }
                defineChar(static_cast<uint8_t>((DIGITS - 1) - i), rotated);
            }
        } else {
            for (uint8_t i = 0; i < DIGITS; i++) {
                if (_lastFrame[i] == frame[i]) continue;
                writeDigit(i, static_cast<uint8_t>(frame[i]));
            }
        }

        sendCommand(CMD_DISPLAY_ON);
        memcpy(_lastFrame, frame, DIGITS);
    }

private:
    static constexpr uint8_t CMD_DCRAM_WRITE = 0x20;
    static constexpr uint8_t CMD_CGRAM_WRITE = 0x40;
    static constexpr uint8_t CMD_NUM_DIGITS  = 0xE0;
    static constexpr uint8_t CMD_DIMMING     = 0xE4;
    static constexpr uint8_t CMD_DISPLAY_ON  = 0xE8;
    static constexpr uint8_t CMD_ALL_ON      = 0xE9;
    static constexpr uint8_t CMD_ALL_OFF     = 0xEA;

    int _csPin;
    int _rstPin;
    int _clkPin;
    int _dinPin;
    bool _rotate180;
    char _lastFrame[DIGITS];

    static uint8_t reverse7Bits(uint8_t b) {
        uint8_t r = 0;
        for (uint8_t i = 0; i < 7; i++) {
            if (b & (1u << i)) r |= (1u << (6 - i));
        }
        return r;
    }

    static const uint8_t* getGlyph(char ch) {
        static const uint8_t DEGREE_GLYPH[5] = {0x00, 0x02, 0x05, 0x02, 0x00};
        if (ch == CHAR_DEGREE) return DEGREE_GLYPH;

        // Standard 5x7 ASCII font (0x20..0x7E), column-major, bit0=top..bit6=bottom
        static const uint8_t FONT_5X7[95][5] = {
            {0x00, 0x00, 0x00, 0x00, 0x00}, // ' ' (0x20)
            {0x00, 0x00, 0x5F, 0x00, 0x00}, // '!'
            {0x00, 0x07, 0x00, 0x07, 0x00}, // '"'
            {0x14, 0x7F, 0x14, 0x7F, 0x14}, // '#'
            {0x24, 0x2A, 0x7F, 0x2A, 0x12}, // '$'
            {0x23, 0x13, 0x08, 0x64, 0x62}, // '%'
            {0x36, 0x49, 0x55, 0x22, 0x50}, // '&'
            {0x00, 0x05, 0x03, 0x00, 0x00}, // '''
            {0x00, 0x1C, 0x22, 0x41, 0x00}, // '('
            {0x00, 0x41, 0x22, 0x1C, 0x00}, // ')'
            {0x14, 0x08, 0x3E, 0x08, 0x14}, // '*'
            {0x08, 0x08, 0x3E, 0x08, 0x08}, // '+'
            {0x00, 0x50, 0x30, 0x00, 0x00}, // ','
            {0x08, 0x08, 0x08, 0x08, 0x08}, // '-'
            {0x00, 0x60, 0x60, 0x00, 0x00}, // '.'
            {0x20, 0x10, 0x08, 0x04, 0x02}, // '/'
            {0x3E, 0x51, 0x49, 0x45, 0x3E}, // '0'
            {0x00, 0x42, 0x7F, 0x40, 0x00}, // '1'
            {0x42, 0x61, 0x51, 0x49, 0x46}, // '2'
            {0x21, 0x41, 0x45, 0x4B, 0x31}, // '3'
            {0x18, 0x14, 0x12, 0x7F, 0x10}, // '4'
            {0x27, 0x45, 0x45, 0x45, 0x39}, // '5'
            {0x3C, 0x4A, 0x49, 0x49, 0x30}, // '6'
            {0x01, 0x71, 0x09, 0x05, 0x03}, // '7'
            {0x36, 0x49, 0x49, 0x49, 0x36}, // '8'
            {0x06, 0x49, 0x49, 0x29, 0x1E}, // '9'
            {0x00, 0x36, 0x36, 0x00, 0x00}, // ':'
            {0x00, 0x56, 0x36, 0x00, 0x00}, // ';'
            {0x08, 0x14, 0x22, 0x41, 0x00}, // '<'
            {0x14, 0x14, 0x14, 0x14, 0x14}, // '='
            {0x00, 0x41, 0x22, 0x14, 0x08}, // '>'
            {0x02, 0x01, 0x51, 0x09, 0x06}, // '?'
            {0x32, 0x49, 0x79, 0x41, 0x3E}, // '@'
            {0x7E, 0x11, 0x11, 0x11, 0x7E}, // 'A'
            {0x7F, 0x49, 0x49, 0x49, 0x36}, // 'B'
            {0x3E, 0x41, 0x41, 0x41, 0x22}, // 'C'
            {0x7F, 0x41, 0x41, 0x22, 0x1C}, // 'D'
            {0x7F, 0x49, 0x49, 0x49, 0x41}, // 'E'
            {0x7F, 0x09, 0x09, 0x09, 0x01}, // 'F'
            {0x3E, 0x41, 0x49, 0x49, 0x7A}, // 'G'
            {0x7F, 0x08, 0x08, 0x08, 0x7F}, // 'H'
            {0x00, 0x41, 0x7F, 0x41, 0x00}, // 'I'
            {0x20, 0x40, 0x41, 0x3F, 0x01}, // 'J'
            {0x7F, 0x08, 0x14, 0x22, 0x41}, // 'K'
            {0x7F, 0x40, 0x40, 0x40, 0x40}, // 'L'
            {0x7F, 0x02, 0x0C, 0x02, 0x7F}, // 'M'
            {0x7F, 0x04, 0x08, 0x10, 0x7F}, // 'N'
            {0x3E, 0x41, 0x41, 0x41, 0x3E}, // 'O'
            {0x7F, 0x09, 0x09, 0x09, 0x06}, // 'P'
            {0x3E, 0x41, 0x51, 0x21, 0x5E}, // 'Q'
            {0x7F, 0x09, 0x19, 0x29, 0x46}, // 'R'
            {0x46, 0x49, 0x49, 0x49, 0x31}, // 'S'
            {0x01, 0x01, 0x7F, 0x01, 0x01}, // 'T'
            {0x3F, 0x40, 0x40, 0x40, 0x3F}, // 'U'
            {0x1F, 0x20, 0x40, 0x20, 0x1F}, // 'V'
            {0x3F, 0x40, 0x38, 0x40, 0x3F}, // 'W'
            {0x63, 0x14, 0x08, 0x14, 0x63}, // 'X'
            {0x07, 0x08, 0x70, 0x08, 0x07}, // 'Y'
            {0x61, 0x51, 0x49, 0x45, 0x43}, // 'Z'
            {0x00, 0x7F, 0x41, 0x41, 0x00}, // '['
            {0x02, 0x04, 0x08, 0x10, 0x20}, // '\'
            {0x00, 0x41, 0x41, 0x7F, 0x00}, // ']'
            {0x04, 0x02, 0x01, 0x02, 0x04}, // '^'
            {0x40, 0x40, 0x40, 0x40, 0x40}, // '_'
            {0x00, 0x01, 0x02, 0x04, 0x00}, // '`'
            {0x20, 0x54, 0x54, 0x54, 0x78}, // 'a'
            {0x7F, 0x48, 0x44, 0x44, 0x38}, // 'b'
            {0x38, 0x44, 0x44, 0x44, 0x20}, // 'c'
            {0x38, 0x44, 0x44, 0x48, 0x7F}, // 'd'
            {0x38, 0x54, 0x54, 0x54, 0x18}, // 'e'
            {0x08, 0x7E, 0x09, 0x01, 0x02}, // 'f'
            {0x0C, 0x52, 0x52, 0x52, 0x3E}, // 'g'
            {0x7F, 0x08, 0x04, 0x04, 0x78}, // 'h'
            {0x00, 0x44, 0x7D, 0x40, 0x00}, // 'i'
            {0x20, 0x40, 0x44, 0x3D, 0x00}, // 'j'
            {0x7F, 0x10, 0x28, 0x44, 0x00}, // 'k'
            {0x00, 0x41, 0x7F, 0x40, 0x00}, // 'l'
            {0x7C, 0x04, 0x18, 0x04, 0x78}, // 'm'
            {0x7C, 0x08, 0x04, 0x04, 0x78}, // 'n'
            {0x38, 0x44, 0x44, 0x44, 0x38}, // 'o'
            {0x7C, 0x14, 0x14, 0x14, 0x08}, // 'p'
            {0x08, 0x14, 0x14, 0x18, 0x7C}, // 'q'
            {0x7C, 0x08, 0x04, 0x04, 0x08}, // 'r'
            {0x48, 0x54, 0x54, 0x54, 0x20}, // 's'
            {0x04, 0x3F, 0x44, 0x40, 0x20}, // 't'
            {0x3C, 0x40, 0x40, 0x20, 0x7C}, // 'u'
            {0x1C, 0x20, 0x40, 0x20, 0x1C}, // 'v'
            {0x3C, 0x40, 0x30, 0x40, 0x3C}, // 'w'
            {0x44, 0x28, 0x10, 0x28, 0x44}, // 'x'
            {0x0C, 0x50, 0x50, 0x50, 0x3C}, // 'y'
            {0x44, 0x64, 0x54, 0x4C, 0x44}, // 'z'
            {0x00, 0x08, 0x36, 0x41, 0x00}, // '{'
            {0x00, 0x00, 0x7F, 0x00, 0x00}, // '|'
            {0x00, 0x41, 0x36, 0x08, 0x00}, // '}'
            {0x08, 0x04, 0x08, 0x10, 0x08}, // '~' (0x7E)
        };

        if (ch < 0x20 || ch > 0x7E) return FONT_5X7[0];
        return FONT_5X7[ch - 0x20];
    }

    void writeDigit(uint8_t pos, uint8_t code) {
        digitalWrite(_csPin, LOW);
        delayMicroseconds(2);
        writeByte(CMD_DCRAM_WRITE | (pos & 0x07));
        writeByte(code);
        delayMicroseconds(2);
        digitalWrite(_csPin, HIGH);
        delayMicroseconds(2);
    }

    void writeByte(uint8_t data) {
        for (uint8_t i = 0; i < 8; i++) {
            digitalWrite(_clkPin, LOW);
            digitalWrite(_dinPin, (data & 0x01) ? HIGH : LOW);
            delayMicroseconds(2);
            digitalWrite(_clkPin, HIGH);
            delayMicroseconds(2);
            data >>= 1;
        }
    }

    void sendCommand(uint8_t cmd) {
        digitalWrite(_csPin, LOW);
        delayMicroseconds(2);
        writeByte(cmd);
        delayMicroseconds(2);
        digitalWrite(_csPin, HIGH);
        delayMicroseconds(2);
    }

    void sendCommand(uint8_t cmd, uint8_t arg) {
        digitalWrite(_csPin, LOW);
        delayMicroseconds(2);
        writeByte(cmd);
        writeByte(arg);
        delayMicroseconds(2);
        digitalWrite(_csPin, HIGH);
        delayMicroseconds(2);
    }
};
