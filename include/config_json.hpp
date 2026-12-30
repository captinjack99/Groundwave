/**
 * @file config_json.hpp
 * @brief JSON serialization/deserialization for AppState config
 *
 * Saves/loads: presets (8 slots), alarm thresholds, active preset, TX config.
 * Pure C++17 — no Qt dependency. Hand-rolled JSON for zero external deps.
 * Lives in gw_core so config can be tested headless.
 *
 * Trust model: a config file is untrusted input. It can be hand-edited,
 * truncated, copied between machines, or shared by another user. Nothing in
 * here may build an invalid DSP chain out of it:
 *   - the reader bounds input size and nesting depth (a deep document used to
 *     exhaust the stack before any validation ran),
 *   - every numeric field is type-checked, finiteness-checked and
 *     range-checked as it is read,
 *   - validateAppState() then clamps the live params AND every preset slot
 *     through one shared validateParams(), returning a list of the fields it
 *     had to change so the caller can tell the user,
 *   - the document is parsed strictly (a file cut off mid-way, text after the
 *     end, a duplicate key, a malformed number are refused with the position),
 *     a field of the wrong type refuses the file, and the whole file is
 *     applied or none of it (loadConfigDocument),
 *   - a configuration file never keys the transmitter.
 *
 * Version 4 groups the device rates ("device"), lists one or two carriers
 * ("carriers", each with its numerology or a band "plan"), and keeps the rest
 * of version 3. Version 5 (kConfigVersion) is version 4 without the frame
 * length in "frame_profile". Version 4 files still load, and versions 2 and 3
 * load into carrier 1.
 *
 * Names (all keys optional): "station_name", and each stream's "name", go on
 * the air. Text that is not UTF-8, control characters, and what is past 31
 * bytes are dropped with a note. "listen_off" lists the streams this listener
 * has turned off.
 *
 * Wiring and calibration (all keys optional): each carrier's "tx_route",
 * "rx_route" ("real(<channel>)" or "iq(<I>,<Q>)", 0-based) and
 * "injection_percent"; the top-level "routing" (capture_channels,
 * playback_channels, pass_through entries of capture, playback, and
 * delay_samples) and "calibration" sections. A file without them, and every
 * version 2 or 3 file, loads to the defaults: both channel counts 0 (the
 * device is opened as one mixed channel), routes real(0), no injection, no
 * pass-through. These keys always replace the previous wiring on a load; they
 * never keep it. Numbers are clamped into range with a note; a value of the
 * wrong type, a route that does not parse, a channel number that is not a
 * whole number, or a wiring routingProblem() refuses is a refusal. The loader
 * can compare routes with the channel counts written in the file; the real
 * device's channel count is known only to the engine when it opens the device.
 * Carrier entries (all keys optional, none required except a plan's own): a key
 * an entry lacks takes the default of its field, never the value the session
 * held, for carrier 1 as for carrier 2. The defaults are those of OFDMParams and
 * FrameParams (16-QAM, cyclic prefix 1/8, no CP window, no PAPR reserve, FEC rate
 * 1/2, a preamble every 50 frames, and without a plan FFT 256 at 48 kHz with
 * automatic guards) and a version 4 file carries no other state of the carrier.
 * Preamble (optional): a carrier's "frame_profile" object, {"long_syms": K},
 * pins the number of long preamble bodies (0 or 2 to 16). 0 means derive it
 * from the modes the plan declares; both ends of a link must carry the same
 * value. It is written only when it is not 0, so a file without it loads and
 * saves unchanged, and it is not part of a preset. A value out of range or not
 * a whole number refuses the file. The frame length is fixed by the air format:
 * a "symbols" key from a version 4 file is dropped, with a note when it pinned
 * a length.
 * Session persistence for the application is loadSessionState() and
 * saveSessionState() at the end of this file.
 */
#pragma once

#include "app_state.hpp"
#include "carrier_link.hpp"
#include "channelizer.hpp"
#include "link_modes.hpp"
#include "snr_calculator.hpp"
#include <algorithm>
#include <array>
#include <string>
#include <sstream>
#include <fstream>
#include <stdexcept>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>
#include <set>
#include <memory>
#include <optional>
#include <filesystem>
#include <system_error>

namespace gw {

// =========================================================================
// JSON Writer (minimal, generates compact JSON)
// =========================================================================

class JsonWriter {
public:
    std::string result() const { return ss_.str(); }

    void beginObject()     { comma(); ss_ << '{'; needs_comma_ = false; }
    void endObject()       { ss_ << '}'; needs_comma_ = true; }
    void beginArray()      { comma(); ss_ << '['; needs_comma_ = false; }
    void endArray()        { ss_ << ']'; needs_comma_ = true; }

    void key(const char* k) {
        comma(); ss_ << '"' << k << "\":";
        needs_comma_ = false;
    }

    void valueStr(const char* v) {
        comma();
        ss_ << '"';
        for (const char* p = v; *p; ++p) {
            switch (*p) {
                case '"':  ss_ << "\\\""; break;
                case '\\': ss_ << "\\\\"; break;
                case '\n': ss_ << "\\n";  break;
                case '\r': ss_ << "\\r";  break;
                case '\t': ss_ << "\\t";  break;
                default:
                    if (static_cast<unsigned char>(*p) < 0x20) {
                        char esc[8];
                        std::snprintf(esc, sizeof(esc), "\\u%04x",
                                      static_cast<unsigned>(static_cast<unsigned char>(*p)));
                        ss_ << esc;
                    } else {
                        ss_ << *p;
                    }
            }
        }
        ss_ << '"';
    }

    void valueInt(int64_t v)    { comma(); ss_ << v; }
    void valueBool(bool v)      { comma(); ss_ << (v ? "true" : "false"); }
    void valueNull()            { comma(); ss_ << "null"; }
    void valueFloat(double v)   {
        comma();
        // JSON has no nan/inf literal; "%.8g" would emit "nan"/"inf" which
        // our reader rejects and silently drops the field. Emit 0
        // for any non-finite value so the document stays valid and the
        // field round-trips to a sane default.
        if (!std::isfinite(v)) v = 0.0;
        char buf[64];
        std::snprintf(buf, sizeof(buf), "%.8g", v);
        // Eight digits do not always bring a float back exactly; nine do.
        if (static_cast<float>(std::strtod(buf, nullptr)) != static_cast<float>(v))
            std::snprintf(buf, sizeof(buf), "%.9g", v);
        ss_ << buf;
    }
    /** A double, in the shortest form that reads back to the same value. */
    void valueDouble(double v) {
        comma();
        if (!std::isfinite(v)) v = 0.0;   // the writer's callers check first
        char buf[64];
        std::snprintf(buf, sizeof(buf), "%.15g", v);
        if (std::strtod(buf, nullptr) != v)
            std::snprintf(buf, sizeof(buf), "%.17g", v);
        ss_ << buf;
    }

private:
    void comma() { if (needs_comma_) ss_ << ','; needs_comma_ = true; }
    std::ostringstream ss_;
    bool needs_comma_ = false;
};

// =========================================================================
// File format version
// =========================================================================

/// Version this build writes. Versions 2 and 3 are still read, into carrier 1
/// with no plan (version 2 differs from 3 in the meaning of the converter-
/// filter tap counts, which the reader translates, see
/// detail::readModemRestFields). Version 4 adds "device" and "carriers",
/// and version 5 drops "symbols" from a carrier's "frame_profile".
constexpr int kConfigVersion = 5;

// =========================================================================
// Reader limits
// =========================================================================

namespace json_limits {
    /// Maximum container nesting the reader will follow. parseValue /
    /// parseObject / parseArray recurse into each other, and so does the
    /// JsonValue destructor, so document depth is C++ stack depth: ~350 B
    /// per level measured with g++ 13, against a 1 MiB default main-thread
    /// stack on Windows. A file of a few thousand '[' therefore killed the
    /// process with a guard-page fault that no catch(...) can see. Real
    /// configs nest 3 levels; 64 is far beyond any legitimate document.
    constexpr size_t MAX_DEPTH = 64;

    /// Maximum config file / JSON string size accepted. A full config with
    /// all 8 presets and 8 streams is under 8 KB; 4 MiB leaves room for
    /// future growth while bounding the parse cost of a hostile file.
    constexpr size_t MAX_INPUT_BYTES = 4u * 1024u * 1024u;

    /// Cap on the number of validation messages returned to the caller, so
    /// a file full of bad fields cannot balloon the error list.
    constexpr size_t MAX_ERRORS = 64;
}

// =========================================================================
// JSON Reader (minimal recursive-descent parser)
// =========================================================================

struct JsonValue;
using JsonObject = std::vector<std::pair<std::string, JsonValue>>;
using JsonArray  = std::vector<JsonValue>;

struct JsonValue {
    enum Type { Null, Bool, Number, String, Object, Array } type = Null;
    bool        b = false;
    double      n = 0.0;
    std::string s;
    JsonObject  obj;
    JsonArray   arr;
    /// Set when a reader fetched this value through at(); the loader lists
    /// the keys nobody fetched (a typo, or a key a newer build wrote).
    mutable bool touched = false;

    bool has(const char* key) const {
        for (auto& kv : obj) if (kv.first == key) return true;
        return false;
    }
    const JsonValue& at(const char* key) const {
        for (auto& kv : obj) if (kv.first == key) { kv.second.touched = true; return kv.second; }
        static JsonValue null_val;
        return null_val;
    }

    /** True when this is a number the arithmetic below can use. */
    bool isFiniteNumber() const {
        return type == Number && std::isfinite(n);
    }

    /** Saturating, NaN-safe integer view. A bare static_cast<int> of an
     *  out-of-range double is undefined behavior, and the parser can see
     *  1e30 in any integer field. */
    int asInt() const {
        if (!isFiniteNumber()) return 0;
        if (n <= static_cast<double>(INT32_MIN)) return INT32_MIN;
        if (n >= static_cast<double>(INT32_MAX)) return INT32_MAX;
        return static_cast<int>(n);
    }
    float  asFloat()  const { return isFiniteNumber() ? static_cast<float>(n) : 0.f; }
    bool   asBool()   const { return b; }
    const std::string& asStr() const { return s; }
};

class JsonReader {
public:
    /** Parse a JSON document, strictly: the whole input must be exactly one
     *  JSON value (RFC 8259 grammar; a leading UTF-8 byte-order mark is
     *  skipped). Anything else fails, and nothing is guessed or repaired:
     *  a document cut off mid-way, characters after the value, a duplicate
     *  key in one object, a malformed number or string, a trailing comma.
     *  @param ok     Optional: false when the parse failed. The returned
     *                value is then incomplete and must not be trusted.
     *  @param error  Optional: on failure, one sentence naming what is wrong
     *                and where (line, column, byte offset). */
    static JsonValue parse(const std::string& json, bool* ok = nullptr,
                           std::string* error = nullptr) {
        if (error) error->clear();
        if (json.size() > json_limits::MAX_INPUT_BYTES) {
            if (ok) *ok = false;
            if (error) *error = "the document is larger than 4 MiB";
            return JsonValue{};
        }
        JsonReader r(json);
        JsonValue v = r.parseDocument();
        if (ok) *ok = !r.failed_;
        if (error) *error = r.error_;
        return v;
    }

private:
    explicit JsonReader(const std::string& json) : src_(json), pos_(0) {}

    /** Record the first failure, with the position it was found at, and jump
     *  to EOF so every enclosing loop unwinds at once. */
    void fail(const std::string& what) {
        if (failed_) return;
        failed_ = true;
        size_t line = 1, col = 1;
        const size_t at = std::min(pos_, src_.size());
        for (size_t i = 0; i < at; ++i) {
            if (src_[i] == '\n') { ++line; col = 1; } else ++col;
        }
        error_ = what + " at line " + std::to_string(line) + ", column " +
                 std::to_string(col) + " (byte " + std::to_string(at) + ")";
        pos_ = src_.size();
    }

    static std::string describe(char c) {
        const unsigned char u = static_cast<unsigned char>(c);
        if (u >= 0x20 && u < 0x7f) return std::string("'") + c + "'";
        char buf[16];
        std::snprintf(buf, sizeof(buf), "byte 0x%02X", u);
        return buf;
    }

    /** Failure for "something else was expected here". At end of input the
     *  document stops short, which is what a cut-off file looks like. */
    void unexpected(const char* expected) {
        if (failed_) return;
        if (pos_ >= src_.size())
            fail(std::string("the document ends where ") + expected +
                 " is expected (the file is cut off)");
        else
            fail(std::string("expected ") + expected + " but found " +
                 describe(src_[pos_]));
    }

    void skipWS() {
        while (pos_ < src_.size() &&
               (src_[pos_] == ' ' || src_[pos_] == '\t' ||
                src_[pos_] == '\n' || src_[pos_] == '\r'))
            ++pos_;
    }

    /** Skip whitespace; true when the input is used up. */
    bool atEnd() { skipWS(); return pos_ >= src_.size(); }

    JsonValue parseDocument() {
        if (src_.compare(0, 3, "\xEF\xBB\xBF") == 0) pos_ = 3;
        if (atEnd()) { fail("the document is empty"); return JsonValue{}; }
        JsonValue v = parseValue(0);
        if (failed_) return v;
        if (!atEnd()) fail("unexpected characters after the end of the document");
        return v;
    }

    JsonValue parseValue(size_t depth) {
        if (depth > json_limits::MAX_DEPTH) {
            fail("the document nests deeper than " +
                 std::to_string(json_limits::MAX_DEPTH) + " levels");
            return JsonValue{};
        }
        if (atEnd()) { unexpected("a value"); return JsonValue{}; }
        const char c = src_[pos_];
        if (c == '{') return parseObject(depth);
        if (c == '[') return parseArray(depth);
        if (c == '"') return parseString();
        if (c == 't') return parseLiteral("true", JsonValue::Bool, true);
        if (c == 'f') return parseLiteral("false", JsonValue::Bool, false);
        if (c == 'n') return parseLiteral("null", JsonValue::Null, false);
        return parseNumber();
    }

    /** After a member or element: consume ',' (true) or the closing
     *  character (false); anything else fails. */
    bool nextOrClose(char close, bool& closed) {
        closed = false;
        if (atEnd()) { unexpected(close == '}' ? "',' or '}'" : "',' or ']'"); return false; }
        if (src_[pos_] == ',') { ++pos_; return true; }
        if (src_[pos_] == close) { ++pos_; closed = true; return true; }
        unexpected(close == '}' ? "',' or '}'" : "',' or ']'");
        return false;
    }

    JsonValue parseObject(size_t depth) {
        JsonValue v; v.type = JsonValue::Object;
        ++pos_; // '{'
        if (!atEnd() && src_[pos_] == '}') { ++pos_; return v; }
        std::set<std::string> seen;
        while (true) {
            if (atEnd() || src_[pos_] != '"') { unexpected("a quoted key"); return v; }
            const size_t key_pos = pos_;
            JsonValue key = parseString();
            if (failed_) return v;
            if (!seen.insert(key.s).second) {
                pos_ = key_pos;
                fail("duplicate key \"" + key.s + "\"");
                return v;
            }
            if (atEnd() || src_[pos_] != ':') { unexpected("':' after the key"); return v; }
            ++pos_;
            JsonValue val = parseValue(depth + 1);
            if (failed_) return v;
            v.obj.push_back({std::move(key.s), std::move(val)});
            bool closed = false;
            if (!nextOrClose('}', closed) || closed) return v;
        }
    }

    JsonValue parseArray(size_t depth) {
        JsonValue v; v.type = JsonValue::Array;
        ++pos_; // '['
        if (!atEnd() && src_[pos_] == ']') { ++pos_; return v; }
        while (true) {
            JsonValue e = parseValue(depth + 1);
            if (failed_) return v;
            v.arr.push_back(std::move(e));
            bool closed = false;
            if (!nextOrClose(']', closed) || closed) return v;
        }
    }

    static void appendUtf8(std::string& s, uint32_t cp) {
        if (cp < 0x80) s += static_cast<char>(cp);
        else if (cp < 0x800) {
            s += static_cast<char>(0xC0 | (cp >> 6));
            s += static_cast<char>(0x80 | (cp & 0x3F));
        } else if (cp < 0x10000) {
            s += static_cast<char>(0xE0 | (cp >> 12));
            s += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
            s += static_cast<char>(0x80 | (cp & 0x3F));
        } else {
            s += static_cast<char>(0xF0 | (cp >> 18));
            s += static_cast<char>(0x80 | ((cp >> 12) & 0x3F));
            s += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
            s += static_cast<char>(0x80 | (cp & 0x3F));
        }
    }

    /** Four hex digits at pos_; advances past them. */
    bool hex4(uint32_t& out) {
        if (pos_ + 4 > src_.size()) return false;
        uint32_t v = 0;
        for (size_t i = 0; i < 4; ++i) {
            const char c = src_[pos_ + i];
            v <<= 4;
            if (c >= '0' && c <= '9') v |= static_cast<uint32_t>(c - '0');
            else if (c >= 'a' && c <= 'f') v |= static_cast<uint32_t>(c - 'a' + 10);
            else if (c >= 'A' && c <= 'F') v |= static_cast<uint32_t>(c - 'A' + 10);
            else return false;
        }
        pos_ += 4;
        out = v;
        return true;
    }

    JsonValue parseString() {
        JsonValue v; v.type = JsonValue::String;
        ++pos_; // opening '"'
        while (true) {
            if (pos_ >= src_.size()) {
                fail("a string is not closed (the file is cut off)");
                return v;
            }
            const char c = src_[pos_];
            if (c == '"') { ++pos_; return v; }
            if (c != '\\') { v.s += c; ++pos_; continue; }
            ++pos_;
            if (pos_ >= src_.size()) {
                fail("a string ends inside an escape (the file is cut off)");
                return v;
            }
            const char e = src_[pos_++];
            switch (e) {
                case '"':  v.s += '"';  break;
                case '\\': v.s += '\\'; break;
                case '/':  v.s += '/';  break;
                case 'b':  v.s += '\b'; break;
                case 'f':  v.s += '\f'; break;
                case 'n':  v.s += '\n'; break;
                case 'r':  v.s += '\r'; break;
                case 't':  v.s += '\t'; break;
                case 'u': {
                    uint32_t cp = 0;
                    if (!hex4(cp)) { fail("a \\u escape is not four hex digits"); return v; }
                    if (cp >= 0xD800 && cp <= 0xDBFF) {
                        uint32_t lo = 0;
                        if (pos_ + 1 < src_.size() && src_[pos_] == '\\' &&
                            src_[pos_ + 1] == 'u') {
                            pos_ += 2;
                            if (!hex4(lo) || lo < 0xDC00 || lo > 0xDFFF) {
                                fail("a \\u surrogate pair is malformed");
                                return v;
                            }
                            cp = 0x10000 + ((cp - 0xD800) << 10) + (lo - 0xDC00);
                        } else {
                            fail("a \\u high surrogate has no low surrogate");
                            return v;
                        }
                    } else if (cp >= 0xDC00 && cp <= 0xDFFF) {
                        fail("a \\u low surrogate stands alone");
                        return v;
                    }
                    appendUtf8(v.s, cp);
                    break;
                }
                default:
                    --pos_;
                    fail(std::string("unknown escape \\") + e);
                    return v;
            }
        }
    }

    JsonValue parseNumber() {
        JsonValue v; v.type = JsonValue::Number;
        const size_t start = pos_;
        auto digit = [&](size_t i) {
            return i < src_.size() && src_[i] >= '0' && src_[i] <= '9';
        };
        size_t p = pos_;
        if (p < src_.size() && src_[p] == '-') ++p;
        if (!digit(p)) { pos_ = p; unexpected("a value"); return v; }
        if (src_[p] == '0') {
            ++p;
            if (digit(p)) { pos_ = p; fail("a number has a leading zero"); return v; }
        } else {
            while (digit(p)) ++p;
        }
        if (p < src_.size() && src_[p] == '.') {
            ++p;
            if (!digit(p)) { pos_ = p; fail("a number has no digit after the decimal point"); return v; }
            while (digit(p)) ++p;
        }
        if (p < src_.size() && (src_[p] == 'e' || src_[p] == 'E')) {
            ++p;
            if (p < src_.size() && (src_[p] == '+' || src_[p] == '-')) ++p;
            if (!digit(p)) { pos_ = p; fail("a number has no digit in its exponent"); return v; }
            while (digit(p)) ++p;
        }
        const std::string tok = src_.substr(start, p - start);
        const double d = std::strtod(tok.c_str(), nullptr);
        if (!std::isfinite(d)) {
            fail("the number " + tok + " is out of range");
            return v;
        }
        pos_ = p;
        v.n = d;
        return v;
    }

    JsonValue parseLiteral(const char* word, JsonValue::Type t, bool b) {
        JsonValue v; v.type = t; v.b = b;
        const size_t n = std::strlen(word);
        if (src_.compare(pos_, n, word) != 0) {
            fail(std::string("expected a value but found ") + describe(src_[pos_]));
            return v;
        }
        pos_ += n;
        return v;
    }

    const std::string& src_;
    size_t pos_;
    bool   failed_ = false;
    std::string error_;
};

// =========================================================================
// Serialization helpers
// =========================================================================

inline const char* modulationToStr(Modulation m) {
    switch (m) {
        case Modulation::BPSK:    return "BPSK";
        case Modulation::QPSK:    return "QPSK";
        case Modulation::QAM16:   return "QAM16";
        case Modulation::QAM64:   return "QAM64";
        case Modulation::QAM256:  return "QAM256";
        case Modulation::QAM1024: return "QAM1024";
        case Modulation::QAM4096: return "QAM4096";
        default: return "QPSK";
    }
}

inline bool strToModulationChecked(const std::string& s, Modulation& out) {
    if (s == "BPSK")    { out = Modulation::BPSK;    return true; }
    if (s == "QPSK")    { out = Modulation::QPSK;    return true; }
    if (s == "QAM16")   { out = Modulation::QAM16;   return true; }
    if (s == "QAM64")   { out = Modulation::QAM64;   return true; }
    if (s == "QAM256")  { out = Modulation::QAM256;  return true; }
    if (s == "QAM1024") { out = Modulation::QAM1024; return true; }
    if (s == "QAM4096") { out = Modulation::QAM4096; return true; }
    return false;
}

inline Modulation strToModulation(const std::string& s) {
    Modulation m = Modulation::QPSK;
    strToModulationChecked(s, m);
    return m;
}

inline const char* fecRateToStr(FECRate r) {
    switch (r) {
        case FECRate::Rate_1_4:  return "1/4";
        case FECRate::Rate_1_3:  return "1/3";
        case FECRate::Rate_2_5:  return "2/5";
        case FECRate::Rate_1_2:  return "1/2";
        case FECRate::Rate_3_5:  return "3/5";
        case FECRate::Rate_2_3:  return "2/3";
        case FECRate::Rate_3_4:  return "3/4";
        case FECRate::Rate_4_5:  return "4/5";
        case FECRate::Rate_5_6:  return "5/6";
        case FECRate::Rate_8_9:  return "8/9";
        case FECRate::Rate_9_10: return "9/10";
        case FECRate::None:      return "none";
        default: return "1/2";
    }
}

inline bool strToFECRateChecked(const std::string& s, FECRate& out) {
    if (s == "1/4")  { out = FECRate::Rate_1_4;  return true; }
    if (s == "1/3")  { out = FECRate::Rate_1_3;  return true; }
    if (s == "2/5")  { out = FECRate::Rate_2_5;  return true; }
    if (s == "1/2")  { out = FECRate::Rate_1_2;  return true; }
    if (s == "3/5")  { out = FECRate::Rate_3_5;  return true; }
    if (s == "2/3")  { out = FECRate::Rate_2_3;  return true; }
    if (s == "3/4")  { out = FECRate::Rate_3_4;  return true; }
    if (s == "4/5")  { out = FECRate::Rate_4_5;  return true; }
    if (s == "5/6")  { out = FECRate::Rate_5_6;  return true; }
    if (s == "8/9")  { out = FECRate::Rate_8_9;  return true; }
    if (s == "9/10") { out = FECRate::Rate_9_10; return true; }
    // "none" parses, but validateParams() rejects it: there is no uncoded
    // transport, the LDPC layer silently falls back to 1/2, and the 4-bit
    // PLS/frame-header fields cannot carry the value 255 at all.
    if (s == "none") { out = FECRate::None;      return true; }
    return false;
}

inline FECRate strToFECRate(const std::string& s) {
    FECRate r = FECRate::Rate_1_2;
    strToFECRateChecked(s, r);
    return r;
}

/** True for the 11 rates that have an LDPC H matrix and a wire code. */
inline bool isCodedFECRate(FECRate r) {
    const uint8_t v = static_cast<uint8_t>(r);
    return v <= static_cast<uint8_t>(FECRate::Rate_9_10);
}

inline const char* cpToStr(CyclicPrefix cp) {
    switch (cp) {
        case CyclicPrefix::CP_1_4:  return "1/4";
        case CyclicPrefix::CP_1_8:  return "1/8";
        case CyclicPrefix::CP_1_16: return "1/16";
        case CyclicPrefix::CP_1_32: return "1/32";
        default: return "1/8";
    }
}

inline bool strToCPChecked(const std::string& s, CyclicPrefix& out) {
    if (s == "1/4")  { out = CyclicPrefix::CP_1_4;  return true; }
    if (s == "1/8")  { out = CyclicPrefix::CP_1_8;  return true; }
    if (s == "1/16") { out = CyclicPrefix::CP_1_16; return true; }
    if (s == "1/32") { out = CyclicPrefix::CP_1_32; return true; }
    return false;
}

inline CyclicPrefix strToCP(const std::string& s) {
    CyclicPrefix cp = CyclicPrefix::CP_1_8;
    strToCPChecked(s, cp);
    return cp;
}

inline const char* streamSourceToStr(StreamAudioSource s) {
    switch (s) {
        case StreamAudioSource::TestTone:   return "tone";
        case StreamAudioSource::Silence:    return "silence";
        case StreamAudioSource::Microphone: return "mic";
        case StreamAudioSource::File:       return "file";
    }
    return "tone";
}

inline bool strToStreamSourceChecked(const std::string& s, StreamAudioSource& out) {
    if (s == "tone")    { out = StreamAudioSource::TestTone;   return true; }
    if (s == "silence") { out = StreamAudioSource::Silence;    return true; }
    if (s == "mic")     { out = StreamAudioSource::Microphone; return true; }
    if (s == "file")    { out = StreamAudioSource::File;       return true; }
    return false;
}

inline StreamAudioSource strToStreamSource(const std::string& s) {
    StreamAudioSource src = StreamAudioSource::TestTone;
    strToStreamSourceChecked(s, src);
    return src;
}

// =========================================================================
// Supported hardware/waveform value sets
// =========================================================================

/** Sample rates the audio front end and the TX panel actually offer. A
 *  config carrying anything else cannot be applied by the UI, and the
 *  spinbox/combo would silently snap it anyway — so snap it here, once,
 *  and say so. */
inline const std::array<uint32_t, 5>& supportedSampleRates() {
    static const std::array<uint32_t, 5> rates{
        48000u, 96000u, 192000u, 384000u, 768000u};
    return rates;
}

inline bool isSupportedSampleRate(uint32_t sr) {
    for (uint32_t r : supportedSampleRates()) if (r == sr) return true;
    return false;
}

/** Nearest supported rate (ties go to the lower rate). */
inline uint32_t nearestSupportedSampleRate(uint32_t sr) {
    uint32_t best = supportedSampleRates()[0];
    uint64_t best_d = UINT64_MAX;
    for (uint32_t r : supportedSampleRates()) {
        const uint64_t d = (r > sr) ? (r - sr) : (sr - r);
        if (d < best_d) { best_d = d; best = r; }
    }
    return best;
}

/** The supported rates as a sentence fragment: "48000, 96000, ..., or 768000". */
inline std::string supportedSampleRatesText() {
    const auto& r = supportedSampleRates();
    std::string t;
    for (size_t i = 0; i < r.size(); ++i) {
        if (i > 0) t += (i + 1 == r.size()) ? ", or " : ", ";
        t += std::to_string(r[i]);
    }
    return t;
}

/** Opus sample rates. Anything else fails encoder construction. */
inline bool isSupportedOpusRate(uint32_t sr) {
    return sr == 8000u || sr == 12000u || sr == 16000u ||
           sr == 24000u || sr == 48000u;
}

/** Opus frame durations expressible in whole milliseconds. */
inline bool isSupportedOpusFrameMs(uint32_t ms) {
    return ms == 5u || ms == 10u || ms == 20u || ms == 40u || ms == 60u;
}

// =========================================================================
// Checked field readers
//
// Every reader enforces, in order: key present → JSON type matches → value
// finite → value inside the documented range. A field that fails any step
// leaves its destination untouched (i.e. at the default the caller supplied)
// and appends one message to `errors`, so a hand-edited or corrupt config
// degrades field by field instead of building an invalid DSP chain.
// =========================================================================

inline void cfgErr(std::vector<std::string>& errors, const std::string& msg) {
    if (errors.size() < json_limits::MAX_ERRORS) errors.push_back(msg);
}

/** Compact decimal form of a value for a message ("48000", "0.62", "1e+30"). */
inline std::string numToStr(double v) {
    char buf[40];
    std::snprintf(buf, sizeof(buf), "%.10g", v);
    return std::string(buf);
}

inline bool readNumber(const JsonValue& obj, const char* key,
                       double lo, double hi, double& out,
                       const char* ctx, std::vector<std::string>& errors) {
    if (!obj.has(key)) return false;
    const JsonValue& v = obj.at(key);
    if (!v.isFiniteNumber()) {
        cfgErr(errors, std::string(ctx) + key +
               ": not a finite number, keeping the current value");
        return false;
    }
    if (!(v.n >= lo && v.n <= hi)) {
        cfgErr(errors, std::string(ctx) + key + ": " + numToStr(v.n) +
               " is outside [" + numToStr(lo) + ", " + numToStr(hi) +
               "], keeping the current value");
        return false;
    }
    out = v.n;
    return true;
}

/** Integer field. The value must be a whole number (48000.0 is one) inside
 *  [lo, hi] and inside the range of T. A fraction, a value outside that range,
 *  or something that is not a number refuses the file with a sentence naming
 *  the key and the range (isRefusal knows the wording). This is the one place
 *  an integer is read, so the stored value is always what the file holds. */
template <typename T>
inline void readInt(const JsonValue& obj, const char* key,
                    double lo, double hi, T& dst,
                    const char* ctx, std::vector<std::string>& errors) {
    if (!obj.has(key)) return;
    const JsonValue& v = obj.at(key);
    const double a = std::max(lo, static_cast<double>(std::numeric_limits<T>::lowest()));
    const double b = std::min(hi, static_cast<double>(std::numeric_limits<T>::max()));
    if (!v.isFiniteNumber() || v.n != std::floor(v.n) || !(v.n >= a && v.n <= b)) {
        cfgErr(errors, std::string(ctx) + key + ": must be a whole number from " +
               numToStr(a) + " to " + numToStr(b) + " (the file has " +
               (v.isFiniteNumber() ? numToStr(v.n) : std::string("a value that is not a number")) +
               ")");
        return;
    }
    dst = static_cast<T>(v.n);
}

/** Floating-point field. */
template <typename T>
inline void readFloat(const JsonValue& obj, const char* key,
                      double lo, double hi, T& dst,
                      const char* ctx, std::vector<std::string>& errors) {
    double d = 0.0;
    if (readNumber(obj, key, lo, hi, d, ctx, errors))
        dst = static_cast<T>(d);
}

/** A number that is clamped into [lo, hi] with a note rather than ignored:
 *  the keys a person edits by hand to wire a station. A value of the wrong
 *  type is a refusal (the same message readNumber gives). */
inline void readClamped(const JsonValue& obj, const char* key, double lo, double hi,
                        double& dst, const char* ctx, std::vector<std::string>& errors) {
    double d = 0.0;
    constexpr double kWide = std::numeric_limits<double>::max();
    if (!readNumber(obj, key, -kWide, kWide, d, ctx, errors)) return;
    const double c = d < lo ? lo : (d > hi ? hi : d);
    if (c != d)
        cfgErr(errors, std::string(ctx) + key + ": " + numToStr(d) + " is outside [" +
               numToStr(lo) + ", " + numToStr(hi) + "], using " + numToStr(c));
    dst = c;
}

inline void readBool(const JsonValue& obj, const char* key, bool& dst,
                     const char* ctx, std::vector<std::string>& errors) {
    if (!obj.has(key)) return;
    const JsonValue& v = obj.at(key);
    if (v.type != JsonValue::Bool) {
        cfgErr(errors, std::string(ctx) + key +
               ": not a boolean, keeping the current value");
        return;
    }
    dst = v.b;
}

inline void readCharArray(const JsonValue& obj, const char* key,
                          char* dst, size_t cap,
                          const char* ctx, std::vector<std::string>& errors) {
    if (!obj.has(key) || cap == 0) return;
    const JsonValue& v = obj.at(key);
    if (v.type != JsonValue::String) {
        cfgErr(errors, std::string(ctx) + key +
               ": not a string, keeping the current value");
        return;
    }
    if (v.s.size() >= cap) {
        cfgErr(errors, std::string(ctx) + key + ": truncated to " +
               std::to_string(cap - 1) + " characters");
    }
    std::strncpy(dst, v.s.c_str(), cap - 1);
    dst[cap - 1] = '\0';
}

/** A list of stream numbers below `count`, as one bit each. */
inline void readStreamSet(const JsonValue& obj, const char* key, size_t count, uint32_t& dst,
                          const char* ctx, std::vector<std::string>& errors) {
    if (!obj.has(key)) return;
    const std::string what = std::string(ctx) + key;
    const JsonValue& list = obj.at(key);
    if (list.type != JsonValue::Array) {
        cfgErr(errors, what + ": not an array — expected a list of stream numbers");
        return;
    }
    uint32_t set = 0;
    for (const JsonValue& v : list.arr) {
        if (v.type != JsonValue::Number || !(v.n >= 0.0) || !(v.n < static_cast<double>(count)) ||
            v.n != std::floor(v.n)) {
            cfgErr(errors, what + ": an entry is not a stream number from 0 to " + std::to_string(count - 1) +
                               " — ignored");
            continue;
        }
        set |= 1u << static_cast<unsigned>(v.n);
    }
    dst = set;
}

/** A name that goes on the air (cleanServiceName). */
inline void readServiceName(const JsonValue& obj, const char* key,
                            char (&dst)[kServiceNameBytes + 1],
                            const char* ctx, std::vector<std::string>& errors) {
    if (!obj.has(key)) return;
    const JsonValue& v = obj.at(key);
    if (v.type != JsonValue::String) {
        cfgErr(errors, std::string(ctx) + key +
               ": not a string — keeping the current value");
        return;
    }
    const std::string name = cleanServiceName(v.s);
    if (name != v.s)
        cfgErr(errors, std::string(ctx) + key + ": cannot go on the air as it is — "
               "shortened to \"" + name + "\"");
    std::memcpy(dst, name.c_str(), name.size() + 1);
}

// =========================================================================
// Validation — one clamp path for the live params AND every preset slot
// =========================================================================

/** What a carrier without a band plan has to leave between its band and 0 Hz
 *  (`low_hz`) and half the device rate (`high_hz`): the receiver's pull-in
 *  range (withReceiverPullIn), and more for a dense `mode` (-1 = none, or a
 *  ladder that steps down by itself). Measured through both converters at
 *  48 kHz, FFT 128 to 512: with less than 0.2 subcarrier spacings beyond the
 *  range at 0 Hz, or 1.2 at half the device rate, 64-QAM 2/3 (15.9 dB) and
 *  denser lose codewords to the mirror image (EVM near -24 dB), while 64-QAM
 *  1/2 (13.1 dB) and more robust modes decode up to the fold. */
struct UnplannedEdgeRoom {
    double low_hz = 0.0, high_hz = 0.0;
    bool dense = false;
};
inline UnplannedEdgeRoom unplannedEdgeRoom(const OFDMParams& o, int mode) {
    UnplannedEdgeRoom r;
    if (o.symbolLength() == 0 || o.fft_size == 0) return r;
    const double range = static_cast<double>(o.sample_rate) /
                         (2.0 * static_cast<double>(o.symbolLength()));
    r.dense = mode >= 0 && linkModeRequiredEsN0DbByIndex(mode) > 15.0;
    const double spacing = o.subcarrierSpacing();
    r.low_hz  = range + (r.dense ? 0.15 * spacing : 0.0);
    r.high_hz = range + (r.dense ? 1.15 * spacing : 0.0);
    return r;
}

/**
 * Clamp one (OFDM, frame, modem) parameter set into the ranges the DSP
 * chain can actually build, appending one message per changed field.
 *
 * @param ctx     Prefix for the messages, e.g. "" or "preset 3 ".
 * @return true when it appended no message, i.e. nothing had to be changed.
 *
 * This is the single source of truth for config validity. It runs over the
 * live params and over every valid preset slot: before, only the live set
 * was clamped, so a preset holding pilot_spacing=0 loaded cleanly and then
 * killed the process with an integer divide-by-zero the moment the user
 * recalled it.
 *
 * @param plan_numerology  The carrier's numerology (FFT size, OFDM rate,
 *     pilots, guards, run list) and center were derived from a band plan, so
 *     they are not checked or repaired here: the plan owns them. The user-level
 *     fields and the modem's own fields are still checked.
 */
inline bool validateParams(OFDMParams& o, FrameParams& f, ModemConfig& m,
                           const char* ctx, std::vector<std::string>& errors,
                           bool plan_numerology = false) {
    const size_t n_before = errors.size();
    auto note = [&](const std::string& msg) { cfgErr(errors, std::string(ctx) + msg); };

    // ---- FFT size: supported powers of two only ----
    if (!plan_numerology &&
        (o.fft_size < constants::MIN_FFT_SIZE ||
         o.fft_size > constants::MAX_FFT_SIZE ||
         popcount32(o.fft_size) != 1)) {
        note("fft_size " + std::to_string(o.fft_size) +
             " is not a supported power of two in [" +
             std::to_string(constants::MIN_FFT_SIZE) + ", " +
             std::to_string(constants::MAX_FFT_SIZE) + "], using 256");
        o.fft_size = 256;
    }

    // ---- Sample rates ----
    // The device rate is one of the set the front end offers. A carrier's
    // OFDM rate is not held to that set: the converter reaches any OFDM rate
    // up to 64 times the device rate, and carriersProblem() asks the
    // converter's own rule (planRateFactor) of every carrier at load and at
    // save, which is the rule the engine applies at start. Only 0 is not a rate.
    if (!plan_numerology && o.sample_rate == 0) {
        const uint32_t snapped = nearestSupportedSampleRate(o.sample_rate);
        note("ofdm sample_rate " + std::to_string(o.sample_rate) +
             " Hz is not a rate, using " +
             std::to_string(snapped) + " Hz");
        o.sample_rate = snapped;
    }
    if (m.sample_rate == 0) {
        m.sample_rate = nearestSupportedSampleRate(o.sample_rate);
    } else if (!isSupportedSampleRate(m.sample_rate)) {
        const uint32_t snapped = nearestSupportedSampleRate(m.sample_rate);
        note("modem sample_rate " + std::to_string(m.sample_rate) +
             " Hz is not a supported rate, using " +
             std::to_string(snapped) + " Hz");
        m.sample_rate = snapped;
    }
    for (uint32_t* rate : {&m.ofdm_sample_rate, &m.tx_sample_rate, &m.rx_sample_rate}) {
        if (*rate != 0 && !isSupportedSampleRate(*rate)) {
            const uint32_t snapped = nearestSupportedSampleRate(*rate);
            note("resampler rate " + std::to_string(*rate) +
                 " Hz is not a supported rate, using " +
                 std::to_string(snapped) + " Hz");
            *rate = snapped;
        }
    }

    // ---- Pilot spacing: 2..64 ----
    // 0 is an integer divide-by-zero in computeAllocation() and 1 makes
    // every active carrier a pilot and leaves zero data carriers; the
    // allocation now throws for both. Above 64 the pilot grid is too sparse
    // for the per-run channel interpolation to follow any real channel (and
    // a run shorter than the spacing is pilots at both ends and nothing
    // between), so the range the DSP is built for is enforced here for the
    // live params and every preset alike.
    if (plan_numerology) {
        // the plan chose the pilot spacing
    } else if (o.pilot_spacing < 2) {
        note("pilot_spacing " + std::to_string(o.pilot_spacing) +
             " leaves no data carriers, using 2");
        o.pilot_spacing = 2;
    } else if (o.pilot_spacing > 64) {
        note("pilot_spacing " + std::to_string(o.pilot_spacing) +
             " is wider than 64 carriers, using 64");
        o.pilot_spacing = 64;
    }

    // ---- Preamble interval ----
    if (f.preamble_interval == 0 || f.preamble_interval > 65535u) {
        note("preamble_interval " + std::to_string(f.preamble_interval) +
             " is outside [1, 65535], using 50");
        f.preamble_interval = 50;
    }

    // ---- Guard bands ----
    if (!plan_numerology && o.guard_left >= o.fft_size / 2) {
        note("guard_left " + std::to_string(o.guard_left) +
             " leaves no carriers, using auto (0)");
        o.guard_left = 0;
    }
    if (!plan_numerology && o.guard_right >= o.fft_size / 2) {
        note("guard_right " + std::to_string(o.guard_right) +
             " leaves no carriers, using auto (0)");
        o.guard_right = 0;
    }

    // ---- OFDM floats ----
    if (!plan_numerology && !(o.pilot_boost_db >= -6.f && o.pilot_boost_db <= 12.f)) {
        note("pilot_boost is outside [-6, 12] dB, using 3 dB");
        o.pilot_boost_db = 3.f;   // pow(10, boost/20) feeds the pilot amplitude
    }
    if (!(o.cp_window_taper_pct >= 0.f && o.cp_window_taper_pct <= 25.f)) {
        note("cp_window_pct is outside [0, 25], using 0 (rectangular CP)");
        o.cp_window_taper_pct = 0.f;
    }
    if (!(o.papr_reserve_fraction >= 0.f && o.papr_reserve_fraction <= 0.5f)) {
        note("papr_reserve is outside [0, 0.5], using 0 (off)");
        o.papr_reserve_fraction = 0.f;
    }

    // ---- FEC rate ----
    // FECRate::None (255) is not transportable: packRaw masks the field to
    // 4 bits so it goes on the wire as 15 and every PLS block then fails to
    // unpack, while the LDPC layer quietly encodes at 1/2. There is no
    // uncoded transport, so reject the value here rather than transmitting
    // at an unsignaled rate.
    if (!isCodedFECRate(f.fec_rate)) {
        note("fec_rate 'none' is not supported (there is no uncoded "
             "transport, and the 4-bit PLS/header field cannot carry it)"
             ", using 1/2");
        f.fec_rate = FECRate::Rate_1_2;
    }

    // ---- Passband geometry ----
    // The signal occupies [fc + low, fc + high] (the run list's outer edges,
    // see occupiedBandEdgesHz) and both edges must sit strictly inside
    // (0, Nyquist), or the SoundcardModem constructor throws and the app is
    // left with a dead engine from one hand-edited value. A planned carrier
    // was already checked against the device by derivePlan.
    if (plan_numerology) {
        if (!(m.signal_bw >= 0.f)) {
            note("signal_bw is not a valid bandwidth, using auto (0)");
            m.signal_bw = 0.f;
        }
    } else {
        const float nyq = static_cast<float>(m.sample_rate) / 2.f;
        if (!(m.center_freq > 0.f && m.center_freq < nyq)) {
            note("center_freq is outside (0, Nyquist), using " +
                 std::to_string(static_cast<int>(nyq * 0.5f)) + " Hz");
            m.center_freq = nyq * 0.5f;
        }
        // The band edges must sit strictly inside (0, Nyquist); 0.98 keeps
        // a sliver of margin from DC and Nyquist for the converter filters'
        // transition bands, which now sit just outside the occupied band.
        // The room unplannedCarrierPlan asks (unplannedEdgeRoom) has to fit
        // there too, and it can be the wider of the two margins.
        const UnplannedEdgeRoom edge =
            unplannedEdgeRoom(o, linkModeOf(o, f));
        auto maxBwAround = [&](float fc) {
            const float room = std::min(fc, nyq - fc);
            const float clear = std::min(fc - static_cast<float>(edge.low_hz),
                                         nyq - fc - static_cast<float>(edge.high_hz));
            const float bw = 2.f * room * 0.98f;
            return clear > 0.f ? std::min(bw, 2.f * clear) : bw;
        };
        auto fitsAround = [&](float fc, const BandEdges& e) {
            const double lo = static_cast<double>(fc);
            const double hi = static_cast<double>(nyq - fc);
            return -e.low_hz <= std::min(0.98 * lo, lo - edge.low_hz) &&
                   e.high_hz <= std::min(0.98 * hi, hi - edge.high_hz);
        };
        if (!(m.signal_bw >= 0.f)) {
            note("signal_bw is not a valid bandwidth, using auto (0)");
            m.signal_bw = 0.f;
        }
        // "Auto" (0) is autoSignalBandwidthHz, the one rule the engine, the
        // GUI, and the command-line tools share. It is resolved here so the
        // stored configuration carries the value the modem will use.
        const bool was_auto = (m.signal_bw == 0.f);
        const float bw_asked = m.signal_bw;
        const float center_asked = m.center_freq;
        // The band must sit in the passband around the center, and what the
        // modem places is the band the CARRIERS occupy, which can be wider
        // than signal_bw: the allocation keeps a minimum carrier count (15 at
        // FFT 64 is 11 250 Hz at 48 kHz whatever signal_bw says), and the
        // SoundcardModem constructor rejects carriers that would fold through
        // DC or Nyquist. So the width is limited around the center, and when
        // the occupied band still does not fit, the center moves to put the
        // band's midpoint (the edges need not be symmetric: a run list can be
        // one-sided) in the middle of the passband. Moving the center changes
        // how wide a band fits, so the two steps repeat until neither moves
        // anything. The state that comes out is then a fixed point of this
        // code: loading it again changes nothing. A pair that never settles is
        // refused.
        float occ = 0.f;
        bool settled = false;
        for (int pass = 0; pass < 64 && !settled; ++pass) {
            const float center_before = m.center_freq;
            const float bw_before = m.signal_bw;
            if (was_auto)   // Automatic follows the center it is resolved at.
                m.signal_bw = autoSignalBandwidthHz(m.sample_rate, m.center_freq);
            m.signal_bw = std::min(m.signal_bw, maxBwAround(m.center_freq));
            OFDMParams probe = o;
            probe.target_bw_hz = m.signal_bw;
            const BandEdges e = occupiedBandEdgesHz(probe);
            occ = static_cast<float>(e.high_hz - e.low_hz);
            if (!fitsAround(m.center_freq, e))
                m.center_freq = nyq * 0.5f - static_cast<float>(0.5 * (e.low_hz + e.high_hz));
            settled = (m.center_freq == center_before && m.signal_bw == bw_before);
        }
        if (!settled) {
            note("center_freq: cannot be placed in the passband with this signal_bw, "
                 "FFT size, and guards; change one of them");
        }
        if (!was_auto && m.signal_bw < bw_asked)
            note("signal_bw exceeds the passband around center_freq, using " +
                 std::to_string(static_cast<int>(m.signal_bw)) + " Hz");
        if (m.center_freq != center_asked)
            note("the allocation occupies " + std::to_string(static_cast<int>(occ)) +
                 " Hz, which does not fit around center_freq " +
                 std::to_string(static_cast<int>(center_asked)) +
                 " Hz, centering the band at " +
                 std::to_string(static_cast<int>(m.center_freq)) + " Hz");
    }
    // The allocation's guard calculation is driven by target_bw_hz; the
    // engine mirrors signal_bw into it on every sync, so keep the two
    // consistent in the stored config as well.
    o.target_bw_hz = m.signal_bw;

    // ---- FIR tap counts ----
    // A negative JSON value cast through size_t is ~1.8e19 and the filter
    // designer would try to allocate it. 0 is the automatic design
    // (planConverterFilters), which is also the default, so an out-of-range
    // value falls back to it rather than to a forced length.
    if (m.lpf_taps > converter_filter::kMaxForcedTaps) {
        note("lpf_taps exceeds " +
             std::to_string(converter_filter::kMaxForcedTaps) +
             ", using automatic (0)");
        m.lpf_taps = 0;
    }
    if (m.tx_lpf_taps > converter_filter::kMaxForcedTaps) {
        note("tx_lpf_taps exceeds " +
             std::to_string(converter_filter::kMaxForcedTaps) +
             ", using automatic (0)");
        m.tx_lpf_taps = 0;
    }

    // ---- Gains, AGC, squelch, DC blocker ----
    auto clampF = [&](float& v, float lo, float hi, float dflt, const char* name) {
        if (!(v >= lo && v <= hi)) {                    // also rejects NaN
            note(std::string(name) + " is outside [" +
                 numToStr(static_cast<double>(lo)) + ", " +
                 numToStr(static_cast<double>(hi)) + "], using " +
                 numToStr(static_cast<double>(dflt)));
            v = dflt;
        }
    };
    clampF(m.rx_gain_db,                     -40.f,  60.f,   0.f,   "rx_gain_db");
    clampF(m.agc.target_rms,                 0.01f,  1.0f,   0.25f, "agc_target_rms");
    clampF(m.agc.attack_ms,                  0.1f,   500.f,  5.0f,  "agc_attack_ms");
    clampF(m.agc.release_ms,                 1.f,    5000.f, 50.0f, "agc_release_ms");
    clampF(m.agc.max_gain,                   0.f,    90.f,   60.0f, "agc_max_gain");
    clampF(m.agc.max_step_db,                0.01f,  6.f,    0.5f,  "agc_max_step_db");
    if (m.agc.block_size > 65536u) {
        note("agc_block_size exceeds 65536 samples, using one OFDM symbol (0)");
        m.agc.block_size = 0;
    }
    clampF(m.squelch.open_threshold_db,      -120.f, 0.f,    -50.f, "squelch_open_db");
    clampF(m.squelch.close_threshold_db,     -120.f, 0.f,    -55.f, "squelch_close_db");
    clampF(m.dc_blocker_cutoff_hz,           0.1f,   500.f,  5.0f,  "dc_blocker_cutoff_hz");

    return errors.size() == n_before;
}

/** Validate one stream configuration. */
inline bool validateStreamConfig(StreamConfig& sc, const char* ctx,
                                 std::vector<std::string>& errors) {
    const size_t n_before = errors.size();
    auto note = [&](const std::string& msg) { cfgErr(errors, std::string(ctx) + msg); };

    if (sc.bitrate_bps < 6000u || sc.bitrate_bps > 510000u) {
        note("bitrate_bps is outside the Opus range [6000, 510000], using 24000");
        sc.bitrate_bps = 24000u;
    }
    if (!(sc.weight > 0.f && sc.weight <= 100.f)) {
        note("weight is outside (0, 100], using 1");
        sc.weight = 1.f;
    }
    if (sc.channels != 1 && sc.channels != 2) {
        note("channels must be 1 or 2, using 1");
        sc.channels = 1;
    }
    if (!isSupportedOpusFrameMs(sc.frame_ms)) {
        note("frame_ms must be one of 5/10/20/40/60, using 20");
        sc.frame_ms = 20u;
    }
    if (!isSupportedOpusRate(sc.sample_rate)) {
        note("sample_rate must be an Opus rate (8/12/16/24/48 kHz), using 48000");
        sc.sample_rate = 48000u;
    }
    const int app = static_cast<int>(sc.app);
    if (app < 0 || app > 2) {
        note("app is not a known Opus application, using Audio");
        sc.app = OpusApplication::Audio;
    }
    if (!(sc.tone_freq_hz >= 1.f && sc.tone_freq_hz <=
          static_cast<float>(sc.sample_rate) / 2.f)) {
        note("tone_freq_hz is outside (0, Nyquist], using 1000 Hz");
        sc.tone_freq_hz = 1000.f;
    }
    if (!(sc.tone_amplitude >= 0.f && sc.tone_amplitude <= 1.f)) {
        note("tone_amplitude is outside [0, 1], using 0.5");
        sc.tone_amplitude = 0.5f;
    }
    if (sc.opus_dred_frames < 0 || sc.opus_dred_frames > 104) {
        note("opus_dred_frames is outside [0, 104], using 0");
        sc.opus_dred_frames = 0;
    }
    if (sc.input_device < -1) {
        note("input_device is invalid, using the system default (-1)");
        sc.input_device = -1;
    }
    return errors.size() == n_before;
}

/**
 * Validate a whole AppState: live params, every valid preset slot, the
 * stream table, and the panel-input blocks. Returns true when nothing had
 * to be changed; `errors` lists every field that was.
 */
inline bool validateAppState(AppState& state, std::vector<std::string>& errors) {
    const size_t n_before = errors.size();

    validateParams(state.ofdm, state.frame, state.modem, "", errors,
                   state.plan1.has_value());

    // Carrier 2: the same checks, against a modem whose center and bandwidth
    // are the carrier's own.
    if (state.carrier2.enabled) {
        CarrierState& c = state.carrier2;
        ModemConfig tmp = state.modem;
        tmp.center_freq = static_cast<float>(c.center_hz);
        tmp.signal_bw   = c.ofdm.target_bw_hz;
        validateParams(c.ofdm, c.frame, tmp, "carrier 2 ", errors, c.plan.has_value());
        if (!c.plan.has_value()) {
            c.center_hz = static_cast<double>(tmp.center_freq);
            c.ofdm.target_bw_hz = tmp.signal_bw;
        }
        if ((c.stream_mask >> MAX_STREAMS) != 0) {
            cfgErr(errors, "carrier 2 claims a stream that does not exist, dropped");
            c.stream_mask &= (1u << MAX_STREAMS) - 1u;
        }
    }

    for (size_t i = 0; i < NUM_PRESETS; ++i) {
        if (!state.presets[i].valid) continue;   // empty slot: never applied
        const std::string ctx = "preset " + std::to_string(i) + " ";
        validateParams(state.presets[i].ofdm, state.presets[i].frame,
                       state.presets[i].modem, ctx.c_str(), errors);
    }

    for (size_t i = 0; i < MAX_STREAMS; ++i) {
        const std::string ctx = "stream " + std::to_string(i) + " ";
        validateStreamConfig(state.stream_configs[i], ctx.c_str(), errors);
    }

    if (state.active_preset_slot < -1 ||
        state.active_preset_slot >= static_cast<int>(NUM_PRESETS)) {
        cfgErr(errors, "active_preset is out of range, using custom (-1)");
        state.active_preset_slot = -1;
    }

    // TX output gain.
    if (!(state.tx_gain_db >= -60.f && state.tx_gain_db <= 20.f)) {
        cfgErr(errors, "tx_gain_db is outside [-60, 20] dB, using 0");
        state.tx_gain_db = 0.f;
    }

    // Link-budget terrain index selects one of 5 combo entries
    // (FreeSpace..DenseUrban); a stale/corrupt value would crash the combo
    // setCurrentIndex / mis-map the propagation model.
    if (state.link_budget.terrain_idx < 0 || state.link_budget.terrain_idx > 4) {
        cfgErr(errors, "link_budget.terrain_idx is outside [0, 4], using 2");
        state.link_budget.terrain_idx = 2;
    }

    return errors.size() == n_before;
}


namespace detail {

inline const char* routeToStr(CarrierRoute r) {
    return r == CarrierRoute::IQPair ? "iq_pair" : "real_if";
}

inline bool strToRouteChecked(const std::string& s, CarrierRoute& out) {
    if (s == "real_if") { out = CarrierRoute::RealIF; return true; }
    if (s == "iq_pair") { out = CarrierRoute::IQPair; return true; }
    return false;
}

/** The user-level OFDM fields: what the user picks whether or not the
 *  numerology came from a plan. */
inline void writeOFDMUserFields(JsonWriter& w, const OFDMParams& o) {
    w.key("modulation");    w.valueStr(modulationToStr(o.modulation));
    w.key("cyclic_prefix"); w.valueStr(cpToStr(o.cyclic_prefix));
    w.key("cp_window_pct"); w.valueFloat(o.cp_window_taper_pct);
    w.key("papr_reserve");  w.valueFloat(o.papr_reserve_fraction);
}

/** The guard-based numerology fields (a planned carrier derives these). */
inline void writeOFDMNumerologyFields(JsonWriter& w, const OFDMParams& o) {
    w.key("fft_size");      w.valueInt(o.fft_size);
    w.key("pilot_spacing"); w.valueInt(o.pilot_spacing);
    w.key("pilot_boost");   w.valueFloat(o.pilot_boost_db);
    w.key("dc_null");       w.valueBool(o.dc_null);
    w.key("sample_rate");   w.valueInt(o.sample_rate);
    w.key("guard_left");    w.valueInt(o.guard_left);
    w.key("guard_right");   w.valueInt(o.guard_right);
}

/** Write the OFDM parameter fields (a preset's) into the open object. */
inline void writeOFDMFields(JsonWriter& w, const OFDMParams& o) {
    writeOFDMNumerologyFields(w, o);
    writeOFDMUserFields(w, o);
}

/** The words of "preambles", as a file and the tools' --preambles write them. */
inline const char* preamblesToStr(AirPreambles how) {
    return how == AirPreambles::Cadence ? "cadence" : how == AirPreambles::None ? "none" : "beacon";
}

/** False when `s` is none of the three words; `out` is then left as it is. */
inline bool strToPreamblesChecked(const std::string& s, AirPreambles& out) {
    if      (s == "beacon")  out = AirPreambles::Beacon;
    else if (s == "cadence") out = AirPreambles::Cadence;
    else if (s == "none")    out = AirPreambles::None;
    else return false;
    return true;
}

static_assert(FrameParams{}.preambles == kCarrierPreamblesDefault,
              "a file without \"preambles\" gives the link's default");

inline void writeFrameFields(JsonWriter& w, const FrameParams& f) {
    w.key("fec_rate");          w.valueStr(fecRateToStr(f.fec_rate));
    w.key("preamble_interval"); w.valueInt(f.preamble_interval);
    w.key("preambles");         w.valueStr(preamblesToStr(f.preambles));
    // The layered (stereo) mode by what it is made of; absent when there is none.
    const LinkMode* m = f.layered_mode != 0 ? linkMode(f.layered_mode) : nullptr;
    if (m && m->hierarchy != 0) {
        w.key("layers");
        w.beginObject();
        w.key("mid_rate");  w.valueStr(fecRateToStr(linkMode(m->hp_mode)->rate));
        w.key("side_rate"); w.valueStr(fecRateToStr(linkMode(m->lp_mode)->rate));
        w.key("ratio");     w.valueInt(m->hierarchy);
        w.endObject();
    }
}

/** Sample-rate adaptation fields of the modem. */
inline void writeModemResamplerFields(JsonWriter& w, const ModemConfig& m) {
    w.key("enable_resampler");  w.valueBool(m.enable_resampler);
    w.key("ofdm_sample_rate");  w.valueInt(m.ofdm_sample_rate);
    w.key("tx_sample_rate");    w.valueInt(m.tx_sample_rate);
    w.key("rx_sample_rate");    w.valueInt(m.rx_sample_rate);
}

/** The modem fields that are neither the device rates nor the center:
 *  bandwidth, converter filters, DSP toggles, AGC, squelch.
 *
 *  ModemConfig::loopback, complex_loopback, enable_tx_ramp and
 *  tx_ramp_samples are deliberately NOT persisted: AudioEngine::initDSP
 *  sets all four from the selected audio mode on every rebuild, so a
 *  stored value would be misleading, and a stored loopback=true could pin
 *  a restored session away from the radio. */
inline void writeModemRestFields(JsonWriter& w, const ModemConfig& m) {
    w.key("signal_bw");    w.valueFloat(m.signal_bw);
    w.key("lpf_taps");     w.valueInt(static_cast<int64_t>(m.lpf_taps));
    w.key("tx_lpf_taps");  w.valueInt(static_cast<int64_t>(m.tx_lpf_taps));
    // User-settable DSP toggles that previously reset to defaults on load.
    w.key("enable_afc");        w.valueBool(m.enable_afc);
    w.key("enable_rx_squelch"); w.valueBool(m.enable_rx_squelch);
    w.key("enable_dc_blocker"); w.valueBool(m.enable_dc_blocker);
    w.key("enable_iq_balance"); w.valueBool(m.enable_iq_balance);
    w.key("dc_blocker_cutoff_hz"); w.valueFloat(m.dc_blocker_cutoff_hz);
    w.key("rx_gain_db");        w.valueFloat(m.rx_gain_db);
    // AGC + squelch numerics — all Tuning-panel-editable; without these a
    // Save→Load round-trip silently reverted the panel's work.
    w.key("agc_target_rms");    w.valueFloat(m.agc.target_rms);
    w.key("agc_attack_ms");     w.valueFloat(m.agc.attack_ms);
    w.key("agc_release_ms");    w.valueFloat(m.agc.release_ms);
    w.key("agc_max_gain");      w.valueFloat(m.agc.max_gain);
    w.key("agc_max_step_db");   w.valueFloat(m.agc.max_step_db);
    w.key("agc_block_size");    w.valueInt(m.agc.block_size);
    w.key("squelch_open_db");   w.valueFloat(m.squelch.open_threshold_db);
    w.key("squelch_close_db");  w.valueFloat(m.squelch.close_threshold_db);
}

/** Write all modem fields into the currently-open object (a preset's).
 *
 *  @param flat  true for a preset object, where the OFDM and modem fields
 *               share one flat object: "sample_rate" there belongs to the
 *               OFDM block, so the modem's own rate is written under
 *               "modem_sample_rate" and only when it differs. */
inline void writeModemFields(JsonWriter& w, const ModemConfig& m, uint32_t ofdm_rate,
                             bool flat) {
    if (flat) {
        if (m.sample_rate != ofdm_rate) {
            w.key("modem_sample_rate"); w.valueInt(m.sample_rate);
        }
    } else {
        w.key("sample_rate"); w.valueInt(m.sample_rate);
    }
    w.key("center_freq");  w.valueFloat(m.center_freq);
    writeModemRestFields(w, m);
    writeModemResamplerFields(w, m);
}

/** Read an enum written as a string. A value that is not a string, or a
 *  string the parser does not know, is reported (and refused by the loader). */
template <typename E>
inline void readEnum(const JsonValue& obj, const char* key, E& dst,
                     bool (*parse)(const std::string&, E&),
                     const char* ctx, std::vector<std::string>& errors) {
    if (!obj.has(key)) return;
    const JsonValue& v = obj.at(key);
    if (v.type != JsonValue::String) {
        cfgErr(errors, std::string(ctx) + key +
               ": not a string, keeping the current value");
        return;
    }
    E out{};
    if (parse(v.s, out)) dst = out;
    else cfgErr(errors, std::string(ctx) + key + ": unknown value '" + v.s +
                "', keeping the current value");
}

/** The user-level OFDM fields. */
inline void readOFDMUserFields(const JsonValue& v, OFDMParams& o,
                               const char* ctx, std::vector<std::string>& errors) {
    readEnum (v, "modulation",    o.modulation,    strToModulationChecked, ctx, errors);
    readEnum (v, "cyclic_prefix", o.cyclic_prefix, strToCPChecked,         ctx, errors);
    readFloat(v, "cp_window_pct", 0.0, 100.0,  o.cp_window_taper_pct,  ctx, errors);
    readFloat(v, "papr_reserve",  0.0, 1.0,    o.papr_reserve_fraction, ctx, errors);
}

/** The guard-based numerology fields. */
inline void readOFDMNumerologyFields(const JsonValue& v, OFDMParams& o,
                                     const char* ctx, std::vector<std::string>& errors) {
    readInt  (v, "fft_size",      0, 65535, o.fft_size,            ctx, errors);
    readInt  (v, "pilot_spacing", 0, 255,      o.pilot_spacing,        ctx, errors);
    readFloat(v, "pilot_boost",  -60.0, 60.0,  o.pilot_boost_db,       ctx, errors);
    readBool (v, "dc_null",                    o.dc_null,              ctx, errors);
    // Up to what the converter reaches from the fastest device rate; the
    // converter's own rule judges the pair (carriersProblem()).
    readInt  (v, "sample_rate",   0,
              static_cast<double>(channelizer::kMaxUpsampling) *
                  static_cast<double>(supportedSampleRates().back()),
              o.sample_rate, ctx, errors);
    readInt  (v, "guard_left",    0, 65535,    o.guard_left,           ctx, errors);
    readInt  (v, "guard_right",   0, 65535,    o.guard_right,          ctx, errors);
}

/** Read the OFDM parameter fields (a preset's) from `v` (an object). */
inline void readOFDMFields(const JsonValue& v, OFDMParams& o,
                           const char* ctx, std::vector<std::string>& errors) {
    readOFDMNumerologyFields(v, o, ctx, errors);
    readOFDMUserFields(v, o, ctx, errors);
}

/** The optional "layers" object of a carrier or a preset into the layered
 *  mode. Without the object the carrier has none, whatever the field held. A
 *  combination the mode table does not have is refused by name. */
inline void readLayers(const JsonValue& v, FrameParams& f,
                       const char* ctx, std::vector<std::string>& errors) {
    f.layered_mode = 0;
    if (!v.has("layers")) return;
    const JsonValue& lv = v.at("layers");
    if (lv.type != JsonValue::Object) {
        cfgErr(errors, std::string(ctx) + "layers: not an object");
        return;
    }
    const std::string path = std::string(ctx) + "layers ";
    bool complete = true;
    for (const char* key : {"mid_rate", "side_rate", "ratio"}) {
        if (!lv.has(key)) {
            cfgErr(errors, path + key + ": missing");
            complete = false;
        }
    }
    const size_t before = errors.size();
    FECRate mid = FECRate::Rate_1_2, side = FECRate::Rate_1_2;
    int ratio = 2;
    readEnum(lv, "mid_rate",  mid,  strToFECRateChecked, path.c_str(), errors);
    readEnum(lv, "side_rate", side, strToFECRateChecked, path.c_str(), errors);
    readInt(lv, "ratio", 1, 2, ratio, path.c_str(), errors);
    if (!complete || errors.size() != before) return;
    const int mode = linkModeForLayers(mid, side, ratio);
    if (mode < 0) {
        cfgErr(errors, std::string(ctx) + "layers: not allowed (there is no stereo mode with Mid " +
                       fecRateToStr(mid) + ", Side " + fecRateToStr(side) + ", and ratio " +
                       std::to_string(ratio) + ")");
        return;
    }
    f.layered_mode = static_cast<uint8_t>(mode);
}

inline void readFrameFields(const JsonValue& v, FrameParams& f,
                            const char* ctx, std::vector<std::string>& errors) {
    readEnum(v, "fec_rate", f.fec_rate, strToFECRateChecked, ctx, errors);
    readInt(v, "preamble_interval", 0, 65535, f.preamble_interval, ctx, errors);
    // Without the key the carrier sends the default, whatever the field held.
    f.preambles = FrameParams{}.preambles;
    readEnum(v, "preambles", f.preambles, strToPreamblesChecked, ctx, errors);
    readLayers(v, f, ctx, errors);
}

/** One count of a carrier's "frame_profile": 0 (derive it from the plan) or a
 *  whole number from `lo` to `hi`. Anything else is refused with the path. */
inline bool readProfileCount(const JsonValue& obj, const char* key, unsigned lo, unsigned hi,
                             const std::string& path, uint32_t& out,
                             std::vector<std::string>& errors) {
    if (!obj.has(key)) return true;
    const JsonValue& v = obj.at(key);
    if (!v.isFiniteNumber()) {
        cfgErr(errors, path + key + ": not a finite number");
        return false;
    }
    const bool whole = (v.n == std::floor(v.n));
    if (!whole || !(v.n == 0.0 || (v.n >= lo && v.n <= hi))) {
        cfgErr(errors, path + key + ": not allowed (it is " + numToStr(v.n) +
                       "); use 0 for 'from the plan' or a whole number from " +
                       std::to_string(lo) + " to " + std::to_string(hi));
        return false;
    }
    out = static_cast<uint32_t>(v.n);
    return true;
}

/** A carrier's optional "frame_profile" object into the frame fields. The
 *  field starts at 0 (automatic) whatever it held, so a file without the
 *  object never keeps a preamble the session had pinned. The "symbols" key of
 *  a version 4 file is read and dropped. */
inline void readFrameProfile(const JsonValue& cv, FrameParams& f, const std::string& ctx,
                             std::vector<std::string>& errors) {
    f.profile_long_syms = 0;
    if (!cv.has("frame_profile")) return;
    const JsonValue& pv = cv.at("frame_profile");
    const std::string path = ctx + "frame_profile ";
    if (pv.type != JsonValue::Object) {
        cfgErr(errors, ctx + "frame_profile: not an object");
        return;
    }
    uint32_t k = 0;
    if (readProfileCount(pv, "long_syms", 2, 16, path, k, errors))
        f.profile_long_syms = static_cast<uint8_t>(k);
    if (pv.has("symbols")) {
        const JsonValue& sv = pv.at("symbols");
        if (!(sv.isFiniteNumber() && sv.n == 0.0))
            cfgErr(errors, ctx + "frame_profile symbols: the frame length is no longer a setting "
                           "(the air format fixes it), so your pinned length was dropped and your "
                           "other settings were kept");
    }
}

inline void readModemResamplerFields(const JsonValue& v, ModemConfig& m,
                                     const char* ctx, std::vector<std::string>& errors) {
    readBool (v, "enable_resampler", m.enable_resampler, ctx, errors);
    readInt  (v, "ofdm_sample_rate", 0, 1000000, m.ofdm_sample_rate, ctx, errors);
    readInt  (v, "tx_sample_rate",   0, 1000000, m.tx_sample_rate,   ctx, errors);
    readInt  (v, "rx_sample_rate",   0, 1000000, m.rx_sample_rate,   ctx, errors);
}

inline void readModemRestFields(const JsonValue& v, ModemConfig& m, int file_version,
                                const char* ctx, std::vector<std::string>& errors) {
    readFloat(v, "signal_bw",    0.0, 1000000.0, m.signal_bw,   ctx, errors);
    readInt  (v, "lpf_taps",     0, 100000,      m.lpf_taps,    ctx, errors);
    readInt  (v, "tx_lpf_taps",  0, 100000,      m.tx_lpf_taps, ctx, errors);
    if (file_version < 3) {
        // Version-2 files predate the automatic converter filters. They
        // stored the old default of 129 taps for both directions, which now
        // FORCES a 129-tap filter (measured 3-10 dB worse EVM than the
        // automatic design at small FFT sizes), and a TX value of 0 meant
        // "no TX filter", which is now written 1. Map both to what the
        // stored value meant.
        if (v.has("lpf_taps") && m.lpf_taps == 129) m.lpf_taps = 0;
        if (v.has("tx_lpf_taps")) {
            if (m.tx_lpf_taps == 129)    m.tx_lpf_taps = 0;
            else if (m.tx_lpf_taps == 0) m.tx_lpf_taps = 1;
        }
    }
    readBool (v, "enable_afc",        m.enable_afc,        ctx, errors);
    readBool (v, "enable_rx_squelch", m.enable_rx_squelch, ctx, errors);
    readBool (v, "enable_dc_blocker", m.enable_dc_blocker, ctx, errors);
    readBool (v, "enable_iq_balance", m.enable_iq_balance, ctx, errors);
    readFloat(v, "dc_blocker_cutoff_hz", 0.0, 10000.0, m.dc_blocker_cutoff_hz, ctx, errors);
    readFloat(v, "rx_gain_db",     -200.0, 200.0, m.rx_gain_db,   ctx, errors);
    readFloat(v, "agc_target_rms",    0.0, 100.0, m.agc.target_rms,  ctx, errors);
    readFloat(v, "agc_attack_ms",     0.0, 1e6,   m.agc.attack_ms,   ctx, errors);
    readFloat(v, "agc_release_ms",    0.0, 1e6,   m.agc.release_ms,  ctx, errors);
    readFloat(v, "agc_max_gain",   -200.0, 200.0, m.agc.max_gain,    ctx, errors);
    readFloat(v, "agc_max_step_db",  0.0, 100.0,  m.agc.max_step_db, ctx, errors);
    readInt  (v, "agc_block_size",   0, 10000000, m.agc.block_size,  ctx, errors);
    readFloat(v, "squelch_open_db",  -200.0, 200.0,
              m.squelch.open_threshold_db,  ctx, errors);
    readFloat(v, "squelch_close_db", -200.0, 200.0,
              m.squelch.close_threshold_db, ctx, errors);
}

/** Read the modem fields from `v`. See writeModemFields for `flat`. */
inline void readModemFields(const JsonValue& v, ModemConfig& m, bool flat,
                            uint32_t ofdm_rate, int file_version,
                            const char* ctx, std::vector<std::string>& errors) {
    if (flat) {
        m.sample_rate = ofdm_rate;          // preset default: follow the OFDM rate
        readInt(v, "modem_sample_rate", 0, 1000000, m.sample_rate, ctx, errors);
    } else {
        readInt(v, "sample_rate", 0, 1000000, m.sample_rate, ctx, errors);
    }
    readFloat(v, "center_freq",  0.0, 1000000.0, m.center_freq, ctx, errors);
    readModemRestFields(v, m, file_version, ctx, errors);
    readModemResamplerFields(v, m, ctx, errors);
}

// ---- carriers (version 4) ----

inline void writeSegments(JsonWriter& w, const char* key,
                          const std::vector<BandSegment>& segs) {
    w.key(key); w.beginArray();
    for (const BandSegment& s : segs) {
        w.beginObject();
        w.key("low_hz");  w.valueDouble(s.f_low_hz);
        w.key("high_hz"); w.valueDouble(s.f_high_hz);
        w.endObject();
    }
    w.endArray();
}

/** `derived`, when given and ok, is written as the "derived" object: the
 *  numerology and center this build derives from the plan. A loader compares
 *  it with what it derives, so a plan whose numerology a later build derives
 *  differently loads with a notice instead of silently. */
inline void writePlanSpec(JsonWriter& w, const CarrierSpec& s,
                          const CarrierPlan* derived = nullptr) {
    w.beginObject();
    writeSegments(w, "segments", s.segments);
    writeSegments(w, "keep_out", s.keep_out);
    // One level per keep-out (dB relative to the carrier at the receiver); null
    // = not stated. Written only when some keep-out has a stated level.
    bool any_level = false;
    for (const double v : s.keep_out_level_db) any_level = any_level || std::isfinite(v);
    if (any_level) {
        w.key("keep_out_level_db"); w.beginArray();
        for (size_t i = 0; i < s.keep_out.size(); ++i) {
            if (i < s.keep_out_level_db.size() && std::isfinite(s.keep_out_level_db[i]))
                w.valueDouble(s.keep_out_level_db[i]);
            else
                w.valueNull();
        }
        w.endArray();
    }
    if (s.route == CarrierRoute::IQPair) {
        w.key("iq_image_rejection_db"); w.valueDouble(s.iq_image_rejection_db);
    }
    w.key("subcarrier_spacing_hz"); w.valueDouble(s.subcarrier_spacing_hz);
    w.key("cp_duration_s");         w.valueDouble(s.cp_duration_s);
    w.key("route");                 w.valueStr(routeToStr(s.route));
    if (s.center_hz.has_value()) { w.key("center_hz"); w.valueDouble(*s.center_hz); }
    w.key("cfo_acquisition_range_hz"); w.valueDouble(s.cfo_acquisition_range_hz);
    w.key("pilot_spacing");         w.valueInt(s.pilot_spacing);
    w.key("pilot_boost_db");        w.valueFloat(s.pilot_boost_db);
    if (derived && derived->ok) {
        w.key("derived");
        w.beginObject();
        w.key("fft_size");      w.valueInt(static_cast<int64_t>(derived->ofdm.fft_size));
        w.key("cp_samples");    w.valueInt(static_cast<int64_t>(derived->ofdm.cpLength()));
        w.key("ofdm_rate_hz");  w.valueDouble(derived->ofdm_rate_hz);
        w.key("center_hz");     w.valueDouble(derived->center_hz);
        // What a receiver needs to place the subcarriers: the pilots and the
        // run list. A build that derives either differently loads with a notice.
        w.key("pilot_spacing"); w.valueInt(static_cast<int64_t>(derived->ofdm.pilot_spacing));
        w.key("pilot_boost_db"); w.valueDouble(static_cast<double>(derived->ofdm.pilot_boost_db));
        w.key("dc_null");       w.valueBool(derived->ofdm.dc_null);
        w.key("runs");
        w.beginArray();
        for (const CarrierRun& r : derived->ofdm.explicit_runs) {
            w.beginObject();
            w.key("first_freq"); w.valueInt(static_cast<int64_t>(r.first_freq));
            w.key("count");      w.valueInt(static_cast<int64_t>(r.count));
            w.endObject();
        }
        w.endArray();
        w.endObject();
    }
    w.endObject();
}

/** One entry of the "carriers" array.
 *  @param stream_mask  carrier 2 only (null for carrier 1: it carries the
 *                      enabled streams carrier 2 does not claim)
 *  @param target_bw    carrier 2 only: the guard-based bandwidth target
 *                      (carrier 1's is modem.signal_bw) */
inline void writeCarrier(JsonWriter& w, const OFDMParams& o, const FrameParams& f,
                         double center_hz, const std::optional<CarrierSpec>& plan,
                         const uint32_t* stream_mask, bool write_target_bw,
                         const ChannelRoute& tx_route, const ChannelRoute& rx_route,
                         double injection_percent, uint32_t device_rate) {
    w.beginObject();
    writeOFDMUserFields(w, o);
    w.key("normalize_level"); w.valueBool(o.normalize_level);
    writeFrameFields(w, f);
    if (f.profile_long_syms != 0) {
        w.key("frame_profile");
        w.beginObject();
        w.key("long_syms"); w.valueInt(f.profile_long_syms);
        w.endObject();
    }
    const std::string tx_text = formatRoute(tx_route);
    const std::string rx_text = formatRoute(rx_route);
    w.key("tx_route");          w.valueStr(tx_text.c_str());
    w.key("rx_route");          w.valueStr(rx_text.c_str());
    w.key("injection_percent"); w.valueDouble(injection_percent);
    if (plan.has_value()) {
        w.key("plan");
        // The stamp is the numerology alone, so the link is not asked.
        const CarrierPlan derived = derivePlanOfBand(device_rate, *plan);
        writePlanSpec(w, *plan, &derived);
    } else {
        w.key("center_hz"); w.valueDouble(center_hz);
        writeOFDMNumerologyFields(w, o);
        if (write_target_bw) { w.key("signal_bw"); w.valueFloat(o.target_bw_hz); }
    }
    if (stream_mask) {
        w.key("streams"); w.beginArray();
        for (size_t i = 0; i < MAX_STREAMS; ++i)
            if (*stream_mask & (1u << i)) w.valueInt(static_cast<int64_t>(i));
        w.endArray();
    }
    w.endObject();
}

inline bool isFiniteSpec(const CarrierSpec& s) {
    auto segOk = [](const std::vector<BandSegment>& v) {
        for (const BandSegment& b : v)
            if (!std::isfinite(b.f_low_hz) || !std::isfinite(b.f_high_hz)) return false;
        return true;
    };
    return segOk(s.segments) && segOk(s.keep_out) &&
           std::isfinite(s.subcarrier_spacing_hz) && std::isfinite(s.cp_duration_s) &&
           std::isfinite(s.cfo_acquisition_range_hz) && std::isfinite(s.pilot_boost_db) &&
           (s.route != CarrierRoute::IQPair || std::isfinite(s.iq_image_rejection_db)) &&
           (!s.center_hz.has_value() || std::isfinite(*s.center_hz));
}

/** Copy the numerology a plan derived into `o` (fft_size, cp_samples, rate,
 *  runs, pilot fields, dc_null, guards). The user-level fields stay. */
inline void applyPlanNumerology(OFDMParams& o, const OFDMParams& derived) {
    o.fft_size       = derived.fft_size;
    o.cp_samples     = derived.cp_samples;
    o.sample_rate    = derived.sample_rate;
    o.explicit_runs  = derived.explicit_runs;
    o.pilot_spacing  = derived.pilot_spacing;
    o.pilot_boost_db = derived.pilot_boost_db;
    o.dc_null        = derived.dc_null;
    o.guard_left     = 0;
    o.guard_right    = 0;
    o.target_bw_hz   = 0.f;
}

/** True when `o` carries exactly the numerology `derived` has. */
inline bool sameNumerology(const OFDMParams& o, const OFDMParams& derived) {
    if (o.fft_size != derived.fft_size || o.cp_samples != derived.cp_samples ||
        o.sample_rate != derived.sample_rate || o.pilot_spacing != derived.pilot_spacing ||
        o.pilot_boost_db != derived.pilot_boost_db || o.dc_null != derived.dc_null ||
        o.guard_left != 0 || o.guard_right != 0 ||
        o.explicit_runs.size() != derived.explicit_runs.size())
        return false;
    for (size_t i = 0; i < o.explicit_runs.size(); ++i)
        if (o.explicit_runs[i].first_freq != derived.explicit_runs[i].first_freq ||
            o.explicit_runs[i].count != derived.explicit_runs[i].count)
            return false;
    return true;
}

} // namespace detail

// =========================================================================
// Carrier checks (shared by the loader and the writer)
// =========================================================================

/** `p` with the carrier-offset pull-in range the receiver really has: the
 *  larger of the plan's own acquisition range and the fine estimator's
 *  (Moose) range, the OFDM rate over twice the symbol length. This is the
 *  range validateCarriers() must see, because a carrier offset of that size
 *  moves the occupied band toward its neighbor. A plan that is not ok, or
 *  has no symbol length, comes back unchanged. The engine and the
 *  configuration checks both call this, so they refuse the same pairs. */
inline CarrierPlan withReceiverPullIn(CarrierPlan p) {
    if (!p.ok) return p;
    const size_t sym = p.ofdm.symbolLength();
    if (sym == 0) return p;
    p.cfo_acquisition_range_hz = std::max(
        p.cfo_acquisition_range_hz,
        static_cast<double>(p.ofdm.sample_rate) / (2.0 * static_cast<double>(sym)));
    return p;
}

/** The link modes one carrier can run, stated the way the engine states them
 *  to the planner: a fixed mode is the one table mode its modulation and code
 *  rate mean. */
struct CarrierModeSet {
    std::vector<int> modes;
};

/** The mode set of a carrier that runs one fixed mode, which is all a
 *  configuration file can hold. Empty when the table has no mode for the pair. */
inline CarrierModeSet fixedModeSetOf(const AppState& state, size_t index) {
    const bool first = (index == 0);
    const OFDMParams& o = first ? state.ofdm : state.carrier2.ofdm;
    const FrameParams& f = first ? state.frame : state.carrier2.frame;
    CarrierModeSet s;
    const int m = linkModeOf(o, f);
    if (m >= 0) s.modes.push_back(m);
    return s;
}

/** The highest OFDM rate a carrier can run at in real time. The exact-ratio
 *  stage was measured at 0.06 times real time converting 768000 Hz to
 *  49152000 Hz (4.4e4 inputs per second against 768000 needed), which is about
 *  2.9e6 output samples per second before the OFDM demodulation is counted,
 *  and the receive channelizer holds a ring of one float per OFDM-rate sample
 *  (196 MB per carrier at 49.152 MHz). 1,000,000 Hz is the bound the other
 *  rate fields use; it keeps the converter about three times under its
 *  measured throughput and the ring at 4 MB. */
constexpr double kMaxOfdmRateHz = 1000000.0;

/** Empty when an OFDM rate of `rate_hz` is one the engine can run; otherwise
 *  the sentence that names the limit. `index` (0 = carrier 1) names the carrier. */
inline std::string ofdmRateLimitProblem(double rate_hz, size_t index) {
    if (!(rate_hz > kMaxOfdmRateHz)) return std::string();
    return "Carrier " + std::to_string(index + 1) + "'s OFDM rate of " + numToStr(rate_hz) +
           " Hz is above the 1000000 Hz the converter and the receiver can run in real "
           "time; choose a lower OFDM rate or a narrower band.";
}

/** Refuse `p` (in place) when its OFDM rate is above kMaxOfdmRateHz. */
inline CarrierPlan limitOfdmRate(CarrierPlan p, size_t index) {
    if (!p.ok) return p;
    const std::string why = ofdmRateLimitProblem(p.ofdm_rate_hz, index);
    if (!why.empty()) {
        p.ok = false;
        p.refusal = why;
    }
    return p;
}

/** The plan of a carrier that has no band plan: a real-IF carrier built from
 *  its numerology `o` at `center` Hz with the receiver's pull-in range, for
 *  the modes in `set`. A numerology that cannot be described, or an OFDM rate
 *  the converter cannot reach from `device_rate` (the converter's own rule,
 *  planRateFactor), comes back with ok == false and the sentence in `refusal`.
 *  So does a carrier whose band, moved by up to the pull-in range either way,
 *  reaches below 0 Hz or above half the device rate: a real signal folds there.
 *  A dense fixed mode needs a little more room (unplannedEdgeRoom).
 *  `index` (0 = carrier 1) only names the carrier in that sentence. The engine
 *  and the configuration checks both call this. Never throws. */
inline CarrierPlan unplannedCarrierPlan(uint32_t device_rate, double center,
                                        const OFDMParams& o, const CarrierModeSet& set,
                                        size_t index) {
    CarrierPlan p;
    p.route = CarrierRoute::RealIF;
    p.center_hz = center;
    p.device_rate = device_rate;
    p.ofdm = o;
    p.ofdm_rate_hz = static_cast<double>(o.sample_rate);
    p.modes = set.modes;
    p.highest_mode = highestRequiredMode(set.modes);
    try {
        p.spacing_hz = o.subcarrierSpacing();
        const BandEdges e = occupiedBandEdgesHz(o);
        p.occupied_low_hz  = center + e.low_hz;
        p.occupied_high_hz = center + e.high_hz;
        p.ok = true;
    } catch (const std::exception& ex) {
        p.refusal = ex.what();
    }
    if (p.ok) {
        const RateFactor rf = planRateFactor(device_rate, o.sample_rate);
        if (!rf.ok) {
            p.ok = false;
            p.refusal = "The converter of carrier " + std::to_string(index + 1) +
                        " could not be built: " + rf.refusal;
        }
    }
    p = withReceiverPullIn(limitOfdmRate(std::move(p), index));
    if (p.ok) {
        const double range = p.cfo_acquisition_range_hz;
        const double half = 0.5 * static_cast<double>(device_rate);
        const UnplannedEdgeRoom edge =
            unplannedEdgeRoom(o, p.highest_mode);
        const bool below = p.occupied_low_hz < edge.low_hz;
        if (below || p.occupied_high_hz > half - edge.high_hz) {
            const bool folds = below ? p.occupied_low_hz < range
                                     : p.occupied_high_hz > half - range;
            const std::string limit = below ? std::string("0 Hz")
                : "half the device rate (" + numToStr(half) + " Hz)";
            p.ok = false;
            p.refusal = "Carrier " + std::to_string(index + 1) + "'s band, " +
                        numToStr(std::round(p.occupied_low_hz)) + " to " +
                        numToStr(std::round(p.occupied_high_hz)) + " Hz with a pull-in of +/-" +
                        numToStr(std::round(range)) + " Hz, " +
                        (folds ? "reaches " + std::string(below ? "below " : "above ") + limit +
                                     ", where it would fold onto itself; "
                               : "comes within " +
                                     numToStr(std::ceil((below ? edge.low_hz : edge.high_hz) - range)) +
                                     " Hz of " + limit + ", where its mirror image breaks "
                                     "64-QAM 2/3 and denser modes; use a more robust mode, ") +
                        (below ? "raise the center" : "lower the center") +
                        (below ? " or narrow the carrier."
                               : ", narrow the carrier, or raise the device rate.");
        }
    }
    return p;
}

/** The long symbols (K) of a carrier's preamble, from the modes it declares and
 *  the pin in `frame` (FrameParams::profile_long_syms). With the pin at 0 it is
 *  the largest linkPreambleLongSymsFor() over the declared modes. A pin is used
 *  as it is, after it has been held against that count (never below
 *  linkPreambleMinLongSyms) and against 16. A value outside is refused, never
 *  raised or lowered: throws std::invalid_argument with a sentence that names
 *  the field, its value, and the limit. Also throws for a carrier too narrow
 *  for any preamble. Both ends of a link must carry the same value. */
inline unsigned preambleLongSymsOfPlan(const OFDMParams& o,
                                       const std::vector<uint8_t>& declared,
                                       const FrameParams& frame) {
    if (declared.empty())
        throw std::invalid_argument("The carrier declares no mode: give at least one.");
    if (linkPreambleMinLongSyms(o) == 0) throw std::invalid_argument(carrierLinkProblem(o));
    unsigned derived = 2;
    for (const uint8_t m : declared)
        derived = std::max<unsigned>(derived, linkPreambleLongSymsFor(m, o));
    const unsigned k = frame.profile_long_syms;
    if (k == 0) return derived;
    const std::string fix = " Set it to 0 for automatic.";
    const unsigned lo = std::max<unsigned>(derived, linkPreambleMinLongSyms(o));
    if (k > 16u)
        throw std::invalid_argument("Frame profile long_syms is " + std::to_string(k) +
                                    ", above the 16 a preamble can hold. Lower it." + fix);
    if (k < lo)
        throw std::invalid_argument(
            "Frame profile long_syms is " + std::to_string(k) + ", below the " +
            std::to_string(lo) + " this plan's most robust mode needs to acquire its preamble on " +
            std::to_string(computeAllocation(o).dataCount()) + " data carriers. Raise it." + fix);
    return k;
}

/** The plan of carrier `index` (0 = carrier 1, 1 = carrier 2) as
 *  validateCarriers() wants it: derived from the spec at the device rate
 *  when the carrier has a plan (otherwise built from its guard-based
 *  numerology, a real-IF carrier with edges from the run list), with the
 *  receiver's pull-in range in both cases. `modes` states what the carrier can
 *  run (null = its fixed mode, fixedModeSetOf()), so the receive filter is
 *  planned for the highest of them exactly as the engine plans it. A carrier
 *  without a plan whose OFDM rate the converter cannot reach from the device
 *  rate comes back refused with the converter's sentence. Never throws; a
 *  carrier that cannot be described comes back with ok == false and a
 *  sentence in `refusal`. */
inline CarrierPlan carrierPlanOf(const AppState& state, size_t index,
                                 const CarrierModeSet* modes = nullptr) {
    const bool first = (index == 0);
    const std::optional<CarrierSpec>& spec = first ? state.plan1 : state.carrier2.plan;
    const uint32_t device_rate = state.modem.sample_rate;
    const CarrierModeSet set = modes ? *modes : fixedModeSetOf(state, index);
    if (spec.has_value()) {
        CarrierSpec sp = *spec;
        sp.modes = set.modes;
        return withReceiverPullIn(limitOfdmRate(derivePlan(device_rate, sp), index));
    }

    return unplannedCarrierPlan(device_rate,
                                first ? static_cast<double>(state.modem.center_freq)
                                      : state.carrier2.center_hz,
                                first ? state.ofdm : state.carrier2.ofdm, set, index);
}

/** Each carrier's transmit level, dB, as validateCarriersCapped() takes it.
 *  The one configured output level of a carrier is its injection in percent
 *  (the carrier's peak as a share of the reference peak), so when every
 *  carrier given has an injection, the level is 20 log10(percent) and the
 *  difference of two levels is the ratio of their peaks. A carrier with no
 *  injection sends at the transmit gain, which this setting does not tie to the
 *  injection reference, so as soon as one carrier lacks an injection the
 *  levels are not stated and the empty vector (all equal) is returned. The
 *  engine's start check and the configuration check both use this function. */
inline std::vector<double> carrierTxLevelsDb(const std::vector<double>& injection_percent) {
    std::vector<double> out;
    if (injection_percent.size() < 2) return out;
    for (const double p : injection_percent) {
        if (!(p > 0.0) || !std::isfinite(p)) return {};
        out.push_back(20.0 * std::log10(p));
    }
    return out;
}

/** Empty when the enabled carriers can share the device; otherwise one
 *  sentence (a plan that does not derive, different rates or routes,
 *  overlapping bands, a receive filter that cannot keep a neighbor or a
 *  keep-out out of a carrier's highest mode, a cyclic prefix over
 *  half the FFT, too few data carriers to acquire, pilots or a frame the link
 *  cannot use; see carrierLinkProblem). This is the
 *  engine's start rule: each carrier's modes are stated as the engine states
 *  them (`sets`, one per carrier; null = each carrier's fixed mode) and the
 *  plans go through validateCarriersCapped(), so gaps and floors follow each
 *  carrier's highest mode. A single carrier without a plan has nothing to
 *  judge but its converter (as in the engine). */
inline std::string carriersProblem(const AppState& state,
                                   const std::array<CarrierModeSet, 2>* sets = nullptr) {
    const size_t n = state.carrier2.enabled ? 2u : 1u;
    {
        // Two I/Q carriers must read the same pair of channels or disjoint
        // pairs; the same two channels in the opposite order are refused, with
        // the router's own sentence, whatever the bands. Only the receive
        // routes of the I/Q carriers are put to the router here (the device's
        // channel counts are not known to this check), each carrier's
        // transmit route standing on a pair of its own.
        RoutingConfig rc;
        rc.device_rate_hz = state.modem.sample_rate;
        rc.capture_channels = routing::kMaxChannels;
        rc.playback_channels = routing::kMaxChannels;
        const ChannelRoute* rx_of[2] = {&state.carrier1_rx_route, &state.carrier2.rx_route};
        bool any_iq = false;
        for (size_t i = 0; i < n; ++i) {
            CarrierRouting cr;
            cr.active = rx_of[i]->kind == RouteKind::IQ;
            any_iq = any_iq || cr.active;
            cr.rx = *rx_of[i];
            cr.tx.kind = RouteKind::IQ;
            cr.tx.ch = static_cast<uint16_t>(2 * i);
            cr.tx.ch_q = static_cast<uint16_t>(2 * i + 1);
            if (!cr.active) cr.tx = cr.rx;
            rc.carriers.push_back(cr);
        }
        if (any_iq) {
            const std::string bad = validateRouting(rc);
            if (!bad.empty()) return bad;
        }
    }
    std::vector<CarrierPlan> plans;
    for (size_t i = 0; i < n; ++i)
        plans.push_back(carrierPlanOf(state, i, sets ? &(*sets)[i] : nullptr));
    // Carrier 1's transmit filter length set by hand is judged as the engine
    // builds it, as in the engine's own plan.
    if (!plans.empty()) plans[0].forced_tx_taps = state.modem.tx_lpf_taps;
    // A numerology the link layer cannot be built on is refused here too, with
    // the sentence the engine gives at start.
    for (const CarrierPlan& p : plans) {
        if (!p.ok) continue;
        const std::string why = carrierLinkProblem(p.ofdm);
        if (!why.empty()) return why;
    }
    // A preamble pinned in the plan is held against what the carrier's
    // modes need, with the sentence the engine gives at start.
    for (size_t i = 0; i < n; ++i) {
        const FrameParams& fr = (i == 0) ? state.frame : state.carrier2.frame;
        if (!plans[i].ok || fr.profile_long_syms == 0) continue;
        const CarrierModeSet set = sets ? (*sets)[i] : fixedModeSetOf(state, i);
        std::vector<uint8_t> declared;
        for (const int m : set.modes) declared.push_back(static_cast<uint8_t>(m));
        if (declared.empty()) continue;   // the mode's own refusal comes first
        try {
            (void)preambleLongSymsOfPlan(plans[i].ofdm, declared, fr);
        } catch (const std::invalid_argument& e) {
            return "Carrier " + std::to_string(i + 1) + ": " + e.what();
        }
    }
    if (n == 1 && !state.plan1.has_value())
        return plans[0].ok ? std::string() : plans[0].refusal;
    // The receive pair of each carrier, as validateCarriers() takes it: -1 for
    // a real route, otherwise one non-negative key for the two channels of an
    // I/Q route, ordered (in-phase channel, quadrature channel) as the router
    // groups them. The same two channels the other way round are refused by the
    // router's pair rule above, so two carriers here are on the same pair or
    // on disjoint ones.
    const auto pairKey = [](const ChannelRoute& r) {
        if (r.kind != RouteKind::IQ) return -1;
        return static_cast<int>(r.ch) * 65536 + static_cast<int>(r.ch_q);
    };
    std::vector<int> pair;
    pair.push_back(pairKey(state.carrier1_rx_route));
    if (state.carrier2.enabled) pair.push_back(pairKey(state.carrier2.rx_route));
    std::vector<double> inj{state.carrier1_injection_percent};
    if (state.carrier2.enabled) inj.push_back(state.carrier2.injection_percent);
    return validateCarriersCapped(plans, pair, carrierTxLevelsDb(inj));
}

/** Empty when the routes, channel counts, and pass-through of `state` can run;
 *  otherwise one sentence. This is the check the loader and the saver share.
 *
 *  What it can and cannot know: the channel counts it compares routes with are
 *  the ones in the state (routing.capture_channels, routing.playback_channels).
 *  How many channels the opened device really has is known only when the
 *  engine opens it, and the engine checks that again then. With both counts 0
 *  the device is opened as one mixed channel, so every route must be real(0)
 *  and there is no pass-through.
 *
 *  A carrier's route kind is compared with its band plan's route only when
 *  the counts are set: a file with no routing keys keeps whatever plan it
 *  had, and its real(0) routes are the old single-channel wiring. */
inline std::string routingProblem(const AppState& state) {
    const RoutingSettings& r = state.routing;
    if ((r.capture_channels == 0) != (r.playback_channels == 0))
        return "routing: give both channel counts, or neither.";
    if (r.capture_channels > routing::kMaxChannels ||
        r.playback_channels > routing::kMaxChannels)
        return "routing: the channel counts are at most " +
               std::to_string(routing::kMaxChannels) + " each (asked for " +
               std::to_string(r.capture_channels) + " and " +
               std::to_string(r.playback_channels) + ").";

    const size_t n = state.carrier2.enabled ? 2u : 1u;
    const ChannelRoute* tx[2] = {&state.carrier1_tx_route, &state.carrier2.tx_route};
    const ChannelRoute* rx[2] = {&state.carrier1_rx_route, &state.carrier2.rx_route};
    auto isReal0 = [](const ChannelRoute& c) {
        return c.kind == RouteKind::Real && c.ch == 0;
    };

    if (r.capture_channels == 0) {
        bool plain = r.pass_through.empty();
        for (size_t i = 0; i < n; ++i)
            plain = plain && isReal0(*tx[i]) && isReal0(*rx[i]);
        if (plain) return std::string();
        return "routing: with capture_channels and playback_channels 0 the device is "
               "opened as one mixed channel, so every route must be real(0) and there "
               "is no pass-through; set the channel counts.";
    }

    RoutingConfig rc;
    rc.device_rate_hz = state.modem.sample_rate;
    rc.capture_channels = r.capture_channels;
    rc.playback_channels = r.playback_channels;
    for (size_t i = 0; i < n; ++i) {
        CarrierRouting cr;
        cr.active = true;
        cr.tx = *tx[i];
        cr.rx = *rx[i];
        rc.carriers.push_back(cr);
    }
    rc.pass_through = r.pass_through;
    const std::string bad = validateRouting(rc);
    if (!bad.empty()) return bad;

    for (size_t i = 0; i < n; ++i) {
        const std::optional<CarrierSpec>& spec = (i == 0) ? state.plan1 : state.carrier2.plan;
        const bool iq_plan = spec.has_value() && spec->route == CarrierRoute::IQPair;
        const std::string who = "carrier " + std::to_string(i + 1);
        const struct { const char* name; const ChannelRoute* route; } dirs[2] = {
            {"tx_route", tx[i]}, {"rx_route", rx[i]}};
        for (const auto& d : dirs) {
            const bool route_iq = d.route->kind == RouteKind::IQ;
            if (iq_plan && !route_iq)
                return who + "'s band plan is an I/Q pair but its " + d.name + " is " +
                       formatRoute(*d.route) + "; use iq(<I>,<Q>) routes.";
            if (!iq_plan && route_iq)
                return who + "'s band plan is a real-IF carrier but its " + d.name + " is " +
                       formatRoute(*d.route) + "; use real(<channel>) routes.";
        }
    }
    return std::string();
}

/** Empty when `state` can be written as a configuration file that reads back
 *  to the same carriers; otherwise the reason it cannot. */
inline std::string configSaveProblem(const AppState& state) {
    // The loader runs the device only at the rates the Rate list offers and
    // snaps any other to the nearest, which would read back as a different
    // rate (and derive a band plan at the snapped one). With Automatic on the
    // stored rate is the last one in force, and is held to the same set.
    if (!isSupportedSampleRate(state.modem.sample_rate)) {
        return "The device rate of " + std::to_string(state.modem.sample_rate) +
               " Hz cannot be saved: a configuration file holds " +
               supportedSampleRatesText() +
               " Hz. Choose one of those rates in the Rate list.";
    }
    for (size_t i = 0; i < (state.carrier2.enabled ? 2u : 1u); ++i) {
        const std::string who = "Carrier " + std::to_string(i + 1);
        const bool first = (i == 0);
        const OFDMParams& o = first ? state.ofdm : state.carrier2.ofdm;
        const std::optional<CarrierSpec>& spec = first ? state.plan1 : state.carrier2.plan;
        const double center = first ? static_cast<double>(state.modem.center_freq)
                                    : state.carrier2.center_hz;
        if (!spec.has_value()) {
            if (!o.explicit_runs.empty() || o.cp_samples != 0)
                return who + " has an explicit carrier list or a cyclic-prefix length but no "
                       "plan, so a configuration file cannot hold it; give it a plan.";
            if (!std::isfinite(center))
                return who + " has a center frequency that is not a number.";
            continue;
        }
        if (!detail::isFiniteSpec(*spec))
            return who + "'s plan holds a value that is not a number.";
        const CarrierPlan p = limitOfdmRate(derivePlan(state.modem.sample_rate, *spec), i);
        if (!p.ok)
            return who + "'s plan is refused at the device rate of " +
                   std::to_string(state.modem.sample_rate) + " Hz: " + p.refusal;
        if (!detail::sameNumerology(o, p.ofdm) ||
            static_cast<float>(center) != static_cast<float>(p.center_hz))
            return who + "'s numerology or center no longer matches its plan; the file "
                   "stores the plan, so it would read back as something else.";
    }
    if (state.carrier2.enabled &&
        (state.carrier2.stream_mask >> MAX_STREAMS) != 0)
        return "Carrier 2 claims a stream that does not exist.";
    {
        // A value outside the loader's range would read back clamped.
        struct Item { const char* name; double v, lo, hi; };
        const Item items[] = {
            {"carrier 1 injection_percent", state.carrier1_injection_percent, 0.0, 100.0},
            {"carrier 2 injection_percent", state.carrier2.injection_percent, 0.0, 100.0},
            {"calibration pilot_injection_percent", state.calibration.pilot_injection_percent, 0.0, 100.0},
            {"calibration pilot_hz", state.calibration.pilot_hz, 1000.0, 100000.0},
            {"calibration spectrum_check_s", state.calibration.spectrum_check_s, 0.5, 30.0},
            {"calibration tone_level_dbfs_peak", state.calibration.tone_level_dbfs_peak, -60.0, 0.0},
            {"calibration full_scale_volts_peak", state.calibration.full_scale_volts_peak, 0.0, 100.0}};
        for (const Item& it : items)
            if (!(it.v >= it.lo && it.v <= it.hi))
                return std::string("The ") + it.name + " is " + numToStr(it.v) +
                       "; a configuration file holds " + numToStr(it.lo) + " to " +
                       numToStr(it.hi) + ".";
        for (const PassThroughEntry& e : state.routing.pass_through)
            if (e.delay_samples > routing::kMaxPassThroughDelay)
                return "A pass-through delay is " + std::to_string(e.delay_samples) +
                       " samples; a configuration file holds at most " +
                       std::to_string(routing::kMaxPassThroughDelay) + ".";
    }
    {
        const std::string why = routingProblem(state);
        if (!why.empty()) return why;
    }
    return carriersProblem(state);
}

// =========================================================================
// Serialize AppState config → JSON string
// =========================================================================

/** Write the configuration as a version-5 document.
 *
 *  tx_enabled is NOT written: the transmitter is never keyed by a file. */
inline std::string serializeConfig(const AppState& state) {
    JsonWriter w;
    w.beginObject();

    // ---- Version ----
    w.key("version"); w.valueInt(kConfigVersion);

    // ---- Active config ----
    w.key("active_preset"); w.valueInt(state.active_preset_slot);
    w.key("tx_gain_db");    w.valueFloat(state.tx_gain_db);

    // ---- Device: the converter rate and the rate adaptation ----
    w.key("device"); w.beginObject();
    w.key("sample_rate"); w.valueInt(state.modem.sample_rate);
    w.key("automatic");   w.valueBool(state.device_rate_automatic);
    detail::writeModemResamplerFields(w, state.modem);
    w.endObject();

    // ---- Carriers: 1 or 2 ----
    w.key("carriers"); w.beginArray();
    detail::writeCarrier(w, state.ofdm, state.frame,
                         static_cast<double>(state.modem.center_freq), state.plan1,
                         nullptr, /*write_target_bw=*/false,
                         state.carrier1_tx_route, state.carrier1_rx_route,
                         state.carrier1_injection_percent, state.modem.sample_rate);
    if (state.carrier2.enabled) {
        detail::writeCarrier(w, state.carrier2.ofdm, state.carrier2.frame,
                             state.carrier2.center_hz, state.carrier2.plan,
                             &state.carrier2.stream_mask, /*write_target_bw=*/true,
                             state.carrier2.tx_route, state.carrier2.rx_route,
                             state.carrier2.injection_percent, state.modem.sample_rate);
    }
    w.endArray();

    // ---- Device channels and pass-through ----
    w.key("routing"); w.beginObject();
    w.key("capture_channels");  w.valueInt(state.routing.capture_channels);
    w.key("playback_channels"); w.valueInt(state.routing.playback_channels);
    w.key("pass_through"); w.beginArray();
    for (const PassThroughEntry& e : state.routing.pass_through) {
        w.beginObject();
        w.key("capture");       w.valueInt(e.capture_ch);
        w.key("playback");      w.valueInt(e.playback_ch);
        w.key("delay_samples"); w.valueInt(e.delay_samples);
        w.endObject();
    }
    w.endArray();
    w.endObject();

    // ---- Calibration ----
    w.key("calibration"); w.beginObject();
    w.key("pilot_injection_percent"); w.valueDouble(state.calibration.pilot_injection_percent);
    w.key("pilot_hz");                w.valueDouble(state.calibration.pilot_hz);
    w.key("spectrum_check");          w.valueBool(state.calibration.spectrum_check);
    w.key("spectrum_check_s");        w.valueDouble(state.calibration.spectrum_check_s);
    w.key("tone_level_dbfs_peak");    w.valueDouble(state.calibration.tone_level_dbfs_peak);
    w.key("full_scale_volts_peak");   w.valueDouble(state.calibration.full_scale_volts_peak);
    w.endObject();

    // ---- Modem tuning (everything that is not the device or a carrier) ----
    w.key("modem"); w.beginObject();
    detail::writeModemRestFields(w, state.modem);
    w.endObject();

    // ---- Link-budget panel inputs ----
    w.key("link_budget"); w.beginObject();
    w.key("tx_power_w");  w.valueFloat(state.link_budget.tx_power_w);
    w.key("tx_gain_db");  w.valueFloat(state.link_budget.tx_gain_db);
    w.key("rx_gain_db");  w.valueFloat(state.link_budget.rx_gain_db);
    w.key("cable_loss_db"); w.valueFloat(state.link_budget.cable_loss_db);
    w.key("freq_mhz");    w.valueFloat(state.link_budget.freq_mhz);
    w.key("tx_height_m"); w.valueFloat(state.link_budget.tx_height_m);
    w.key("rx_height_m"); w.valueFloat(state.link_budget.rx_height_m);
    w.key("terrain_idx"); w.valueInt(state.link_budget.terrain_idx);
    w.key("nf_db");       w.valueFloat(state.link_budget.nf_db);
    w.key("margin_db");   w.valueFloat(state.link_budget.margin_db);
    w.endObject();

    // ---- Alarm thresholds ----
    w.key("alarms"); w.beginObject();
    w.key("snr_low_db");       w.valueFloat(state.alarm_thresh.snr_low_db);
    w.key("ber_high");         w.valueFloat(state.alarm_thresh.ber_high);
    w.key("evm_high_pct");     w.valueFloat(state.alarm_thresh.evm_high_pct);
    w.key("level_low_db");     w.valueFloat(state.alarm_thresh.level_low_db);
    w.key("level_high_db");    w.valueFloat(state.alarm_thresh.level_high_db);
    w.key("agc_ripple_db");    w.valueFloat(state.alarm_thresh.agc_ripple_db);
    w.key("alarm_sync_loss");  w.valueBool(state.alarm_thresh.alarm_sync_loss);
    w.key("alarm_audio_clip"); w.valueBool(state.alarm_thresh.alarm_audio_clip);
    w.key("alarm_agc_pump");   w.valueBool(state.alarm_thresh.alarm_agc_pump);
    w.endObject();

    // ---- Names on the air, and what this listener has turned off ----
    w.key("station_name"); w.valueStr(state.station_name);
    w.key("listen_off"); w.beginArray();
    for (size_t i = 0; i < kServiceMaxStreams; ++i)
        if ((state.rx_streams_off >> i) & 1u) w.valueInt(static_cast<int>(i));
    w.endArray();

    // ---- Stream configs ----
    w.key("streams"); w.beginArray();
    for (size_t i = 0; i < MAX_STREAMS; ++i) {
        const auto& sc = state.stream_configs[i];
        w.beginObject();
        w.key("enabled");        w.valueBool(sc.enabled);
        w.key("name");           w.valueStr(sc.name);
        w.key("bitrate_bps");    w.valueInt(sc.bitrate_bps);
        w.key("weight");         w.valueFloat(sc.weight);
        w.key("channels");       w.valueInt(sc.channels);
        w.key("frame_ms");       w.valueInt(sc.frame_ms);
        w.key("sample_rate");    w.valueInt(sc.sample_rate);
        w.key("source");         w.valueStr(streamSourceToStr(sc.source));
        w.key("tone_freq_hz");   w.valueFloat(sc.tone_freq_hz);
        w.key("tone_amplitude"); w.valueFloat(sc.tone_amplitude);
        w.key("file_path");      w.valueStr(sc.file_path);
        w.key("input_device");   w.valueInt(sc.input_device);
        w.key("input_device_name"); w.valueStr(sc.input_device_name);
        w.key("opus_dred_frames"); w.valueInt(sc.opus_dred_frames);
        // Opus application (encoder mode) + Mid/Side split — both change the
        // built encoder, so dropping them silently reverted VoIP/LowDelay
        // streams to Audio and any custom M/S split to the default on load.
        w.key("app");            w.valueInt(static_cast<int>(sc.app));
        w.endObject();
    }
    w.endArray();

    // ---- Presets ----
    // Each slot stores a COMPLETE (OFDMParams, FrameParams, ModemConfig)
    // triple, exactly what AppState::saveToPreset() captures. The block used
    // to persist 16 hand-picked keys, so AFC / squelch / RX gain / AGC
    // tuning saved into a slot came back at struct defaults after a
    // restart. The layout stays flat for backward compatibility with
    // configs written by earlier builds.
    w.key("presets"); w.beginArray();
    for (size_t i = 0; i < NUM_PRESETS; ++i) {
        auto& p = state.presets[i];
        w.beginObject();
        w.key("name");      w.valueStr(p.name);
        w.key("valid");     w.valueBool(p.valid);
        if (p.valid) {
            detail::writeOFDMFields(w, p.ofdm);
            detail::writeFrameFields(w, p.frame);
            detail::writeModemFields(w, p.modem, p.ofdm.sample_rate, /*flat=*/true);
            w.key("stereo_streams"); w.beginArray();
            for (size_t k = 0; k < MAX_STREAMS; ++k)
                if ((p.stereo_streams >> k) & 1u) w.valueInt(static_cast<int>(k));
            w.endArray();
        }
        w.endObject();
    }
    w.endArray();

    w.endObject();
    return w.result();
}

// =========================================================================
// Deserialize JSON string → AppState config
// =========================================================================

/** True for a reader message that means the file is wrong, not merely out of
 *  range: a value of the wrong type, an enum word the build does not know, a
 *  required key that is missing, a section of the wrong shape. A range
 *  problem is repaired (clamped) and reported as a note; these are refused. */
inline bool isRefusal(const std::string& msg) {
    static const char* const marks[] = {
        ": not a finite number", ": not a boolean", ": not a string",
        ": unknown value '", ": not an object", ": not an array", ": missing",
        ": not a positive number", ": not allowed",
        ": must be a whole number", ": cannot be placed"
    };
    for (const char* m : marks)
        if (msg.find(m) != std::string::npos) return true;
    return false;
}

namespace detail {

/** Copy every persisted configuration field (not the live measurements, the
 *  alarm log, or the mutex). */
inline void copyConfigFields(AppState& d, const AppState& s) {
    d.ofdm   = s.ofdm;
    d.frame  = s.frame;
    d.modem  = s.modem;
    d.device_rate_automatic = s.device_rate_automatic;
    d.plan1  = s.plan1;
    d.carrier2 = s.carrier2;
    d.carrier1_tx_route = s.carrier1_tx_route;
    d.carrier1_rx_route = s.carrier1_rx_route;
    d.carrier1_injection_percent = s.carrier1_injection_percent;
    d.routing = s.routing;
    d.calibration = s.calibration;
    d.presets = s.presets;
    d.active_preset_slot = s.active_preset_slot;
    d.preset_modified    = s.preset_modified;
    d.alarm_thresh = s.alarm_thresh;
    d.tx_enabled   = s.tx_enabled;
    d.tx_gain_db   = s.tx_gain_db;
    d.stream_configs = s.stream_configs;
    std::memcpy(d.station_name, s.station_name, sizeof d.station_name);
    d.rx_streams_off = s.rx_streams_off;
    d.link_budget = s.link_budget;
    // The spectrum analyzer runs at carrier 1's OFDM rate, so the axis does too
    // (a planned carrier's OFDM rate can be below the device rate).
    d.spectrum.initFreqs(static_cast<float>(d.ofdm.sample_rate));
}

/** Read a "segments" / "keep_out" array of {low_hz, high_hz}. */
inline void readSegments(const JsonValue& obj, const char* key,
                         std::vector<BandSegment>& out, const std::string& ctx,
                         std::vector<std::string>& errors) {
    if (!obj.has(key)) return;
    const JsonValue& a = obj.at(key);
    if (a.type != JsonValue::Array) {
        cfgErr(errors, ctx + key + ": not an array, expected a list of {low_hz, high_hz}");
        return;
    }
    out.clear();
    for (size_t i = 0; i < a.arr.size(); ++i) {
        const JsonValue& s = a.arr[i];
        const std::string name = ctx + key + "[" + std::to_string(i) + "]";
        const std::string c = name + " ";
        if (s.type != JsonValue::Object) {
            cfgErr(errors, name + ": not an object, expected {low_hz, high_hz}");
            continue;
        }
        BandSegment b;
        for (const char* k : {"low_hz", "high_hz"})
            if (!s.has(k)) cfgErr(errors, c + k + ": missing");
        readNumber(s, "low_hz",  -1e12, 1e12, b.f_low_hz,  c.c_str(), errors);
        readNumber(s, "high_hz", -1e12, 1e12, b.f_high_hz, c.c_str(), errors);
        out.push_back(b);
    }
}

/** The largest image rejection a file may state, dB (a receive chain does not reach
 *  more; a larger number is a typing error). */
constexpr double kIqImageRejectionMaxDb = 200.0;
/** The largest level of a keep-out relative to the carrier a file may state, dB. */
constexpr double kKeepOutLevelMaxDb = 200.0;

/** Read "keep_out_level_db": one number (dB relative to the carrier) or null per
 *  keep_out entry; absent = none stated. A wrong type, a wrong length, or a
 *  number out of range is a refusal. The result is padded to `count` with NaN. */
inline void readKeepOutLevels(const JsonValue& pv, size_t count, std::vector<double>& out,
                              const std::string& ctx, std::vector<std::string>& errors) {
    out.clear();
    if (!pv.has("keep_out_level_db")) return;
    const JsonValue& a = pv.at("keep_out_level_db");
    if (a.type != JsonValue::Array) {
        cfgErr(errors, ctx + "keep_out_level_db: not an array; expected one level in dB or "
                             "null per keep_out entry");
        return;
    }
    if (a.arr.size() != count) {
        cfgErr(errors, ctx + "keep_out_level_db: not an array of one level per keep_out entry (" +
                           std::to_string(a.arr.size()) + " levels for " + std::to_string(count) +
                           " keep-out bands)");
        return;
    }
    std::vector<double> v(count, std::nan(""));
    bool ok = true;
    for (size_t i = 0; i < a.arr.size(); ++i) {
        const JsonValue& e = a.arr[i];
        if (e.type == JsonValue::Null) continue;
        const std::string name = ctx + "keep_out_level_db[" + std::to_string(i) + "]";
        if (!e.isFiniteNumber()) {
            cfgErr(errors, name + ": not a finite number; use a level in dB or null");
            ok = false;
        } else if (std::fabs(e.n) > kKeepOutLevelMaxDb) {
            cfgErr(errors, name + ": not a finite number within " + numToStr(kKeepOutLevelMaxDb) +
                               " dB either way (it is " + numToStr(e.n) + ")");
            ok = false;
        } else {
            v[i] = e.n;
        }
    }
    if (ok) out = std::move(v);
}

inline void readPlanSpec(const JsonValue& pv, CarrierSpec& spec, const std::string& ctx,
                         std::vector<std::string>& errors) {
    spec = CarrierSpec{};
    for (const char* k : {"segments", "subcarrier_spacing_hz", "cp_duration_s"})
        if (!pv.has(k)) cfgErr(errors, ctx + k + ": missing");
    readSegments(pv, "segments", spec.segments, ctx, errors);
    readSegments(pv, "keep_out", spec.keep_out, ctx, errors);
    readKeepOutLevels(pv, spec.keep_out.size(), spec.keep_out_level_db, ctx, errors);
    readFloat(pv, "subcarrier_spacing_hz", 0.0, 1e12, spec.subcarrier_spacing_hz, ctx.c_str(), errors);
    readFloat(pv, "cp_duration_s",         0.0, 1e6,  spec.cp_duration_s,         ctx.c_str(), errors);
    readEnum (pv, "route", spec.route, strToRouteChecked, ctx.c_str(), errors);
    if (pv.has("iq_image_rejection_db")) {
        const JsonValue& iv = pv.at("iq_image_rejection_db");
        if (spec.route != CarrierRoute::IQPair) {
            cfgErr(errors, ctx + "iq_image_rejection_db: not allowed on a real-IF plan, where "
                           "there is no I/Q image; remove it or set the route to an I/Q pair");
        } else if (!iv.isFiniteNumber()) {
            cfgErr(errors, ctx + "iq_image_rejection_db: not a finite number of dB");
        } else if (!(iv.n > 0.0 && iv.n <= kIqImageRejectionMaxDb)) {
            cfgErr(errors, ctx + "iq_image_rejection_db: not a positive number of dB up to " +
                           numToStr(kIqImageRejectionMaxDb) + " (it is " + numToStr(iv.n) + ")");
        } else {
            spec.iq_image_rejection_db = iv.n;
        }
    }
    if (pv.has("center_hz")) {
        double c = 0.0;
        if (readNumber(pv, "center_hz", -1e12, 1e12, c, ctx.c_str(), errors))
            spec.center_hz = c;
    }
    readFloat(pv, "cfo_acquisition_range_hz", 0.0, 1e12, spec.cfo_acquisition_range_hz,
              ctx.c_str(), errors);
    readInt  (pv, "pilot_spacing", 0, 255, spec.pilot_spacing, ctx.c_str(), errors);
    readFloat(pv, "pilot_boost_db", -60.0, 60.0, spec.pilot_boost_db, ctx.c_str(), errors);
}

/** Read one entry of "carriers" into the carrier's fields.
 *  @param index        0 = carrier 1, 1 = carrier 2
 *  @param device_rate  the rate a plan is derived at
 *  @param stream_mask  carrier 2 only
 *  @return false with `fatal` set when the carrier cannot be built (a plan
 *          that does not derive, a plan beside its own derived fields, a
 *          stream that does not exist); the caller refuses the file. Reader
 *          messages go to `errors`. */
inline bool readCarrier(const JsonValue& cv, size_t index, uint32_t device_rate,
                        OFDMParams& o, FrameParams& f, double& center,
                        std::optional<CarrierSpec>& plan, uint32_t* stream_mask,
                        ChannelRoute& tx_route, ChannelRoute& rx_route,
                        double& injection_percent,
                        std::vector<std::string>& errors, std::string& fatal) {
    const std::string who = "carrier " + std::to_string(index + 1);
    const std::string ctx = who + " ";
    if (cv.type != JsonValue::Object) {
        fatal = who + ": not an object";
        return false;
    }
    readOFDMUserFields(cv, o, ctx.c_str(), errors);
    readBool(cv, "normalize_level", o.normalize_level, ctx.c_str(), errors);
    readFrameFields(cv, f, ctx.c_str(), errors);
    readFrameProfile(cv, f, ctx, errors);

    if (cv.has("plan")) {
        for (const char* k : {"center_hz", "fft_size", "pilot_spacing", "pilot_boost",
                              "dc_null", "sample_rate", "guard_left", "guard_right",
                              "signal_bw"}) {
            if (cv.has(k)) {
                // Touch it so it is not also reported as unknown.
                (void)cv.at(k);
                fatal = who + " has a plan and also carries " + k +
                        ", which the plan derives; keep one of the two";
                return false;
            }
        }
        const JsonValue& pv = cv.at("plan");
        if (pv.type != JsonValue::Object) {
            fatal = who + " plan: not an object";
            return false;
        }
        CarrierSpec spec;
        std::vector<std::string> perr;
        readPlanSpec(pv, spec, ctx + "plan ", perr);
        for (const std::string& e : perr) {
            if (isRefusal(e) && fatal.empty()) fatal = e;
            cfgErr(errors, e);
        }
        if (!fatal.empty()) return false;
        const CarrierPlan p = limitOfdmRate(derivePlan(device_rate, spec), index);
        if (!p.ok) {
            fatal = "Carrier " + std::to_string(index + 1) + "'s plan is refused at the "
                    "device rate of " + std::to_string(device_rate) + " Hz: " + p.refusal;
            return false;
        }
        // What the plan derives now, against what it derived when the file was
        // written (the "derived" stamp). The file holds the plan, not its
        // numerology, so a build that derives it differently changes the
        // carrier's FFT size, rate, or center; say so, because frames
        // captured under the old numerology do not decode with the new.
        if (pv.has("derived")) {
            const JsonValue& dv = pv.at("derived");
            if (dv.type == JsonValue::Object) {
                const std::string dctx = ctx + "plan derived ";
                double fft = 0.0, cp = 0.0, rate = 0.0, ctr = 0.0;
                const bool has_fft  = readNumber(dv, "fft_size", 1.0, 1e9, fft, dctx.c_str(), errors);
                const bool has_cp   = readNumber(dv, "cp_samples", 0.0, 1e9, cp, dctx.c_str(), errors);
                const bool has_rate = readNumber(dv, "ofdm_rate_hz", 1.0, 1e12, rate, dctx.c_str(), errors);
                const bool has_ctr  = readNumber(dv, "center_hz", -1e12, 1e12, ctr, dctx.c_str(), errors);
                std::string diff;
                const auto add = [&diff](const std::string& s) {
                    diff += (diff.empty() ? "" : ", ") + s;
                };
                if (has_fft && static_cast<size_t>(std::llround(fft)) != p.ofdm.fft_size)
                    add("FFT size " + numToStr(fft) + " is now " + std::to_string(p.ofdm.fft_size));
                if (has_cp && static_cast<size_t>(std::llround(cp)) != p.ofdm.cpLength())
                    add("cyclic prefix " + numToStr(cp) + " samples is now " +
                        std::to_string(p.ofdm.cpLength()));
                if (has_rate && std::fabs(rate - p.ofdm_rate_hz) > 1e-6 * std::max(1.0, rate))
                    add("OFDM rate " + numToStr(rate) + " Hz is now " + numToStr(p.ofdm_rate_hz) + " Hz");
                if (has_ctr && std::fabs(ctr - p.center_hz) > 1e-6 * std::max(1.0, std::fabs(ctr)))
                    add("center " + numToStr(ctr) + " Hz is now " + numToStr(p.center_hz) + " Hz");
                double pspace = 0.0, pboost = 0.0;
                if (readNumber(dv, "pilot_spacing", 0.0, 1e9, pspace, dctx.c_str(), errors) &&
                    static_cast<size_t>(std::llround(pspace)) != static_cast<size_t>(p.ofdm.pilot_spacing))
                    add("pilot spacing " + numToStr(pspace) + " is now " +
                        std::to_string(p.ofdm.pilot_spacing));
                if (readNumber(dv, "pilot_boost_db", -1e3, 1e3, pboost, dctx.c_str(), errors) &&
                    std::fabs(pboost - static_cast<double>(p.ofdm.pilot_boost_db)) > 1e-4)
                    add("pilot boost " + numToStr(pboost) + " dB is now " +
                        numToStr(static_cast<double>(p.ofdm.pilot_boost_db)) + " dB");
                if (dv.has("dc_null") && dv.at("dc_null").type == JsonValue::Bool &&
                    dv.at("dc_null").b != p.ofdm.dc_null)
                    add(std::string("DC null ") + (p.ofdm.dc_null ? "was off and is now on"
                                                                   : "was on and is now off"));
                if (dv.has("runs") && dv.at("runs").type == JsonValue::Array) {
                    const auto& ra = dv.at("runs").arr;
                    bool same = ra.size() == p.ofdm.explicit_runs.size();
                    for (size_t k = 0; same && k < ra.size(); ++k) {
                        double ff = 0.0, cnt = 0.0;
                        if (ra[k].type != JsonValue::Object ||
                            !readNumber(ra[k], "first_freq", -1e9, 1e9, ff, dctx.c_str(), errors) ||
                            !readNumber(ra[k], "count", 0.0, 1e9, cnt, dctx.c_str(), errors) ||
                            std::llround(ff) != static_cast<long long>(p.ofdm.explicit_runs[k].first_freq) ||
                            static_cast<size_t>(std::llround(cnt)) != p.ofdm.explicit_runs[k].count)
                            same = false;
                    }
                    if (!same) add("the run list of active subcarriers is not the one it was saved with");
                }
                if (!diff.empty())
                    cfgErr(errors, "Carrier " + std::to_string(index + 1) + "'s plan derives "
                           "different numerology than when the file was saved (" + diff +
                           "); captures made with the old numerology do not decode with the new");
            }
        }
        // A band that holds 0 Hz is centered on the tuned frequency whatever
        // center_hz says; the stored value is not used.
        if (spec.route == CarrierRoute::IQPair && spec.center_hz.has_value() &&
            p.center_hz != *spec.center_hz && p.ofdm_rate_hz > 0.0)
            cfgErr(errors, "Carrier " + std::to_string(index + 1) + "'s plan stores center_hz " +
                   numToStr(*spec.center_hz) + " Hz, but its I/Q band is centered at " +
                   numToStr(p.center_hz) + " Hz; the stored value is not used");
        applyPlanNumerology(o, p.ofdm);
        center = p.center_hz;
        plan = spec;
    } else {
        o.explicit_runs.clear();
        o.cp_samples = 0;
        plan.reset();
        readNumber(cv, "center_hz", 0.0, 1e12, center, ctx.c_str(), errors);
        readOFDMNumerologyFields(cv, o, ctx.c_str(), errors);
        if (index == 1)
            readFloat(cv, "signal_bw", 0.0, 1000000.0, o.target_bw_hz, ctx.c_str(), errors);
    }

    if (stream_mask && cv.has("streams")) {
        const JsonValue& a = cv.at("streams");
        if (a.type != JsonValue::Array) {
            cfgErr(errors, ctx + "streams: not an array, expected a list of stream numbers");
        } else {
            uint32_t mask = 0;
            for (size_t i = 0; i < a.arr.size(); ++i) {
                const JsonValue& e = a.arr[i];
                if (!e.isFiniteNumber()) {
                    cfgErr(errors, ctx + "streams[" + std::to_string(i) +
                           "]: not a finite number");
                    continue;
                }
                if (e.n != std::floor(e.n) || e.n < 0.0 ||
                    e.n >= static_cast<double>(MAX_STREAMS)) {
                    fatal = who + " streams[" + std::to_string(i) + "]: " + numToStr(e.n) +
                            " is not a stream number (0 to " +
                            std::to_string(MAX_STREAMS - 1) + ")";
                    return false;
                }
                mask |= (1u << static_cast<unsigned>(e.n));
            }
            *stream_mask = mask;
        }
    }

    // Routes and injection: absent keys leave the caller's defaults.
    const struct { const char* key; ChannelRoute* dst; } routes[2] = {
        {"tx_route", &tx_route}, {"rx_route", &rx_route}};
    for (const auto& rt : routes) {
        if (!cv.has(rt.key)) continue;
        const JsonValue& v = cv.at(rt.key);
        if (v.type != JsonValue::String) {
            fatal = who + " " + rt.key + ": not a string; write real(<channel>) or "
                    "iq(<I channel>,<Q channel>)";
            return false;
        }
        ChannelRoute parsed;
        std::string why;
        if (!parseRoute(v.s, parsed, why)) {
            while (!why.empty() && why.back() == '.') why.pop_back();
            fatal = who + " " + rt.key + ": " + why;
            return false;
        }
        *rt.dst = parsed;
    }
    readClamped(cv, "injection_percent", 0.0, 100.0, injection_percent, ctx.c_str(), errors);
    return true;
}

/** Keys of the document no reader asked for, as dotted paths. */
inline void collectUnreadKeys(const JsonValue& v, const std::string& path,
                              std::vector<std::string>& out) {
    if (v.type == JsonValue::Object) {
        for (const auto& kv : v.obj) {
            const std::string p = path.empty() ? kv.first : path + "." + kv.first;
            if (!kv.second.touched) {
                if (out.size() < json_limits::MAX_ERRORS) out.push_back(p);
            } else {
                collectUnreadKeys(kv.second, p, out);
            }
        }
    } else if (v.type == JsonValue::Array) {
        for (size_t i = 0; i < v.arr.size(); ++i)
            collectUnreadKeys(v.arr[i], path + "[" + std::to_string(i) + "]", out);
    }
}

} // namespace detail

/**
 * Parse `json` and apply it to `state`, all or nothing.
 *
 * The document is read into a scratch copy of `state` and checked there; only
 * a configuration that passes every check is copied back. On false, `state`
 * is exactly as it was and `refusal` holds one sentence naming the position
 * or the field. A configuration that loads never keys the transmitter:
 * state.tx_enabled is false afterward whatever the file says.
 *
 * Refused: a file that is not one complete JSON document (cut off, text after
 * the end, a duplicate key, a malformed number or string); a version this
 * build does not read; a section or field of the wrong type; an enum word it
 * does not know; a carrier plan that derivePlan() refuses (its own sentence is
 * in `refusal`; the carrier's numerology is never substituted); two carriers
 * that overlap or disagree on rate or route; a whole-number key that holds a
 * fraction, a value outside its range, or a non-number; a center and bandwidth
 * that cannot be placed together; a state the engine's start rule refuses
 * (carriersProblem, with its sentence).
 *
 * Repaired, and listed in `notes`: a decimal number outside its range, and a
 * parameter the validators below replace by a fixed value. Every repair
 * reaches its final value in one pass, so loading, saving, and loading again
 * gives the same state and the same file. Also noted: keys no reader asked
 * for, and a file that asked for transmit on.
 *
 * Modem settings: what the file does not give takes the default of ModemConfig,
 * in every version and never what `state` held, so that a file means the same
 * thing every time. A carrier's own plan or center_hz still places it. A file
 * with no modem section says so in `notes`.
 *
 * Versions: 5 is what is written. 4 is read like 5, except that a pinned frame
 * length is dropped with a note. 2 and 3 are read as one carrier with no
 * plan in carrier 1 (the guard-based compatibility fill); version-2 filter
 * tap counts are translated as before.
 */
inline bool loadConfigDocument(const std::string& json, AppState& state,
                               std::vector<std::string>& notes, std::string& refusal) {
    refusal.clear();
    try {
        bool parsed = true;
        std::string perr;
        const JsonValue root = JsonReader::parse(json, &parsed, &perr);
        if (!parsed) {
            refusal = "The configuration file is not valid JSON: " + perr + ".";
            return false;
        }
        if (root.type != JsonValue::Object) {
            refusal = "The configuration file's top level is not an object.";
            return false;
        }

        // Version check: this build writes kConfigVersion and still reads 2
        // to 4. A file with no version key is a version-2 file.
        int file_version = 2;
        if (root.has("version")) {
            const JsonValue& vv = root.at("version");
            if (!vv.isFiniteNumber() || vv.n != std::floor(vv.n)) {
                refusal = "version: not a whole number.";
                return false;
            }
            if (vv.n != 2.0 && vv.n != 3.0 && vv.n != 4.0 &&
                vv.n != static_cast<double>(kConfigVersion)) {
                refusal = "Configuration version " + numToStr(vv.n) +
                          " is not supported (this build reads versions 2, 3, 4, and " +
                          std::to_string(kConfigVersion) + ").";
                return false;
            }
            file_version = static_cast<int>(vv.n);
        }

        auto scratch = std::make_unique<AppState>();
        detail::copyConfigFields(*scratch, state);
        AppState& st = *scratch;
        std::vector<std::string> errs;
        std::string fatal;

        // Wiring and calibration come from the file alone: a file without
        // these keys loads to the defaults (one mixed channel, routes real(0),
        // no injection, no pass-through), whatever the state held before.
        st.carrier1_tx_route = ChannelRoute{};
        st.carrier1_rx_route = ChannelRoute{};
        st.carrier1_injection_percent = 0.0;
        st.routing = RoutingSettings{};
        st.calibration = CalibrationSettings{};
        st.carrier2.tx_route = ChannelRoute{};
        st.carrier2.rx_route = ChannelRoute{};
        st.carrier2.injection_percent = 0.0;
        // So do these: what the file leaves out, in whole or in part, loads to
        // the defaults of a new session.
        {
            const auto fresh = std::make_unique<AppState>();
            st.tx_gain_db         = fresh->tx_gain_db;
            st.link_budget        = fresh->link_budget;
            st.alarm_thresh       = fresh->alarm_thresh;
            st.stream_configs     = fresh->stream_configs;
            st.presets            = fresh->presets;
            st.active_preset_slot = fresh->active_preset_slot;
            std::memcpy(st.station_name, fresh->station_name, sizeof st.station_name);
            st.rx_streams_off     = fresh->rx_streams_off;
        }

        auto section = [&](const char* key) -> const JsonValue* {
            if (!root.has(key)) return nullptr;
            const JsonValue& v = root.at(key);
            if (v.type != JsonValue::Object) {
                cfgErr(errs, std::string(key) + ": not an object, expected {...}");
                return nullptr;
            }
            return &v;
        };

        // ---- Active config ----
        readInt (root, "active_preset", -1, static_cast<double>(NUM_PRESETS) - 1.0,
                 st.active_preset_slot, "", errs);
        // Read so a typed-wrong value is caught, then dropped: a file never
        // keys the transmitter.
        bool file_asked_tx = false;
        readBool(root, "tx_enabled", file_asked_tx, "", errs);
        readFloat(root, "tx_gain_db", -200.0, 200.0, st.tx_gain_db, "", errs);

        // The modem settings start from their defaults, so a field the file
        // does not give is never what the session held. None of them names a
        // device: the audio and monitor devices are not part of ModemConfig.
        st.modem = ModemConfig{};
        st.frame.layered_mode = st.carrier2.frame.layered_mode = 0;
        st.frame.preambles = st.carrier2.frame.preambles = FrameParams{}.preambles;
        if (!root.has("modem"))
            cfgErr(errs, "the file has no modem section: using the default modem settings");

        if (file_version < 4) {
            // Older files carry the rate they were made with: explicit.
            st.device_rate_automatic = false;
            if (const JsonValue* o = section("ofdm"))
                detail::readOFDMFields(*o, st.ofdm, "", errs);
            st.frame.profile_long_syms = 0;
            if (const JsonValue* f = section("frame"))
                detail::readFrameFields(*f, st.frame, "", errs);
            if (const JsonValue* m = section("modem"))
                detail::readModemFields(*m, st.modem, /*flat=*/false,
                                        st.ofdm.sample_rate, file_version, "", errs);
            // The compatibility fill: one guard-based carrier, no plan.
            st.ofdm.explicit_runs.clear();
            st.ofdm.cp_samples = 0;
            st.plan1.reset();
            st.carrier2 = CarrierState{};
        } else {
            // The device section follows the rule for every section a file
            // can leave out: its fields take the defaults, with a note, and
            // never what the session held before. The defaults are the
            // converters' own rate (Automatic) with 48000 Hz as the last rate
            // in force and no rate adaptation.
            st.device_rate_automatic = true;
            const JsonValue* d = section("device");
            if (d == nullptr) {
                cfgErr(errs, "the file has no device section: using Automatic as "
                             "the device rate, with 48000 Hz as the last rate in "
                             "force");
            } else {
                if (d->has("sample_rate")) {
                    readInt(*d, "sample_rate", 0, 1000000, st.modem.sample_rate, "device ", errs);
                } else {
                    cfgErr(errs, "device sample_rate is absent: using 48000 Hz");
                }
                // "automatic": true marks a rate that follows the devices;
                // modem.sample_rate stays the rate in force. A device section
                // without the key (every file written before it existed)
                // holds a rate chosen by hand, whatever the state held before.
                st.device_rate_automatic = false;
                if (d->has("automatic")) {
                    const JsonValue& av = d->at("automatic");
                    if (av.type != JsonValue::Bool) {
                        refusal = "Not loaded: device automatic must be true or "
                                  "false; write true to follow the devices' own "
                                  "rate or false to hold the sample_rate given.";
                        return false;
                    }
                    st.device_rate_automatic = av.b;
                }
                detail::readModemResamplerFields(*d, st.modem, "device ", errs);
            }
            if (const JsonValue* m = section("modem"))
                detail::readModemRestFields(*m, st.modem, file_version, "", errs);

            // A plan is derived at the device rate, so settle the rate first.
            if (st.modem.sample_rate == 0) {
                refusal = "device sample_rate: 0 is not a rate.";
                return false;
            }
            if (!isSupportedSampleRate(st.modem.sample_rate) && st.device_rate_automatic) {
                // With Automatic on the stored rate is only the last rate in
                // force, and nothing may be derived from a rate this build
                // would have to snap: a band plan derived at another rate
                // reads back as other numerology.
                refusal = "Not loaded: device sample_rate " +
                          std::to_string(st.modem.sample_rate) +
                          " Hz is not a rate this build runs at. Write " +
                          supportedSampleRatesText() + " Hz.";
                return false;
            }
            if (!isSupportedSampleRate(st.modem.sample_rate)) {
                const uint32_t snapped = nearestSupportedSampleRate(st.modem.sample_rate);
                cfgErr(errs, "device sample_rate " + std::to_string(st.modem.sample_rate) +
                       " Hz is not a supported rate, using " + std::to_string(snapped) + " Hz");
                st.modem.sample_rate = snapped;
            }

            if (!root.has("carriers")) {
                refusal = "carriers: missing (a file of this version lists one or two carriers).";
                return false;
            }
            const JsonValue& ca = root.at("carriers");
            if (ca.type != JsonValue::Array) {
                refusal = "carriers: not an array.";
                return false;
            }
            if (ca.arr.empty() || ca.arr.size() > 2) {
                refusal = "carriers holds " + std::to_string(ca.arr.size()) +
                          " entries; a file lists one or two.";
                return false;
            }
            {
                // Every key of a carrier entry is optional, and one the entry lacks
                // takes the default of its field, never the session's value: the
                // same start a listed carrier 2 has. Only the target bandwidth is
                // kept, because it is not a key of the entry (the modem section's
                // signal_bw sets it).
                OFDMParams o;
                o.target_bw_hz = st.ofdm.target_bw_hz;
                FrameParams f;
                // Wiring a file does not state is the default, not the session's.
                st.carrier1_tx_route = ChannelRoute{};
                st.carrier1_rx_route = ChannelRoute{};
                st.carrier1_injection_percent = 0.0;
                double center = static_cast<double>(st.modem.center_freq);
                std::optional<CarrierSpec> plan;
                if (!detail::readCarrier(ca.arr[0], 0, st.modem.sample_rate, o, f, center,
                                         plan, nullptr, st.carrier1_tx_route,
                                         st.carrier1_rx_route, st.carrier1_injection_percent,
                                         errs, fatal)) {
                    refusal = "Not loaded: " + fatal + ".";
                    return false;
                }
                st.ofdm = o;
                st.frame = f;
                st.modem.center_freq = static_cast<float>(center);
                st.plan1 = plan;
            }
            if (ca.arr.size() == 2) {
                // A listed carrier 2 starts from the defaults: a key its entry
                // lacks (streams, routes, injection, frame shape) is not
                // whatever an earlier session left there.
                CarrierState c2;
                c2.enabled = true;
                if (!detail::readCarrier(ca.arr[1], 1, st.modem.sample_rate, c2.ofdm,
                                         c2.frame, c2.center_hz, c2.plan, &c2.stream_mask,
                                         c2.tx_route, c2.rx_route, c2.injection_percent,
                                         errs, fatal)) {
                    refusal = "Not loaded: " + fatal + ".";
                    return false;
                }
                st.carrier2 = c2;
            } else {
                st.carrier2 = CarrierState{};
            }

            // ---- Device channels and pass-through ----
            if (const JsonValue* rt = section("routing")) {
                RoutingSettings& r = st.routing;
                auto wholeCount = [&](const char* key, uint16_t& dst) -> bool {
                    if (!rt->has(key)) return true;
                    const JsonValue& v = rt->at(key);
                    if (!v.isFiniteNumber() || v.n != std::floor(v.n) || v.n < 0.0 ||
                        v.n > static_cast<double>(routing::kMaxChannels)) {
                        refusal = std::string("Not loaded: routing ") + key +
                                  ": must be a whole number from 0 to " +
                                  std::to_string(routing::kMaxChannels) + " (the file has " +
                                  (v.isFiniteNumber() ? numToStr(v.n)
                                                      : std::string("a value that is not a number")) +
                                  ").";
                        return false;
                    }
                    dst = static_cast<uint16_t>(v.n);
                    return true;
                };
                if (!wholeCount("capture_channels", r.capture_channels)) return false;
                if (!wholeCount("playback_channels", r.playback_channels)) return false;
                if (rt->has("pass_through")) {
                    const JsonValue& pa = rt->at("pass_through");
                    if (pa.type != JsonValue::Array) {
                        refusal = "Not loaded: routing pass_through: not an array; give a list "
                                  "of {capture, playback, delay_samples} entries.";
                        return false;
                    }
                    if (pa.arr.size() > routing::kMaxChannels) {
                        refusal = "Not loaded: routing pass_through lists " +
                                  std::to_string(pa.arr.size()) + " entries; at most " +
                                  std::to_string(routing::kMaxChannels) +
                                  " are possible, one per playback channel.";
                        return false;
                    }
                    for (size_t i = 0; i < pa.arr.size(); ++i) {
                        const JsonValue& e = pa.arr[i];
                        const std::string name = "routing pass_through[" + std::to_string(i) + "]";
                        if (e.type != JsonValue::Object) {
                            refusal = "Not loaded: " + name + ": not an object; write "
                                      "{\"capture\": 0, \"playback\": 0, \"delay_samples\": 0}.";
                            return false;
                        }
                        PassThroughEntry pe;
                        for (const char* k : {"capture", "playback", "delay_samples"}) {
                            if (!e.has(k)) {
                                refusal = "Not loaded: " + name + " " + k + ": missing; an "
                                          "entry needs capture, playback, and delay_samples.";
                                return false;
                            }
                            const JsonValue& v = e.at(k);
                            if (!v.isFiniteNumber() || v.n != std::floor(v.n)) {
                                refusal = "Not loaded: " + name + " " + k + ": not a whole number.";
                                return false;
                            }
                            const bool is_delay = (std::strcmp(k, "delay_samples") == 0);
                            if (!is_delay && (v.n < 0.0 || v.n >= 65536.0)) {
                                refusal = "Not loaded: " + name + " " + k + ": " + numToStr(v.n) +
                                          " is not a channel number (0 to " +
                                          std::to_string(routing::kMaxChannels - 1) + ").";
                                return false;
                            }
                            if (is_delay) {
                                const double hi = static_cast<double>(routing::kMaxPassThroughDelay);
                                if (v.n < 0.0 || v.n > hi) {
                                    refusal = "Not loaded: " + name + " delay_samples: must be "
                                              "a whole number from 0 to " + numToStr(hi) +
                                              " (the file has " + numToStr(v.n) + ").";
                                    return false;
                                }
                                pe.delay_samples = static_cast<uint32_t>(v.n);
                            } else if (std::strcmp(k, "capture") == 0) {
                                pe.capture_ch = static_cast<uint16_t>(v.n);
                            } else {
                                pe.playback_ch = static_cast<uint16_t>(v.n);
                            }
                        }
                        r.pass_through.push_back(pe);
                    }
                }
            }

            // ---- Calibration ----
            if (const JsonValue* cb = section("calibration")) {
                CalibrationSettings& c = st.calibration;
                const char* ctx = "calibration ";
                readClamped(*cb, "pilot_injection_percent", 0.0, 100.0,
                            c.pilot_injection_percent, ctx, errs);
                readClamped(*cb, "pilot_hz", 1000.0, 100000.0, c.pilot_hz, ctx, errs);
                readBool(*cb, "spectrum_check", c.spectrum_check, ctx, errs);
                readClamped(*cb, "spectrum_check_s", 0.5, 30.0, c.spectrum_check_s, ctx, errs);
                readClamped(*cb, "tone_level_dbfs_peak", -60.0, 0.0, c.tone_level_dbfs_peak,
                            ctx, errs);
                readClamped(*cb, "full_scale_volts_peak", 0.0, 100.0, c.full_scale_volts_peak,
                            ctx, errs);
            }
        }

        // The "hier" block of earlier files named constellation splits the air
        // interface does not have. It is read and dropped, with a note when it
        // was switched on.
        if (root.has("hier")) {
            const JsonValue& h = root.at("hier");
            if (h.type == JsonValue::Object) {
                bool was_on = false;
                if (h.has("enabled")) {
                    const JsonValue& e = h.at("enabled");
                    was_on = e.type == JsonValue::Bool && e.b;
                }
                for (const char* k : {"mode", "alpha", "hp_bits", "lp_bits"})
                    if (h.has(k)) (void)h.at(k);
                if (was_on)
                    cfgErr(notes, "hier: this setting no longer exists and was dropped; choose "
                                  "stereo on two layers in the transmit panel");
            }
        }

        // ---- Link-budget panel inputs ----
        if (const JsonValue* lb = section("link_budget")) {
            auto& d = st.link_budget;
            const char* ctx = "link_budget.";
            readFloat(*lb, "tx_power_w",    1e-9, 1e9,    d.tx_power_w,    ctx, errs);
            readFloat(*lb, "tx_gain_db",    -60.0, 90.0,  d.tx_gain_db,    ctx, errs);
            readFloat(*lb, "rx_gain_db",    -60.0, 90.0,  d.rx_gain_db,    ctx, errs);
            readFloat(*lb, "cable_loss_db",   0.0, 90.0,  d.cable_loss_db, ctx, errs);
            readFloat(*lb, "freq_mhz",       0.001, 1e6,  d.freq_mhz,      ctx, errs);
            readFloat(*lb, "tx_height_m",     0.0, 1e5,   d.tx_height_m,   ctx, errs);
            readFloat(*lb, "rx_height_m",     0.0, 1e5,   d.rx_height_m,   ctx, errs);
            readInt  (*lb, "terrain_idx",  0, 4,          d.terrain_idx,   ctx, errs);
            readFloat(*lb, "nf_db",           0.0, 60.0,  d.nf_db,         ctx, errs);
            readFloat(*lb, "margin_db",     -60.0, 60.0,  d.margin_db,     ctx, errs);
        }

        // ---- Alarm thresholds ----
        if (const JsonValue* a = section("alarms")) {
            auto& t = st.alarm_thresh;
            const char* ctx = "alarms.";
            readFloat(*a, "snr_low_db",    -60.0, 90.0, t.snr_low_db,    ctx, errs);
            readFloat(*a, "ber_high",        0.0,  1.0, t.ber_high,      ctx, errs);
            readFloat(*a, "evm_high_pct",    0.0, 1000.0, t.evm_high_pct, ctx, errs);
            readFloat(*a, "level_low_db", -120.0,  0.0, t.level_low_db,  ctx, errs);
            readFloat(*a, "level_high_db",-120.0,  0.0, t.level_high_db, ctx, errs);
            readFloat(*a, "agc_ripple_db",   0.0, 90.0, t.agc_ripple_db, ctx, errs);
            readBool (*a, "alarm_sync_loss",  t.alarm_sync_loss,  ctx, errs);
            readBool (*a, "alarm_audio_clip", t.alarm_audio_clip, ctx, errs);
            readBool (*a, "alarm_agc_pump",   t.alarm_agc_pump,   ctx, errs);
        }

        // ---- Names on the air, and what this listener has turned off ----
        readServiceName(root, "station_name", st.station_name, "", errs);
        readStreamSet(root, "listen_off", kServiceMaxStreams, st.rx_streams_off, "", errs);

        // ---- Stream configs ----
        if (root.has("streams")) {
            const JsonValue& sa = root.at("streams");
            if (sa.type != JsonValue::Array) {
                cfgErr(errs, "streams: not an array, expected a list of stream objects");
            } else {
                for (size_t i = 0; i < sa.arr.size() && i < MAX_STREAMS; ++i) {
                    const JsonValue& sv = sa.arr[i];
                    auto& sc = st.stream_configs[i];
                    const std::string ctx_s = "stream " + std::to_string(i) + " ";
                    const char* ctx = ctx_s.c_str();
                    if (sv.type != JsonValue::Object) {
                        cfgErr(errs, "stream " + std::to_string(i) + ": not an object, expected {...}");
                        continue;
                    }
                    readBool (sv, "enabled", sc.enabled, ctx, errs);
                    readServiceName(sv, "name", sc.name, ctx, errs);
                    readInt  (sv, "bitrate_bps", 0, 10000000, sc.bitrate_bps, ctx, errs);
                    readFloat(sv, "weight",      0.0, 10000.0, sc.weight,     ctx, errs);
                    readInt  (sv, "channels",    0, 255,       sc.channels,   ctx, errs);
                    readInt  (sv, "frame_ms",    0, 100000,    sc.frame_ms,   ctx, errs);
                    readInt  (sv, "sample_rate", 0, 1000000,   sc.sample_rate, ctx, errs);
                    detail::readEnum(sv, "source", sc.source, strToStreamSourceChecked,
                                     ctx, errs);
                    readFloat(sv, "tone_freq_hz",   0.0, 1e6, sc.tone_freq_hz,   ctx, errs);
                    readFloat(sv, "tone_amplitude", 0.0, 100.0, sc.tone_amplitude, ctx, errs);
                    readCharArray(sv, "file_path", sc.file_path, sizeof(sc.file_path),
                                  ctx, errs);
                    readInt(sv, "input_device", -1, 1000, sc.input_device, ctx, errs);
                    readCharArray(sv, "input_device_name", sc.input_device_name,
                                  sizeof(sc.input_device_name), ctx, errs);
                    readInt(sv, "opus_dred_frames", 0, 104, sc.opus_dred_frames,
                            ctx, errs);
                    // How a stream's rate is divided between Mid and Side is
                    // fixed: the old setting is read and not used.
                    (void)sv.at("mid_side_split");
                    int app = static_cast<int>(sc.app);
                    readInt(sv, "app", 0, 2, app, ctx, errs);
                    sc.app = static_cast<OpusApplication>(app);
                }
            }
        }

        // ---- Presets ----
        if (root.has("presets")) {
            const JsonValue& pa = root.at("presets");
            if (pa.type != JsonValue::Array) {
                cfgErr(errs, "presets: not an array, expected a list of preset objects");
            } else {
                for (size_t i = 0; i < pa.arr.size() && i < NUM_PRESETS; ++i) {
                    const JsonValue& pv = pa.arr[i];
                    auto& p = st.presets[i];
                    const std::string ctx_s = "preset " + std::to_string(i) + " ";
                    const char* ctx = ctx_s.c_str();
                    if (pv.type != JsonValue::Object) {
                        cfgErr(errs, "preset " + std::to_string(i) + ": not an object, expected {...}");
                        continue;
                    }
                    readCharArray(pv, "name", p.name, sizeof(p.name), ctx, errs);
                    readBool(pv, "valid", p.valid, ctx, errs);
                    if (p.valid) {
                        detail::readOFDMFields(pv, p.ofdm, ctx, errs);
                        detail::readFrameFields(pv, p.frame, ctx, errs);
                        // Flat layout: "sample_rate" is the OFDM rate and the
                        // modem follows it unless "modem_sample_rate" overrides.
                        detail::readModemFields(pv, p.modem, /*flat=*/true,
                                                p.ofdm.sample_rate, file_version,
                                                ctx, errs);
                        readStreamSet(pv, "stereo_streams", MAX_STREAMS, p.stereo_streams, ctx, errs);
                    }
                }
            }
        }

        // ---- Refuse a file that is wrong, before repairing anything ----
        for (const std::string& e : errs) {
            if (isRefusal(e)) {
                refusal = "Not loaded: " + e + ".";
                return false;
            }
        }

        // --- Validation: clamp everything that was loaded, live params AND
        // every preset slot, so a corrupt or hand-edited config can't build
        // an invalid DSP chain. ---
        validateAppState(st, errs);
        for (const std::string& e : errs) {
            if (isRefusal(e)) {
                refusal = "Not loaded: " + e + ".";
                return false;
            }
        }

        // The link layer takes the preamble cadence from the plan and does
        // not read preamble_interval. The field is still read and written so
        // an existing file loads and saves unchanged; say so when a file
        // carries something other than the default.
        {
            const uint32_t def = FrameParams{}.preamble_interval;
            if (st.frame.preamble_interval != def ||
                (st.carrier2.enabled && st.carrier2.frame.preamble_interval != def)) {
                cfgErr(errs, "preamble_interval is not used: the link layer now "
                             "places its preambles on a fixed 1 s cadence, and "
                             "\"preambles\" says which of them are sent");
            }
        }

        {
            // The engine's start rule, with each carrier's fixed mode stated:
            // a file holds one mode per carrier. Any carrier the
            // engine would refuse is refused here with the same sentence.
            const std::string why = carriersProblem(st);
            if (!why.empty()) {
                refusal = "Not loaded: " + why;
                return false;
            }
        }
        {
            const std::string why = routingProblem(st);
            if (!why.empty()) {
                refusal = "Not loaded: " + why;
                return false;
            }
        }

        // The transmitter is never keyed by a file.
        st.tx_enabled = false;
        if (file_asked_tx)
            cfgErr(notes, "the file asked for transmit on; transmit stays off after a load");

        std::vector<std::string> unread;
        detail::collectUnreadKeys(root, "", unread);
        for (const std::string& k : unread)
            cfgErr(notes, "ignored a key this build does not read: " + k);
        for (const std::string& e : errs) cfgErr(notes, e);

        detail::copyConfigFields(state, st);
        return true;
    } catch (const std::exception& e) {
        refusal = std::string("The configuration could not be applied: ") + e.what();
        return false;
    }
}

/**
 * Parse `json` into `state` (see loadConfigDocument for the rules).
 *
 * @param errors  Receives the refusal sentence when the result is false, and
 *                otherwise one message per field that was repaired.
 * @return true when the document loaded. On false `state` is untouched.
 */
inline bool deserializeConfig(const std::string& json, AppState& state,
                              std::vector<std::string>& errors) {
    std::vector<std::string> notes;
    std::string refusal;
    if (!loadConfigDocument(json, state, notes, refusal)) {
        cfgErr(errors, refusal);
        return false;
    }
    for (const std::string& n : notes) cfgErr(errors, n);
    return true;
}

/** Backward-compatible overload that discards the field-level messages. */
inline bool deserializeConfig(const std::string& json, AppState& state) {
    std::vector<std::string> errors;
    return deserializeConfig(json, state, errors);
}

// =========================================================================
// File I/O convenience
// =========================================================================

/**
 * Write the config atomically: serialize to `path`.tmp, flush and close it,
 * confirm the stream is still good AFTER the close, and only then move it
 * over the destination (keeping the previous file as `path`.bak until the
 * move succeeds).
 *
 * The previous version returned f.good() while the data was still buffered —
 * the real write happened in ~ofstream, after the return value had been
 * computed — so a disk-full or removed-volume save reported success while
 * leaving a truncated file where the user's working config had been.
 *
 * A state the file cannot represent (configSaveProblem) is refused before
 * anything is written.
 *
 * @param error  Optional: receives a short reason on failure.
 */
inline bool saveConfigToFile(const AppState& state, const std::string& path,
                             std::string* error = nullptr) {
    auto fail = [&](const std::string& why) {
        if (error) *error = why;
        return false;
    };

    const std::string problem = configSaveProblem(state);
    if (!problem.empty()) return fail(problem);

    // Moving a new file into place would replace a protected one.
    {
        std::error_code ec;
        const auto st = std::filesystem::status(std::filesystem::path(path), ec);
        if (!ec && std::filesystem::is_regular_file(st) &&
            (st.permissions() & std::filesystem::perms::owner_write) == std::filesystem::perms::none)
            return fail("the file is write-protected. Clear its read-only setting, or save "
                        "under another name.");
    }

    const std::string json = serializeConfig(state);
    const std::string tmp  = path + ".tmp";
    const std::string bak  = path + ".bak";

    {
        std::ofstream f(tmp, std::ios::binary | std::ios::trunc);
        if (!f.is_open()) return fail("cannot create the temporary file");
        f.write(json.data(), static_cast<std::streamsize>(json.size()));
        f.flush();
        f.close();                       // the real disk write happens here
        if (!f.good()) {                 // ...so check AFTER the close
            std::remove(tmp.c_str());
            return fail("writing the temporary file failed (disk full?)");
        }
    }

    // Move into place. std::rename cannot overwrite an existing file on
    // Windows, so step the old file aside first and restore it if the move
    // fails — at no point is the only copy of the config a partial file.
    std::remove(bak.c_str());
    const bool had_previous = (std::rename(path.c_str(), bak.c_str()) == 0);
    if (std::rename(tmp.c_str(), path.c_str()) != 0) {
        if (had_previous) std::rename(bak.c_str(), path.c_str());
        std::remove(tmp.c_str());
        return fail("cannot replace the destination file");
    }
    if (had_previous) std::remove(bak.c_str());
    return true;
}

namespace detail {

enum class ReadStatus { Ok, Missing, Failed };

/** Read a config file whole, bounded by json_limits::MAX_INPUT_BYTES. */
inline ReadStatus readConfigFile(const std::string& path, std::string& json,
                                 std::string& error) {
    namespace fs = std::filesystem;
    std::error_code ec;
    const bool exists = fs::exists(fs::path(path), ec);
    if (ec) {
        error = "cannot check " + path + ": " + ec.message();
        return ReadStatus::Failed;
    }
    if (!exists) {
        error = "there is no file at " + path;
        return ReadStatus::Missing;
    }
    if (!fs::is_regular_file(fs::path(path), ec)) {
        error = path + " is not a regular file";
        return ReadStatus::Failed;
    }
    std::ifstream f(path, std::ios::binary);
    if (!f.is_open()) {
        error = "cannot open " + path + " for reading";
        return ReadStatus::Failed;
    }
    // Bound the read: the parser is fed whatever this returns, and a huge
    // file would otherwise be fully materialized before any check runs.
    f.seekg(0, std::ios::end);
    const std::streamoff size = f.tellg();
    if (size < 0) {
        error = "cannot determine the size of " + path;
        return ReadStatus::Failed;
    }
    if (static_cast<uint64_t>(size) > json_limits::MAX_INPUT_BYTES) {
        error = "config file is larger than 4 MiB, refusing to read it";
        return ReadStatus::Failed;
    }
    f.seekg(0, std::ios::beg);
    json.assign(static_cast<size_t>(size), '\0');
    if (size > 0) f.read(&json[0], size);
    if (static_cast<std::streamoff>(f.gcount()) != size) {
        error = "reading " + path + " stopped early";
        return ReadStatus::Failed;
    }
    return ReadStatus::Ok;
}

} // namespace detail

/**
 * Read and parse a config file.
 *
 * @param errors  Optional: receives the refusal sentence, or the field-level
 *                repair messages.
 * @return false when the file is missing, unreadable, or refused; `state` is
 *         untouched then.
 */
inline bool loadConfigFromFile(const std::string& path, AppState& state,
                               std::vector<std::string>* errors = nullptr) {
    std::vector<std::string> local;
    std::vector<std::string>& errs = errors ? *errors : local;

    std::string json, why;
    if (detail::readConfigFile(path, json, why) != detail::ReadStatus::Ok) {
        cfgErr(errs, why);
        return false;
    }
    return deserializeConfig(json, state, errs);
}

// =========================================================================
// Session persistence (start and exit of the application)
// =========================================================================

/** Result of loadSessionState(). */
struct LoadResult {
    enum class Status {
        Loaded,    ///< the file was read and applied
        NoFile,    ///< there is no file: first start, nothing was changed
        Refused    ///< the file is unreadable or invalid: nothing was changed
    };
    Status status = Status::Loaded;
    /// Refused: one sentence naming the field or the position. Empty otherwise.
    std::string message;
    /// Loaded: fields that were repaired (clamped) or ignored. Show them.
    std::vector<std::string> notes;

    bool ok() const { return status != Status::Refused; }
};

/** Save the session. Atomic (see saveConfigToFile). Never writes the
 *  transmit flag. Returns false with a sentence in `error` when the state
 *  cannot be represented or the disk write fails. The caller holds
 *  state.mtx. */
inline bool saveSessionState(const AppState& state, const std::string& path,
                             std::string& error) {
    std::string why;
    if (saveConfigToFile(state, path, &why)) {
        error.clear();
        return true;
    }
    error = why;
    return false;
}

/** Load the session. A missing file is not an error (NoFile). An unreadable
 *  or invalid file leaves `state` untouched (Refused, with the message).
 *  Loading never keys the transmitter: state.tx_enabled is false after a
 *  Loaded result. The caller holds state.mtx. */
inline LoadResult loadSessionState(AppState& state, const std::string& path) {
    LoadResult r;
    std::string json, why;
    switch (detail::readConfigFile(path, json, why)) {
        case detail::ReadStatus::Missing:
            r.status = LoadResult::Status::NoFile;
            return r;
        case detail::ReadStatus::Failed:
            r.status = LoadResult::Status::Refused;
            r.message = why + ".";
            return r;
        case detail::ReadStatus::Ok:
            break;
    }
    if (!loadConfigDocument(json, state, r.notes, r.message)) {
        r.status = LoadResult::Status::Refused;
        r.notes.clear();
        return r;
    }
    r.status = LoadResult::Status::Loaded;
    return r;
}

} // namespace gw
