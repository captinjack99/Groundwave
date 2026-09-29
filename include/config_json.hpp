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
 *     had to change so the caller can tell the user.
 */
#pragma once

#include "app_state.hpp"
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
#include <vector>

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
                default:   ss_ << *p;
            }
        }
        ss_ << '"';
    }

    void valueInt(int64_t v)    { comma(); ss_ << v; }
    void valueBool(bool v)      { comma(); ss_ << (v ? "true" : "false"); }
    void valueFloat(double v)   {
        comma();
        // JSON has no nan/inf literal; "%.8g" would emit "nan"/"inf" which
        // our reader rejects and silently drops the field. Emit 0
        // for any non-finite value so the document stays valid and the
        // field round-trips to a sane default. (#59)
        if (!std::isfinite(v)) v = 0.0;
        char buf[64];
        std::snprintf(buf, sizeof(buf), "%.8g", v);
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

/// Version this build writes. Version 2 files are still read: the only
/// difference is the meaning of the converter-filter tap counts, which the
/// reader translates (see detail::readModemFields).
constexpr int kConfigVersion = 3;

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

    bool has(const char* key) const {
        for (auto& kv : obj) if (kv.first == key) return true;
        return false;
    }
    const JsonValue& at(const char* key) const {
        for (auto& kv : obj) if (kv.first == key) return kv.second;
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
    /** Parse a JSON document.
     *  @param ok  Optional structural result: false when the document
     *             exceeds json_limits::MAX_INPUT_BYTES or nests deeper than
     *             json_limits::MAX_DEPTH. Both abort the parse; the returned
     *             value is then incomplete and must not be trusted. */
    static JsonValue parse(const std::string& json, bool* ok = nullptr) {
        if (json.size() > json_limits::MAX_INPUT_BYTES) {
            if (ok) *ok = false;
            return JsonValue{};
        }
        JsonReader r(json);
        JsonValue v = r.parseValue(0);
        if (ok) *ok = !r.failed_;
        return v;
    }

private:
    explicit JsonReader(const std::string& json) : src_(json), pos_(0) {}

    /** Abandon the parse: mark failure and jump to EOF so every enclosing
     *  loop hits its end-of-input guard and unwinds immediately. */
    void abandon() { failed_ = true; pos_ = src_.size(); }

    void skipWS() {
        while (pos_ < src_.size() && std::isspace(static_cast<unsigned char>(src_[pos_])))
            ++pos_;
    }

    char peek() { skipWS(); return pos_ < src_.size() ? src_[pos_] : '\0'; }
    char next() { skipWS(); return pos_ < src_.size() ? src_[pos_++] : '\0'; }

    JsonValue parseValue(size_t depth) {
        if (depth > json_limits::MAX_DEPTH) { abandon(); return JsonValue{}; }
        char c = peek();
        if (c == '{') return parseObject(depth);
        if (c == '[') return parseArray(depth);
        if (c == '"') return parseString();
        if (c == 't' || c == 'f') return parseBool();
        if (c == 'n') return parseNull();
        return parseNumber();
    }

    JsonValue parseObject(size_t depth) {
        JsonValue v; v.type = JsonValue::Object;
        next(); // '{'
        if (peek() == '}') { next(); return v; }
        while (true) {
            // Truncated input: once we run out of bytes, every helper returns
            // '\0'/empty WITHOUT advancing pos_, so the original `while(true)`
            // spun forever appending empty entries (a malformed-input hang /
            // OOM DoS — surfaced by the #25 fuzz suite). Bail on EOF.
            if (pos_ >= src_.size()) break;
            auto key = parseString();
            next(); // ':'
            auto val = parseValue(depth + 1);
            v.obj.push_back({key.s, std::move(val)});
            if (peek() == '}') { next(); return v; }
            if (pos_ >= src_.size()) break;   // no closing '}' before EOF
            next(); // ','
        }
        return v;
    }

    JsonValue parseArray(size_t depth) {
        JsonValue v; v.type = JsonValue::Array;
        next(); // '['
        if (peek() == ']') { next(); return v; }
        while (true) {
            if (pos_ >= src_.size()) break;   // truncated input: stop at EOF
            v.arr.push_back(parseValue(depth + 1));
            if (peek() == ']') { next(); return v; }
            if (pos_ >= src_.size()) break;   // no closing ']' before EOF
            next(); // ','
        }
        return v;
    }

    JsonValue parseString() {
        JsonValue v; v.type = JsonValue::String;
        next(); // opening '"'
        while (pos_ < src_.size() && src_[pos_] != '"') {
            if (src_[pos_] == '\\') {
                ++pos_;
                if (pos_ < src_.size()) {
                    switch (src_[pos_]) {
                        case '"':  v.s += '"';  break;
                        case '\\': v.s += '\\'; break;
                        case 'n':  v.s += '\n'; break;
                        case 't':  v.s += '\t'; break;
                        default:   v.s += src_[pos_];
                    }
                }
            } else {
                v.s += src_[pos_];
            }
            ++pos_;
        }
        if (pos_ < src_.size()) ++pos_; // closing '"'
        return v;
    }

    JsonValue parseNumber() {
        JsonValue v; v.type = JsonValue::Number;
        skipWS();
        size_t start = pos_;
        if (pos_ < src_.size() && (src_[pos_] == '-' || src_[pos_] == '+')) ++pos_;
        while (pos_ < src_.size() && (std::isdigit(static_cast<unsigned char>(src_[pos_]))
                || src_[pos_] == '.' || src_[pos_] == 'e' || src_[pos_] == 'E'
                || src_[pos_] == '+' || src_[pos_] == '-'))
            ++pos_;
        if (pos_ == start) {
            // Not a number at all — a bare NaN/Infinity token or stray
            // punctuation. strtod() on the raw offset WOULD accept "NaN" and
            // "inf" (they are not JSON), so scan first and convert only the
            // span we actually recognised. Consume one byte so the caller's
            // loop still makes progress on garbage.
            if (pos_ < src_.size()) ++pos_;
            v.type = JsonValue::Null;
            return v;
        }
        const std::string tok = src_.substr(start, pos_ - start);
        char* endp = nullptr;
        const double d = std::strtod(tok.c_str(), &endp);
        if (endp == tok.c_str() || !std::isfinite(d)) {
            // Empty conversion, or an overflow such as 1e999 → ±inf. Report
            // it as a non-value: the field readers then leave the
            // destination at its default instead of propagating inf/NaN
            // into the DSP chain.
            v.type = JsonValue::Null;
            return v;
        }
        v.n = d;
        return v;
    }

    JsonValue parseBool() {
        JsonValue v; v.type = JsonValue::Bool;
        if (src_.compare(pos_, 4, "true") == 0)       { v.b = true;  pos_ += 4; }
        else if (src_.compare(pos_, 5, "false") == 0) { v.b = false; pos_ += 5; }
        else { v.type = JsonValue::Null; ++pos_; }   // garbage: make progress
        return v;
    }

    JsonValue parseNull() {
        JsonValue v; v.type = JsonValue::Null;
        pos_ += 4; // "null"
        if (pos_ > src_.size()) pos_ = src_.size();
        return v;
    }

    const std::string& src_;
    size_t pos_;
    bool   failed_ = false;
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
               ": not a finite number — keeping the current value");
        return false;
    }
    if (!(v.n >= lo && v.n <= hi)) {
        cfgErr(errors, std::string(ctx) + key + ": " + numToStr(v.n) +
               " is outside [" + numToStr(lo) + ", " + numToStr(hi) +
               "] — keeping the current value");
        return false;
    }
    out = v.n;
    return true;
}

/** Integer field: rounds to nearest, then stores. */
template <typename T>
inline void readInt(const JsonValue& obj, const char* key,
                    double lo, double hi, T& dst,
                    const char* ctx, std::vector<std::string>& errors) {
    double d = 0.0;
    if (readNumber(obj, key, lo, hi, d, ctx, errors))
        dst = static_cast<T>(std::llround(d));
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

inline void readBool(const JsonValue& obj, const char* key, bool& dst,
                     const char* ctx, std::vector<std::string>& errors) {
    if (!obj.has(key)) return;
    const JsonValue& v = obj.at(key);
    if (v.type != JsonValue::Bool) {
        cfgErr(errors, std::string(ctx) + key +
               ": not a boolean — keeping the current value");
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
               ": not a string — keeping the current value");
        return;
    }
    if (v.s.size() >= cap) {
        cfgErr(errors, std::string(ctx) + key + ": truncated to " +
               std::to_string(cap - 1) + " characters");
    }
    std::strncpy(dst, v.s.c_str(), cap - 1);
    dst[cap - 1] = '\0';
}

// =========================================================================
// Validation — one clamp path for the live params AND every preset slot
// =========================================================================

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
 */
inline bool validateParams(OFDMParams& o, FrameParams& f, ModemConfig& m,
                           const char* ctx, std::vector<std::string>& errors) {
    const size_t n_before = errors.size();
    auto note = [&](const std::string& msg) { cfgErr(errors, std::string(ctx) + msg); };

    // ---- FFT size: supported powers of two only ----
    if (o.fft_size < constants::MIN_FFT_SIZE ||
        o.fft_size > constants::MAX_FFT_SIZE ||
        popcount32(o.fft_size) != 1) {
        note("fft_size " + std::to_string(o.fft_size) +
             " is not a supported power of two in [" +
             std::to_string(constants::MIN_FFT_SIZE) + ", " +
             std::to_string(constants::MAX_FFT_SIZE) + "] — using 256");
        o.fft_size = 256;
    }

    // ---- Sample rates: the set the front end offers ----
    if (!isSupportedSampleRate(o.sample_rate)) {
        const uint32_t snapped = nearestSupportedSampleRate(o.sample_rate);
        note("ofdm sample_rate " + std::to_string(o.sample_rate) +
             " Hz is not a supported rate — using " +
             std::to_string(snapped) + " Hz");
        o.sample_rate = snapped;
    }
    if (m.sample_rate == 0) {
        m.sample_rate = o.sample_rate;
    } else if (!isSupportedSampleRate(m.sample_rate)) {
        const uint32_t snapped = nearestSupportedSampleRate(m.sample_rate);
        note("modem sample_rate " + std::to_string(m.sample_rate) +
             " Hz is not a supported rate — using " +
             std::to_string(snapped) + " Hz");
        m.sample_rate = snapped;
    }
    for (uint32_t* rate : {&m.ofdm_sample_rate, &m.tx_sample_rate, &m.rx_sample_rate}) {
        if (*rate != 0 && !isSupportedSampleRate(*rate)) {
            const uint32_t snapped = nearestSupportedSampleRate(*rate);
            note("resampler rate " + std::to_string(*rate) +
                 " Hz is not a supported rate — using " +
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
    if (o.pilot_spacing < 2) {
        note("pilot_spacing " + std::to_string(o.pilot_spacing) +
             " leaves no data carriers — using 2");
        o.pilot_spacing = 2;
    } else if (o.pilot_spacing > 64) {
        note("pilot_spacing " + std::to_string(o.pilot_spacing) +
             " is wider than 64 carriers — using 64");
        o.pilot_spacing = 64;
    }

    // ---- Preamble interval ----
    if (f.preamble_interval == 0 || f.preamble_interval > 65535u) {
        note("preamble_interval " + std::to_string(f.preamble_interval) +
             " is outside [1, 65535] — using 50");
        f.preamble_interval = 50;
    }

    // ---- Guard bands ----
    if (o.guard_left >= o.fft_size / 2) {
        note("guard_left " + std::to_string(o.guard_left) +
             " leaves no carriers — using auto (0)");
        o.guard_left = 0;
    }
    if (o.guard_right >= o.fft_size / 2) {
        note("guard_right " + std::to_string(o.guard_right) +
             " leaves no carriers — using auto (0)");
        o.guard_right = 0;
    }

    // ---- OFDM floats ----
    if (!(o.pilot_boost_db >= -6.f && o.pilot_boost_db <= 12.f)) {
        note("pilot_boost is outside [-6, 12] dB — using 3 dB");
        o.pilot_boost_db = 3.f;   // pow(10, boost/20) feeds the pilot amplitude
    }
    if (!(o.cp_window_taper_pct >= 0.f && o.cp_window_taper_pct <= 25.f)) {
        note("cp_window_pct is outside [0, 25] — using 0 (rectangular CP)");
        o.cp_window_taper_pct = 0.f;
    }
    if (!(o.papr_reserve_fraction >= 0.f && o.papr_reserve_fraction <= 0.5f)) {
        note("papr_reserve is outside [0, 0.5] — using 0 (off)");
        o.papr_reserve_fraction = 0.f;
    }

    // ---- FEC rate ----
    // FECRate::None (255) is not transportable: packRaw masks the field to
    // 4 bits so it goes on the wire as 15 and every PLS block then fails to
    // unpack, while the LDPC layer quietly encodes at 1/2. There is no
    // uncoded transport, so reject the value here rather than transmitting
    // at an unsignalled rate.
    if (!isCodedFECRate(f.fec_rate)) {
        note("fec_rate 'none' is not supported (there is no uncoded "
             "transport, and the 4-bit PLS/header field cannot carry it) "
             "— using 1/2");
        f.fec_rate = FECRate::Rate_1_2;
    }

    // ---- Passband geometry ----
    // The signal occupies [fc - bw/2, fc + bw/2] and both edges must sit
    // inside (0, Nyquist), or the SoundcardModem constructor throws and the
    // app is left with a dead engine from one hand-edited value.
    {
        const float nyq = static_cast<float>(m.sample_rate) / 2.f;
        if (!(m.center_freq > 0.f && m.center_freq < nyq)) {
            note("center_freq is outside (0, Nyquist) — using " +
                 std::to_string(static_cast<int>(nyq * 0.5f)) + " Hz");
            m.center_freq = nyq * 0.5f;
        }
        // The band edges must sit strictly inside (0, Nyquist); 0.98 keeps
        // a sliver of margin from DC and Nyquist for the converter filters'
        // transition bands, which now sit just outside the occupied band.
        auto maxBwAround = [&](float fc) {
            return 2.f * std::min(fc, nyq - fc) * 0.98f;
        };
        float max_bw = maxBwAround(m.center_freq);
        if (!(m.signal_bw >= 0.f)) {
            note("signal_bw is not a valid bandwidth — using auto (0)");
            m.signal_bw = 0.f;
        }
        if (m.signal_bw > max_bw) {
            note("signal_bw exceeds the passband around center_freq — using " +
                 std::to_string(static_cast<int>(max_bw)) + " Hz");
            m.signal_bw = max_bw;
        }
        if (m.signal_bw == 0.f) {
            // "Auto" means the allocation's own occupied bandwidth. At the
            // default 5%-per-side guard that is ~90% of the sample rate,
            // which does NOT fit around a low center frequency — the modem
            // ctor throws "Signal bandwidth exceeds available passband".
            // Pin an explicit bandwidth in that case.
            OFDMParams probe = o;
            probe.target_bw_hz = 0.f;
            const float occ = static_cast<float>(probe.occupiedBandwidthHz());
            if (occ > max_bw) {
                note("auto signal_bw (" + std::to_string(static_cast<int>(occ)) +
                     " Hz occupied) does not fit around center_freq — using " +
                     std::to_string(static_cast<int>(max_bw)) + " Hz");
                m.signal_bw = max_bw;
            }
        }
        // What the modem checks is the band the CARRIERS occupy, which can be
        // wider than signal_bw: the allocation keeps a minimum carrier count
        // (15 at FFT 64 is 11 250 Hz at 48 kHz whatever signal_bw says), and
        // the SoundcardModem constructor rejects carriers that would fold
        // through DC or Nyquist. Check the same thing here so a config that
        // cannot build is repaired at load time instead of leaving the engine
        // dead: recentre the band in the passband when it does not fit.
        {
            OFDMParams probe = o;
            probe.target_bw_hz = m.signal_bw;
            const float occ = static_cast<float>(probe.occupiedBandwidthHz());
            if (occ > max_bw) {
                const float fc_mid = nyq * 0.5f;
                note("the allocation occupies " +
                     std::to_string(static_cast<int>(occ)) +
                     " Hz, which does not fit around center_freq " +
                     std::to_string(static_cast<int>(m.center_freq)) +
                     " Hz — centring the band at " +
                     std::to_string(static_cast<int>(fc_mid)) + " Hz");
                m.center_freq = fc_mid;
                max_bw = maxBwAround(fc_mid);
                if (occ > max_bw) {
                    note("the allocation (" +
                         std::to_string(static_cast<int>(occ)) +
                         " Hz) is wider than the passband at this sample "
                         "rate — the modem will refuse this configuration; "
                         "use a larger FFT or a higher sample rate");
                }
            }
        }
        // The allocation's guard calculation is driven by target_bw_hz; the
        // engine mirrors signal_bw into it on every sync, so keep the two
        // consistent in the stored config as well.
        o.target_bw_hz = m.signal_bw;
    }

    // ---- FIR tap counts ----
    // A negative JSON value cast through size_t is ~1.8e19 and the filter
    // designer would try to allocate it. 0 is the automatic design
    // (planConverterFilters), which is also the default, so an out-of-range
    // value falls back to it rather than to a forced length.
    if (m.lpf_taps > converter_filter::kMaxForcedTaps) {
        note("lpf_taps exceeds " +
             std::to_string(converter_filter::kMaxForcedTaps) +
             " — using automatic (0)");
        m.lpf_taps = 0;
    }
    if (m.tx_lpf_taps > converter_filter::kMaxForcedTaps) {
        note("tx_lpf_taps exceeds " +
             std::to_string(converter_filter::kMaxForcedTaps) +
             " — using automatic (0)");
        m.tx_lpf_taps = 0;
    }

    // ---- Gains, AGC, squelch, DC blocker ----
    auto clampF = [&](float& v, float lo, float hi, float dflt, const char* name) {
        if (!(v >= lo && v <= hi)) {                    // also rejects NaN
            note(std::string(name) + " is outside [" +
                 numToStr(static_cast<double>(lo)) + ", " +
                 numToStr(static_cast<double>(hi)) + "] — using " +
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
        note("agc_block_size exceeds 65536 samples — using one OFDM symbol (0)");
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
        note("bitrate_bps is outside the Opus range [6000, 510000] — using 24000");
        sc.bitrate_bps = 24000u;
    }
    if (!(sc.weight > 0.f && sc.weight <= 100.f)) {
        note("weight is outside (0, 100] — using 1");
        sc.weight = 1.f;
    }
    if (sc.channels != 1 && sc.channels != 2) {
        note("channels must be 1 or 2 — using 1");
        sc.channels = 1;
    }
    if (!isSupportedOpusFrameMs(sc.frame_ms)) {
        note("frame_ms must be one of 5/10/20/40/60 — using 20");
        sc.frame_ms = 20u;
    }
    if (!isSupportedOpusRate(sc.sample_rate)) {
        note("sample_rate must be an Opus rate (8/12/16/24/48 kHz) — using 48000");
        sc.sample_rate = 48000u;
    }
    const int app = static_cast<int>(sc.app);
    if (app < 0 || app > 2) {
        note("app is not a known Opus application — using Audio");
        sc.app = OpusApplication::Audio;
    }
    if (!(sc.tone_freq_hz >= 1.f && sc.tone_freq_hz <=
          static_cast<float>(sc.sample_rate) / 2.f)) {
        note("tone_freq_hz is outside (0, Nyquist] — using 1000 Hz");
        sc.tone_freq_hz = 1000.f;
    }
    if (!(sc.tone_amplitude >= 0.f && sc.tone_amplitude <= 1.f)) {
        note("tone_amplitude is outside [0, 1] — using 0.5");
        sc.tone_amplitude = 0.5f;
    }
    if (!(sc.mid_side_split >= 0.10f && sc.mid_side_split <= 0.90f)) {
        // std::clamp() would pass NaN straight through to a NaN→uint32_t
        // cast in configureStream(); reject it here instead.
        note("mid_side_split is outside [0.10, 0.90] — using 0.62");
        sc.mid_side_split = 0.62f;
    }
    if (sc.opus_dred_frames < 0 || sc.opus_dred_frames > 104) {
        note("opus_dred_frames is outside [0, 104] — using 0");
        sc.opus_dred_frames = 0;
    }
    if (sc.input_device < -1) {
        note("input_device is invalid — using the system default (-1)");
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

    validateParams(state.ofdm, state.frame, state.modem, "", errors);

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
        cfgErr(errors, "active_preset is out of range — using custom (-1)");
        state.active_preset_slot = -1;
    }

    // TX output gain.
    if (!(state.tx_gain_db >= -60.f && state.tx_gain_db <= 20.f)) {
        cfgErr(errors, "tx_gain_db is outside [-60, 20] dB — using 0");
        state.tx_gain_db = 0.f;
    }

    // hier.mode: anything that isn't a known enum value (or Custom)
    // disables hierarchy rather than feeding the mapper garbage.
    {
        const int hm = static_cast<int>(state.hier.mode);
        if (hm != static_cast<int>(HierarchicalMode::Custom) && (hm < 0 || hm > 15)) {
            cfgErr(errors, "hier.mode is not a known mode — hierarchy disabled");
            state.hier.mode = HierarchicalMode::None;
            state.hier.enabled = false;
        }
        // hier.alpha is the HP/LP distance ratio (>= 1 physically; the
        // dialog clamps to [1,4]). A non-physical value (<= 0, NaN, or
        // absurdly large) feeds 20*log10(alpha) in the link-budget HP/LP
        // threshold math and yields inf/NaN readouts.
        if (!(state.hier.alpha >= 1.0f && state.hier.alpha <= 8.0f)) {
            cfgErr(errors, "hier.alpha is outside [1, 8] — using 2");
            state.hier.alpha = 2.0f;
        }
        // hp_bits / lp_bits are 0 when the split comes from `mode`; a custom
        // split must fit a constellation the mapper can actually build
        // (2^hp x 2^lp points), so bound the raw fields first.
        if (state.hier.hp_bits > kMaxHierTotalBits) {
            cfgErr(errors, "hier.hp_bits exceeds " +
                   std::to_string(kMaxHierTotalBits) + " — using 2");
            state.hier.hp_bits = 2;
        }
        if (state.hier.lp_bits > kMaxHierTotalBits) {
            cfgErr(errors, "hier.lp_bits exceeds " +
                   std::to_string(kMaxHierTotalBits) + " — using 2");
            state.hier.lp_bits = 2;
        }
        // Then apply the mapper's own admission test, so a file that would
        // produce a dead hierarchical chain is refused with the mapper's
        // reason instead of silently building one.
        if (const char* why = hierConfigError(state.hier)) {
            cfgErr(errors, std::string("hier: ") + why +
                   " — hierarchical modulation disabled");
            state.hier.enabled = false;
            state.hier.mode    = HierarchicalMode::None;
        }
    }

    // Link-budget terrain index selects one of 5 combo entries
    // (FreeSpace..DenseUrban); a stale/corrupt value would crash the combo
    // setCurrentIndex / mis-map the propagation model.
    if (state.link_budget.terrain_idx < 0 || state.link_budget.terrain_idx > 4) {
        cfgErr(errors, "link_budget.terrain_idx is outside [0, 4] — using 2");
        state.link_budget.terrain_idx = 2;
    }

    return errors.size() == n_before;
}

// =========================================================================
// Serialize AppState config → JSON string
// =========================================================================

namespace detail {

/** Write the OFDM parameter fields into the currently-open object. */
inline void writeOFDMFields(JsonWriter& w, const OFDMParams& o) {
    w.key("fft_size");      w.valueInt(o.fft_size);
    w.key("modulation");    w.valueStr(modulationToStr(o.modulation));
    w.key("cyclic_prefix"); w.valueStr(cpToStr(o.cyclic_prefix));
    w.key("pilot_spacing"); w.valueInt(o.pilot_spacing);
    w.key("pilot_boost");   w.valueFloat(o.pilot_boost_db);
    w.key("dc_null");       w.valueBool(o.dc_null);
    w.key("sample_rate");   w.valueInt(o.sample_rate);
    w.key("guard_left");    w.valueInt(o.guard_left);
    w.key("guard_right");   w.valueInt(o.guard_right);
    w.key("cp_window_pct"); w.valueFloat(o.cp_window_taper_pct);
    w.key("papr_reserve");  w.valueFloat(o.papr_reserve_fraction);
}

inline void writeFrameFields(JsonWriter& w, const FrameParams& f) {
    w.key("fec_rate");          w.valueStr(fecRateToStr(f.fec_rate));
    w.key("preamble_interval"); w.valueInt(f.preamble_interval);
}

/** Write the modem fields into the currently-open object.
 *
 *  @param flat  true for a preset object, where the OFDM and modem fields
 *               share one flat object: "sample_rate" there belongs to the
 *               OFDM block, so the modem's own rate is written under
 *               "modem_sample_rate" and only when it differs.
 *
 *  ModemConfig::loopback, complex_loopback, enable_tx_ramp and
 *  tx_ramp_samples are deliberately NOT persisted: AudioEngine::initDSP
 *  sets all four from the selected audio mode on every rebuild, so a
 *  stored value would be misleading, and a stored loopback=true could pin
 *  a restored session away from the radio. */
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
    w.key("signal_bw");    w.valueFloat(m.signal_bw);
    w.key("lpf_taps");     w.valueInt(static_cast<int64_t>(m.lpf_taps));
    w.key("tx_lpf_taps");  w.valueInt(static_cast<int64_t>(m.tx_lpf_taps));
    w.key("enable_rs_outer"); w.valueBool(m.enable_rs_outer);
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
    // Optional sample-rate adaptation.
    w.key("enable_resampler");  w.valueBool(m.enable_resampler);
    w.key("ofdm_sample_rate");  w.valueInt(m.ofdm_sample_rate);
    w.key("tx_sample_rate");    w.valueInt(m.tx_sample_rate);
    w.key("rx_sample_rate");    w.valueInt(m.rx_sample_rate);
}

/** Read the OFDM parameter fields from `v` (an object). */
inline void readOFDMFields(const JsonValue& v, OFDMParams& o,
                           const char* ctx, std::vector<std::string>& errors) {
    readInt  (v, "fft_size",      0, 65535, o.fft_size,            ctx, errors);
    if (v.has("modulation")) {
        Modulation m;
        if (strToModulationChecked(v.at("modulation").asStr(), m)) o.modulation = m;
        else cfgErr(errors, std::string(ctx) + "modulation: unknown value '" +
                    v.at("modulation").asStr() + "' — keeping the current value");
    }
    if (v.has("cyclic_prefix")) {
        CyclicPrefix cp;
        if (strToCPChecked(v.at("cyclic_prefix").asStr(), cp)) o.cyclic_prefix = cp;
        else cfgErr(errors, std::string(ctx) + "cyclic_prefix: unknown value '" +
                    v.at("cyclic_prefix").asStr() + "' — keeping the current value");
    }
    readInt  (v, "pilot_spacing", 0, 255,      o.pilot_spacing,        ctx, errors);
    readFloat(v, "pilot_boost",  -60.0, 60.0,  o.pilot_boost_db,       ctx, errors);
    readBool (v, "dc_null",                    o.dc_null,              ctx, errors);
    readInt  (v, "sample_rate",   0, 1000000,  o.sample_rate,          ctx, errors);
    readInt  (v, "guard_left",    0, 65535,    o.guard_left,           ctx, errors);
    readInt  (v, "guard_right",   0, 65535,    o.guard_right,          ctx, errors);
    readFloat(v, "cp_window_pct", 0.0, 100.0,  o.cp_window_taper_pct,  ctx, errors);
    readFloat(v, "papr_reserve",  0.0, 1.0,    o.papr_reserve_fraction, ctx, errors);
}

inline void readFrameFields(const JsonValue& v, FrameParams& f,
                            const char* ctx, std::vector<std::string>& errors) {
    if (v.has("fec_rate")) {
        FECRate r;
        if (strToFECRateChecked(v.at("fec_rate").asStr(), r)) f.fec_rate = r;
        else cfgErr(errors, std::string(ctx) + "fec_rate: unknown value '" +
                    v.at("fec_rate").asStr() + "' — keeping the current value");
    }
    readInt(v, "preamble_interval", 0, 1000000, f.preamble_interval, ctx, errors);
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
    readBool (v, "enable_rs_outer",   m.enable_rs_outer,   ctx, errors);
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
    readBool (v, "enable_resampler", m.enable_resampler, ctx, errors);
    readInt  (v, "ofdm_sample_rate", 0, 1000000, m.ofdm_sample_rate, ctx, errors);
    readInt  (v, "tx_sample_rate",   0, 1000000, m.tx_sample_rate,   ctx, errors);
    readInt  (v, "rx_sample_rate",   0, 1000000, m.rx_sample_rate,   ctx, errors);
}

} // namespace detail

inline std::string serializeConfig(const AppState& state) {
    JsonWriter w;
    w.beginObject();

    // ---- Version ----
    w.key("version"); w.valueInt(kConfigVersion);

    // ---- Active config ----
    w.key("active_preset"); w.valueInt(state.active_preset_slot);
    w.key("tx_enabled");    w.valueBool(state.tx_enabled);
    w.key("tx_gain_db");    w.valueFloat(state.tx_gain_db);

    // ---- Current OFDM params ----
    w.key("ofdm"); w.beginObject();
    detail::writeOFDMFields(w, state.ofdm);
    w.endObject();

    // ---- Frame params ----
    w.key("frame"); w.beginObject();
    detail::writeFrameFields(w, state.frame);
    w.endObject();

    // ---- Modem config ----
    w.key("modem"); w.beginObject();
    detail::writeModemFields(w, state.modem, state.ofdm.sample_rate, /*flat=*/false);
    w.endObject();

    // ---- Hierarchical modulation config ----
    w.key("hier"); w.beginObject();
    w.key("enabled"); w.valueBool(state.hier.enabled);
    w.key("mode");    w.valueInt(static_cast<int>(state.hier.mode));
    w.key("alpha");   w.valueFloat(state.hier.alpha);
    w.key("hp_bits"); w.valueInt(state.hier.hp_bits);
    w.key("lp_bits"); w.valueInt(state.hier.lp_bits);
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
        w.key("mid_side_split"); w.valueFloat(sc.mid_side_split);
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

/**
 * Parse `json` into `state`.
 *
 * @param errors  Receives one message per field that was missing a valid
 *                value, out of range, or clamped — for the live params and
 *                for every preset slot. Always safe to ignore, but the GUI
 *                should show it: a silently-clamped config is how a preset
 *                ends up not doing what the user typed.
 * @return true when the document parsed as a version-2 or version-3
 *         (kConfigVersion) config. Field-level
 *         problems are reported through `errors`, not through the return
 *         value: a config with one bad number still loads, clamped.
 */
inline bool deserializeConfig(const std::string& json, AppState& state,
                              std::vector<std::string>& errors) {
    try {
        if (json.size() > json_limits::MAX_INPUT_BYTES) {
            cfgErr(errors, "config is larger than 4 MiB — refusing to parse");
            return false;
        }
        bool structural_ok = true;
        auto root = JsonReader::parse(json, &structural_ok);
        if (!structural_ok) {
            cfgErr(errors, "config nests deeper than " +
                   std::to_string(json_limits::MAX_DEPTH) +
                   " levels — refusing to parse");
            return false;
        }
        if (root.type != JsonValue::Object) return false;

        // Version check: this build writes kConfigVersion and still reads
        // version 2 (translating the converter-filter fields, see
        // readModemFields). A file with no version key is a version-2 file.
        int file_version = 2;
        if (root.has("version")) {
            const int v = root.at("version").asInt();
            if (v != 2 && v != kConfigVersion) return false;
            file_version = static_cast<int>(v);
        }

        // Active config
        readInt (root, "active_preset", -1000, 1000, state.active_preset_slot,
                 "", errors);
        readBool(root, "tx_enabled", state.tx_enabled, "", errors);
        readFloat(root, "tx_gain_db", -200.0, 200.0, state.tx_gain_db, "", errors);

        // OFDM params
        if (root.has("ofdm"))
            detail::readOFDMFields(root.at("ofdm"), state.ofdm, "", errors);

        // Frame params
        if (root.has("frame"))
            detail::readFrameFields(root.at("frame"), state.frame, "", errors);

        // Modem config
        if (root.has("modem"))
            detail::readModemFields(root.at("modem"), state.modem, /*flat=*/false,
                                    state.ofdm.sample_rate, file_version,
                                    "", errors);

        // Hierarchical modulation config
        if (root.has("hier")) {
            auto& h = root.at("hier");
            readBool(h, "enabled", state.hier.enabled, "hier.", errors);
            int mode = static_cast<int>(state.hier.mode);
            readInt(h, "mode", -1000, 1000, mode, "hier.", errors);
            state.hier.mode = static_cast<HierarchicalMode>(mode);
            readFloat(h, "alpha", 0.0, 1000.0, state.hier.alpha, "hier.", errors);
            readInt(h, "hp_bits", 0, 255, state.hier.hp_bits, "hier.", errors);
            readInt(h, "lp_bits", 0, 255, state.hier.lp_bits, "hier.", errors);
        }

        // Link-budget panel inputs
        if (root.has("link_budget")) {
            auto& lb = root.at("link_budget");
            auto& d  = state.link_budget;
            const char* ctx = "link_budget.";
            readFloat(lb, "tx_power_w",    1e-9, 1e9,    d.tx_power_w,    ctx, errors);
            readFloat(lb, "tx_gain_db",    -60.0, 90.0,  d.tx_gain_db,    ctx, errors);
            readFloat(lb, "rx_gain_db",    -60.0, 90.0,  d.rx_gain_db,    ctx, errors);
            readFloat(lb, "cable_loss_db",   0.0, 90.0,  d.cable_loss_db, ctx, errors);
            readFloat(lb, "freq_mhz",       0.001, 1e6,  d.freq_mhz,      ctx, errors);
            readFloat(lb, "tx_height_m",     0.0, 1e5,   d.tx_height_m,   ctx, errors);
            readFloat(lb, "rx_height_m",     0.0, 1e5,   d.rx_height_m,   ctx, errors);
            readInt  (lb, "terrain_idx",  -1000, 1000,   d.terrain_idx,   ctx, errors);
            readFloat(lb, "nf_db",           0.0, 60.0,  d.nf_db,         ctx, errors);
            readFloat(lb, "margin_db",     -60.0, 60.0,  d.margin_db,     ctx, errors);
        }

        // Alarm thresholds
        if (root.has("alarms")) {
            auto& a = root.at("alarms");
            auto& t = state.alarm_thresh;
            const char* ctx = "alarms.";
            readFloat(a, "snr_low_db",    -60.0, 90.0, t.snr_low_db,    ctx, errors);
            readFloat(a, "ber_high",        0.0,  1.0, t.ber_high,      ctx, errors);
            readFloat(a, "evm_high_pct",    0.0, 1000.0, t.evm_high_pct, ctx, errors);
            readFloat(a, "level_low_db", -120.0,  0.0, t.level_low_db,  ctx, errors);
            readFloat(a, "level_high_db",-120.0,  0.0, t.level_high_db, ctx, errors);
            readFloat(a, "agc_ripple_db",   0.0, 90.0, t.agc_ripple_db, ctx, errors);
            readBool (a, "alarm_sync_loss",  t.alarm_sync_loss,  ctx, errors);
            readBool (a, "alarm_audio_clip", t.alarm_audio_clip, ctx, errors);
            readBool (a, "alarm_agc_pump",   t.alarm_agc_pump,   ctx, errors);
        }

        // Stream configs
        if (root.has("streams")) {
            auto& sa = root.at("streams");
            for (size_t i = 0; i < sa.arr.size() && i < MAX_STREAMS; ++i) {
                auto& sv = sa.arr[i];
                auto& sc = state.stream_configs[i];
                const std::string ctx_s = "stream " + std::to_string(i) + " ";
                const char* ctx = ctx_s.c_str();
                readBool (sv, "enabled", sc.enabled, ctx, errors);
                readCharArray(sv, "name", sc.name, sizeof(sc.name), ctx, errors);
                readInt  (sv, "bitrate_bps", 0, 10000000, sc.bitrate_bps, ctx, errors);
                readFloat(sv, "weight",      0.0, 10000.0, sc.weight,     ctx, errors);
                readInt  (sv, "channels",    0, 255,       sc.channels,   ctx, errors);
                readInt  (sv, "frame_ms",    0, 100000,    sc.frame_ms,   ctx, errors);
                readInt  (sv, "sample_rate", 0, 1000000,   sc.sample_rate, ctx, errors);
                if (sv.has("source")) {
                    StreamAudioSource src;
                    if (strToStreamSourceChecked(sv.at("source").asStr(), src))
                        sc.source = src;
                    else
                        cfgErr(errors, std::string(ctx) + "source: unknown value '" +
                               sv.at("source").asStr() + "' — keeping the current value");
                }
                readFloat(sv, "tone_freq_hz",   0.0, 1e6, sc.tone_freq_hz,   ctx, errors);
                readFloat(sv, "tone_amplitude", 0.0, 100.0, sc.tone_amplitude, ctx, errors);
                readCharArray(sv, "file_path", sc.file_path, sizeof(sc.file_path),
                              ctx, errors);
                readInt(sv, "input_device", -1000, 1000, sc.input_device, ctx, errors);
                readCharArray(sv, "input_device_name", sc.input_device_name,
                              sizeof(sc.input_device_name), ctx, errors);
                readInt(sv, "opus_dred_frames", -1000, 1000, sc.opus_dred_frames,
                        ctx, errors);
                int app = static_cast<int>(sc.app);
                readInt(sv, "app", -1000, 1000, app, ctx, errors);
                sc.app = static_cast<OpusApplication>(app);
                readFloat(sv, "mid_side_split", 0.0, 10.0, sc.mid_side_split,
                          ctx, errors);
            }
        }

        // Presets
        if (root.has("presets")) {
            auto& pa = root.at("presets");
            for (size_t i = 0; i < pa.arr.size() && i < NUM_PRESETS; ++i) {
                auto& pv = pa.arr[i];
                auto& p = state.presets[i];
                const std::string ctx_s = "preset " + std::to_string(i) + " ";
                const char* ctx = ctx_s.c_str();
                readCharArray(pv, "name", p.name, sizeof(p.name), ctx, errors);
                readBool(pv, "valid", p.valid, ctx, errors);
                if (p.valid) {
                    detail::readOFDMFields(pv, p.ofdm, ctx, errors);
                    detail::readFrameFields(pv, p.frame, ctx, errors);
                    // Flat layout: "sample_rate" is the OFDM rate and the
                    // modem follows it unless "modem_sample_rate" overrides.
                    detail::readModemFields(pv, p.modem, /*flat=*/true,
                                            p.ofdm.sample_rate, file_version,
                                            ctx, errors);
                }
            }
        }

        // --- Validation: clamp everything that was loaded, live params AND
        // every preset slot, so a corrupt or hand-edited config can't build
        // an invalid DSP chain. ---
        validateAppState(state, errors);

        // Reinit spectrum freq bins
        state.spectrum.initFreqs(static_cast<float>(state.ofdm.sample_rate));

        return true;
    } catch (const std::exception& e) {
        cfgErr(errors, std::string("config parse failed: ") + e.what());
        return false;
    }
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
 * @param error  Optional: receives a short reason on failure.
 */
inline bool saveConfigToFile(const AppState& state, const std::string& path,
                             std::string* error = nullptr) {
    auto fail = [&](const char* why) {
        if (error) *error = why;
        return false;
    };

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

/**
 * Read and parse a config file.
 *
 * @param errors  Optional: receives the field-level validation messages.
 */
inline bool loadConfigFromFile(const std::string& path, AppState& state,
                               std::vector<std::string>* errors = nullptr) {
    std::vector<std::string> local;
    std::vector<std::string>& errs = errors ? *errors : local;

    std::ifstream f(path, std::ios::binary);
    if (!f.is_open()) return false;

    // Bound the read: the parser is fed whatever this returns, and a huge
    // file would otherwise be fully materialised before any check runs.
    f.seekg(0, std::ios::end);
    const std::streamoff size = f.tellg();
    if (size < 0) return false;
    if (static_cast<uint64_t>(size) > json_limits::MAX_INPUT_BYTES) {
        cfgErr(errs, "config file is larger than 4 MiB — refusing to read it");
        return false;
    }
    f.seekg(0, std::ios::beg);

    std::string json;
    json.resize(static_cast<size_t>(size));
    if (size > 0) f.read(&json[0], size);
    json.resize(static_cast<size_t>(f.gcount()));

    return deserializeConfig(json, state, errs);
}

} // namespace gw
