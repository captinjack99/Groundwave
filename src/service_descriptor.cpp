// service_descriptor.cpp
// The message a station describes itself with.

#include "service_descriptor.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <utility>

namespace gw {

namespace {

constexpr std::array<float, 6> kFrameMs = {2.5f, 5.f, 10.f, 20.f, 40.f, 60.f};
constexpr uint8_t kStation = 7;   // in a name's first byte

int frameCode(float ms) {
    for (size_t i = 0; i < kFrameMs.size(); ++i)
        if (kFrameMs[i] == ms) return static_cast<int>(i);
    return -1;
}

// The character at `at`: its code point and length in bytes, or 0 bytes where
// there is none (a stray byte, an overlong form, a surrogate, a cut end).
size_t readUtf8(const std::string& s, size_t at, uint32_t& cp) {
    const auto byte = [&](size_t i) { return static_cast<uint8_t>(s[i]); };
    const uint8_t b = byte(at);
    if (b < 0x80) { cp = b; return 1; }
    const size_t n = b >= 0xF0 && b < 0xF5 ? 4 : b >= 0xE0 && b < 0xF0 ? 3 : b >= 0xC2 && b < 0xE0 ? 2 : 0;
    if (n == 0 || at + n > s.size()) return 0;
    cp = b & (0x7Fu >> n);
    for (size_t i = 1; i < n; ++i) {
        if ((byte(at + i) & 0xC0) != 0x80) return 0;
        cp = (cp << 6) | (byte(at + i) & 0x3Fu);
    }
    if ((n == 3 && cp < 0x800) || (n == 4 && (cp < 0x10000 || cp > 0x10FFFF)) || (cp >= 0xD800 && cp < 0xE000))
        return 0;
    return n;
}

// Control characters, line separators, marks that turn the direction of the
// text, and marks that are not seen.
bool shown(uint32_t cp) {
    return cp >= 0x20 && !(cp >= 0x7F && cp < 0xA0) && cp != 0x061C && cp != 0xFEFF &&
           !(cp >= 0x200B && cp <= 0x200F) && !(cp >= 0x2028 && cp <= 0x202E) &&
           !(cp >= 0x2060 && cp <= 0x206F) && !(cp >= 0xFFF0 && cp <= 0xFFFB);
}

uint8_t crc8(const uint8_t* data, size_t len) {   // polynomial 0x07
    uint8_t c = 0xFF;
    for (size_t i = 0; i < len; ++i) {
        c = static_cast<uint8_t>(c ^ data[i]);
        for (int b = 0; b < 8; ++b)
            c = static_cast<uint8_t>((c & 0x80) ? (c << 1) ^ 0x07 : c << 1);
    }
    return c;
}

} // namespace

const ServiceStream* ServiceDescriptor::stream(uint8_t id) const {
    for (const ServiceStream& s : streams)
        if (s.id == id) return &s;
    return nullptr;
}

std::string cleanServiceName(const std::string& text) {
    std::string out;
    for (size_t at = 0; at < text.size();) {
        uint32_t cp = 0;
        const size_t n = readUtf8(text, at, cp);
        if (n == 0) { ++at; continue; }
        if (shown(cp) && !(cp == ' ' && out.empty())) {
            if (out.size() + n > kServiceNameBytes) break;
            out.append(text, at, n);
        }
        at += n;
    }
    while (!out.empty() && out.back() == ' ') out.pop_back();
    return out;
}

std::string serviceStreamText(const ServiceStream& s) {
    char buf[80];
    std::snprintf(buf, sizeof buf, "%s, %s, %g ms", s.voice ? "voice" : "music",
                  s.form == ServiceForm::MidSide ? "stereo (Mid and Side)"
                  : s.form == ServiceForm::Stereo ? "stereo" : "mono",
                  static_cast<double>(s.frame_ms));
    return buf;
}

// ---- writer ----

bool ServiceDescriptorWriter::set(const ServiceDescriptor& given) {
    if (given.streams.size() > kServiceMaxStreams) return false;
    unsigned seen = 0;
    for (const ServiceStream& s : given.streams) {
        if (s.id >= kServiceMaxStreams || ((seen >> s.id) & 1u) || frameCode(s.frame_ms) < 0 ||
            static_cast<uint8_t>(s.form) > 2)
            return false;
        seen |= 1u << s.id;
    }
    ServiceDescriptor d = given;
    d.station = cleanServiceName(d.station);
    for (ServiceStream& s : d.streams) s.name = cleanServiceName(s.name);
    if (d == d_) return true;

    const bool first = d_.empty();
    const uint8_t was = tag_;
    d_ = std::move(d);
    at_ = 0;
    // The tag comes from the content, so that a station that starts again keeps
    // it and another station most likely has another.
    tag_ = 0;
    const std::vector<uint8_t> all = next();
    at_ = 0;
    tag_ = crc8(all.data(), all.size());
    if (!first && tag_ == was) ++tag_;
    return true;
}

std::vector<ServiceDescriptorWriter::Name> ServiceDescriptorWriter::names() const {
    std::vector<Name> n;
    if (!d_.station.empty()) n.push_back({kStation, &d_.station});
    for (const ServiceStream& s : d_.streams)
        if (!s.name.empty()) n.push_back({s.id, &s.name});
    return n;
}

std::vector<uint8_t> ServiceDescriptorWriter::next(size_t max_bytes) {
    std::vector<uint8_t> out;
    if (d_.empty()) return out;
    out.push_back(kServiceDescriptorType);
    out.push_back(static_cast<uint8_t>((kServiceDescriptorVersion << 4) | (d_.streams.size() << 1)));
    out.push_back(tag_);
    for (const ServiceStream& s : d_.streams) {
        out.push_back(static_cast<uint8_t>((s.id << 5) | (static_cast<unsigned>(s.form) << 3) | (s.voice ? 4u : 0u)));
        out.push_back(static_cast<uint8_t>(frameCode(s.frame_ms) << 5));
    }
    const std::vector<Name> n = names();
    if (n.empty()) return out;
    at_ %= n.size();
    for (size_t k = 0; k < n.size(); ++k) {   // each at most once
        const Name& name = n[at_];
        if (k > 0 && out.size() + 1 + name.text->size() > max_bytes) break;
        out.push_back(static_cast<uint8_t>((name.whose << 5) | name.text->size()));
        out.insert(out.end(), name.text->begin(), name.text->end());
        at_ = (at_ + 1) % n.size();
    }
    return out;
}

size_t ServiceDescriptorWriter::longest(size_t max_bytes) const {
    if (d_.empty()) return 0;
    const size_t table = 3 + 2 * d_.streams.size();
    size_t all = table, one = table;
    for (const Name& n : names()) {
        all += 1 + n.text->size();
        one = std::max(one, table + 1 + n.text->size());
    }
    return std::min(all, std::max(one, max_bytes));
}

// ---- reader ----

ServiceStatus ServiceDescriptorReader::take(const uint8_t* data, size_t len) {
    if (!data || len == 0) return ServiceStatus::BadLength;
    if (data[0] != kServiceDescriptorType) return ServiceStatus::UnknownType;
    if (len < 3) return ServiceStatus::BadLength;
    if ((data[1] >> 4) != kServiceDescriptorVersion) return ServiceStatus::UnknownVersion;
    const size_t count = (data[1] >> 1) & 7u;
    const uint8_t tag = data[2];
    size_t at = 3;
    if (len < at + 2 * count) return ServiceStatus::BadLength;

    ServiceDescriptor d;
    unsigned seen = 0;
    for (size_t i = 0; i < count; ++i, at += 2) {
        const unsigned id = data[at] >> 5, form = (data[at] >> 3) & 3u, code = data[at + 1] >> 5;
        if (id >= kServiceMaxStreams || form > 2 || code >= kFrameMs.size() || ((seen >> id) & 1u))
            return ServiceStatus::BadField;
        seen |= 1u << id;
        ServiceStream s;
        s.id = static_cast<uint8_t>(id);
        s.form = static_cast<ServiceForm>(form);
        s.voice = (data[at] & 4u) != 0;
        s.frame_ms = kFrameMs[code];
        d.streams.push_back(std::move(s));
    }

    // The names of the messages before stay while nothing else has changed.
    bool same = heard_ && tag == tag_ && d.streams.size() == d_.streams.size();
    for (size_t i = 0; same && i < count; ++i) {
        const ServiceStream &a = d.streams[i], &b = d_.streams[i];
        same = a.id == b.id && a.form == b.form && a.voice == b.voice && a.frame_ms == b.frame_ms;
    }
    if (same) d = d_;

    unsigned named = 0;
    while (at < len) {
        const unsigned whose = data[at] >> 5;
        const size_t n = data[at] & 31u;
        ++at;
        if (n == 0) break;   // the end of the list; a later version may go on after it
        if (n > len - at) return ServiceStatus::BadLength;
        if (((named >> whose) & 1u) || (whose != kStation && !((seen >> whose) & 1u)))
            return ServiceStatus::BadField;
        named |= 1u << whose;
        const std::string name = cleanServiceName(std::string(reinterpret_cast<const char*>(data) + at, n));
        at += n;
        if (whose == kStation) d.station = name;
        else for (ServiceStream& s : d.streams)
            if (s.id == whose) s.name = name;
    }

    if (!heard_ || d != d_) ++revision_;
    d_ = std::move(d);
    tag_ = tag;
    heard_ = true;
    return ServiceStatus::Ok;
}

void ServiceDescriptorReader::clear() {
    if (heard_) ++revision_;
    heard_ = false;
    d_ = ServiceDescriptor{};
}

} // namespace gw
