/**
 * @file cli_service.hpp
 * @brief The service descriptor in the command-line tools: the names sent, what
 *        is printed of a station, and which stream is decoded.
 */
#pragma once

#include "cli_text.hpp"
#include "../include/carrier_link.hpp"
#include "../include/service_descriptor.hpp"

#include <cstdint>
#include <string>

namespace gw::cli {

inline bool isServiceNameOption(const std::string& a) {
    return a == "--station" || a == "--stream-name";
}

/** Take --station or --stream-name into `d`, which holds the one stream sent.
 *  Says so when the name goes out changed. */
inline void takeServiceName(const std::string& a, const std::string& v, ServiceDescriptor& d) {
    std::string& name = a == "--station" ? d.station : d.streams.front().name;
    name = cleanServiceName(v);
    if (name != v)
        say(stderr, "Warning: %s is sent as \"%s\" (at most 31 bytes of UTF-8, no control "
            "characters, no blanks at the ends).\n", a.c_str(), name.c_str());
}

/** The share of the strong layer the descriptor takes, for fitting the audio. */
inline double serviceShare(const CarrierLinkConfig& cfg, uint8_t mode, const ServiceDescriptor& d) {
    ServiceDescriptorWriter w;
    return w.set(d) ? carrierDescriptorPlan(cfg, mode, w).share : 0.0;
}

/** The station a receiver hears, and the one stream decoded of it. */
class Listening {
public:
    uint32_t stream = 0;     ///< the stream decoded
    bool     given = false;  ///< chosen with --stream, and so kept

    /** Call after CarrierRx::process(). The receiver forgets the station with
     *  the lock; what was heard last is kept for the report. */
    void follow(const CarrierRx& rx) {
        const ServiceDescriptorReader& s = rx.service();
        if (s.revision() == seen_) return;
        seen_ = s.revision();
        if (s.heard()) station_ = s.descriptor();
    }

    /** Whether a packet belongs to the stream decoded. Without --stream that is
     *  stream 0; where the station says it has none, the first one it announces
     *  and sends. */
    bool take(uint8_t id) {
        if (!given && !taken_ && !station_.stream(0) && station_.stream(id)) stream = id;
        if (id != stream) return false;
        taken_ = true;
        return true;
    }

    void report() const {
        if (!station_.station.empty()) say(stderr, "Station: %s\n", station_.station.c_str());
        for (const ServiceStream& s : station_.streams)
            say(stderr, "Stream %u%s%s: %s%s\n", static_cast<unsigned>(s.id), s.name.empty() ? "" : ", ",
                s.name.c_str(), serviceStreamText(s).c_str(), s.id == stream ? " (decoded)" : "");
    }

private:
    ServiceDescriptor station_;
    uint64_t seen_ = 0;
    bool     taken_ = false;
};

} // namespace gw::cli
