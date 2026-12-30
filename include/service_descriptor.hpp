/**
 * @file service_descriptor.hpp
 * @brief What a station says about itself: the streams it sends, how each is
 *        coded, and names to show.
 *
 * It travels as a packet on the service stream (kLinkServiceStream), beside the
 * link-control message of air_control.hpp:
 *
 *   byte 0        message type, 0x02
 *   byte 1        7..4 version, 1; 3..1 number of streams N, 0 to 7; 0 zero
 *   byte 2        content tag: another one whenever the streams or names differ
 *   2 N bytes     one entry a stream:
 *                   first byte   7..5 stream number, 0 to 6
 *                                4..3 form: 0 mono, 1 one packet in stereo,
 *                                     2 a Mid and a Side packet
 *                                2    1 = voice, 0 = music
 *                                1..0 zero
 *                   second byte  7..5 packet length: 0 to 5 for 2.5, 5, 10, 20,
 *                                     40, and 60 ms
 *                                4..0 zero
 *   names         any number of: a byte with 7..5 the stream number, or 7 for
 *                 the station, and 4..0 the length L, 1 to 31; then L bytes of
 *                 UTF-8. A byte whose length is 0 ends the list.
 *
 * Bits given as zero are ignored on receipt, and so is whatever follows the end
 * of the list. The streams are in every message. The names need not be: a slow
 * link sends them in turn, so that no message holds the audio up for long, and
 * the reader keeps those it has while the tag stays the same.
 *
 * A message comes from the air and may hold anything. The reader takes a
 * message whole or not at all, holds at most seven streams and eight names, and
 * changes no setting.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace gw {

inline constexpr uint8_t kServiceDescriptorType    = 0x02;
inline constexpr uint8_t kServiceDescriptorVersion = 1;
inline constexpr size_t  kServiceMaxStreams        = 7;    ///< streams 0 to 6
inline constexpr size_t  kServiceNameBytes         = 31;   ///< of UTF-8, at the most
/** The longest message: every stream, and every name at its longest. */
inline constexpr size_t  kServiceMaxBytes =
    3 + 2 * kServiceMaxStreams + (kServiceMaxStreams + 1) * (1 + kServiceNameBytes);

enum class ServiceForm : uint8_t {
    Mono    = 0,
    Stereo  = 1,   ///< one packet coded in two channels
    MidSide = 2,   ///< a Mid and a Side packet
};

struct ServiceStream {
    uint8_t     id = 0;                      ///< 0 to 6
    ServiceForm form = ServiceForm::Mono;
    bool        voice = false;
    float       frame_ms = 20.f;             ///< 2.5, 5, 10, 20, 40, or 60
    std::string name;                        ///< UTF-8, empty when it has none
    bool operator==(const ServiceStream& o) const {
        return id == o.id && form == o.form && voice == o.voice && frame_ms == o.frame_ms && name == o.name;
    }
};

struct ServiceDescriptor {
    std::string                station;      ///< UTF-8, empty when it has none
    std::vector<ServiceStream> streams;
    bool empty() const { return station.empty() && streams.empty(); }
    const ServiceStream* stream(uint8_t id) const;
    bool operator==(const ServiceDescriptor& o) const { return station == o.station && streams == o.streams; }
    bool operator!=(const ServiceDescriptor& o) const { return !(*this == o); }
};

/** A name as it goes on the air and on the screen: valid UTF-8 of at most
 *  kServiceNameBytes, cut between characters, without control characters,
 *  characters that turn the direction of the text, or blanks at the ends. What
 *  is not UTF-8 is left out. */
std::string cleanServiceName(const std::string& text);

/** "music, stereo (Mid and Side), 20 ms". */
std::string serviceStreamText(const ServiceStream& s);

/** Makes the messages of one descriptor. */
class ServiceDescriptorWriter {
public:
    /** The descriptor to send from now on. Names are cleaned. False (nothing
     *  changed) for more than seven streams, a number above 6 or given twice,
     *  or a packet length Opus does not have. */
    bool set(const ServiceDescriptor& d);
    const ServiceDescriptor& descriptor() const { return d_; }
    uint8_t tag() const { return tag_; }

    /** The next message, of at most `max_bytes` where that leaves room for one
     *  name; names that do not fit go into the messages after it, in turn.
     *  Empty for an empty descriptor. */
    std::vector<uint8_t> next(size_t max_bytes = kServiceMaxBytes);
    /** Begin again with the first name. */
    void rewind() { at_ = 0; }

    /** Bytes of the longest message next() makes under that limit. */
    size_t longest(size_t max_bytes = kServiceMaxBytes) const;

private:
    struct Name { uint8_t whose; const std::string* text; };
    std::vector<Name> names() const;
    ServiceDescriptor d_;
    uint8_t tag_ = 0;
    size_t  at_ = 0;    ///< the name the next message starts with
};

enum class ServiceStatus {
    Ok,
    UnknownType,      ///< another kind of service message
    UnknownVersion,   ///< a later layout
    BadLength,        ///< cut short, or longer than any message
    BadField,         ///< a value this version does not have, or a stream given twice
};

/** Puts the messages of one station together. */
class ServiceDescriptorReader {
public:
    /** Read the data bytes of a service packet. Anything but Ok changes nothing. */
    ServiceStatus take(const uint8_t* data, size_t len);
    /** A message has been read since the last clear(). */
    bool heard() const { return heard_; }
    const ServiceDescriptor& descriptor() const { return d_; }
    /** Rises whenever descriptor() or heard() has changed; never falls. */
    uint64_t revision() const { return revision_; }
    /** Forget the station. */
    void clear();

private:
    ServiceDescriptor d_;
    uint8_t  tag_ = 0;
    bool     heard_ = false;
    uint64_t revision_ = 0;
};

} // namespace gw
