// A station that comes up, a receiver begun anew, and one that goes and returns:
//   carrier_rx_rise_test weak P UNDER WEAK_S [N]   a station long under what can be read, then 6 dB over the loss point:
//                                                time to its first packet, and that of a receiver switched on at the rise
//   carrier_rx_rise_test reset P                   the receiver after reset() hears a second recording as a new one does
//   carrier_rx_rise_test back P                    a preamble by itself in a pause: the return to the lost place still reads the station
#define main preambles_main
#include "carrier_preambles_test.cpp"
#undef main

namespace {

struct Run { double first = -1.0; CarrierRxStats st; CarrierRx::SlipStatsForTest slip; size_t packets = 0, failed = 0; };

/// Gives y[from, to) to rx in parts of 10 ms; the time of the first packet counts from `from`.
Run give(CarrierRx& rx, const ComplexBuf& y, size_t from, size_t to) {
    Run r;
    const double fs = rx.config().ofdm.sample_rate;
    const size_t part = static_cast<size_t>(fs / 100);
    for (size_t k = from; k < to; k += part) {
        rx.process(y.data() + k, std::min(part, to - k));
        for (const CarrierRxFrame& f : rx.takeFrames()) r.failed += f.stream.failed;
        LinkPacket p;
        while (rx.pop(p)) if (r.packets++ == 0) r.first = static_cast<double>(k - from) / fs;
    }
    r.st = rx.stats(); r.slip = rx.slipStatsForTest();
    return r;
}

void weak(size_t plan, double under, double weak_s, size_t n, bool all) {
    for (const AirPreambles how : {AirPreambles::Beacon, AirPreambles::Cadence, AirPreambles::None}) {
        if (how != AirPreambles::Beacon && !all) continue;
        const CarrierLinkConfig cfg = configOf(plan, how);
        const double fs = cfg.ofdm.sample_rate;
        for (size_t i = 0; i < n; ++i) {
            const uint32_t P = cfg.air.preamble_every_frames;
            Air a = send(cfg, static_cast<uint32_t>((8 + 13 * i) % 64 / P * P), framesFor(cfg, weak_s) + std::max<size_t>(90, framesFor(cfg, 45.0)));
            const size_t skip = a.at[1] + 777 * (i + 1), rise = skip + static_cast<size_t>(weak_s * fs);
            const float g = static_cast<float>(std::pow(10.0, -0.05 * (under + 6.0)));
            for (size_t k = 0; k < rise; ++k) a.x[k] *= g;
            // The noise is set by the strong part.
            double e = 0.0;
            for (size_t k = rise; k < a.x.size(); ++k) e += std::norm(a.x[k]);
            const double var = e / static_cast<double>(a.x.size() - rise) * std::pow(10.0, -0.1 * (linkModeLossPointDb(48) + 6.0));
            std::mt19937_64 rng(900 + i);
            std::normal_distribution<float> gn(0.f, static_cast<float>(std::sqrt(0.5 * var)));
            for (ComplexSample& v : a.x) v += ComplexSample(gn(rng), gn(rng));
            const CarrierLinkConfig rc = configOf(plan, AirPreambles::Beacon);
            CarrierRx rx(rc), fresh(rc);
            const Run before = give(rx, a.x, skip, rise), after = give(rx, a.x, rise, a.x.size()), anew = give(fresh, a.x, rise, a.x.size());
            std::printf("  %-8s %zu: weak: attempts %llu refused %llu locks %llu packets %zu; from the rise on: first %.2f s (attempts %llu refused %llu), switched on there %.2f s\n",
                        nameOf(how), i, static_cast<unsigned long long>(before.st.air_attempts), static_cast<unsigned long long>(before.st.air_refused_places),
                        static_cast<unsigned long long>(before.st.acquisitions), before.packets, after.first,
                        static_cast<unsigned long long>(after.st.air_attempts - before.st.air_attempts),
                        static_cast<unsigned long long>(after.st.air_refused_places - before.st.air_refused_places), anew.first);
            check(after.first >= 0.0 && after.first < anew.first + 3.0, "a station that has been weak is found late");
        }
    }
}

void reset(size_t plan) {
    const CarrierLinkConfig full = configOf(plan, AirPreambles::Cadence), none = configOf(plan, AirPreambles::None);
    const uint32_t P = full.air.preamble_every_frames;
    Air a = send(full, 0, 6 * P + 2), b = send(none, 0, 8 * P + 2);
    addNoise(a.x, 6.0, 48, 1); addNoise(b.x, 6.0, 48, 2);
    CarrierRx fresh(configOf(plan, AirPreambles::Beacon));
    const Run want = give(fresh, b.x, 0, b.x.size());
    for (uint32_t k = 1; k <= 5; ++k) {
        // The first recording ends one frame behind its k-th place within the superframe.
        CarrierRx rx(configOf(plan, AirPreambles::Beacon));
        const size_t end = a.at[k * P + 1];
        give(rx, a.x, 0, end);
        rx.reset();
        const Run got = give(rx, b.x, 0, b.x.size());
        std::printf("  k %u: packets %zu for %zu, failed %zu for %zu, preambles missed %llu for %llu, slips %llu for %llu, places preamble %llu for %llu\n", k, got.packets, want.packets,
                    got.failed, want.failed, static_cast<unsigned long long>(got.st.preambles_missed), static_cast<unsigned long long>(want.st.preambles_missed),
                    static_cast<unsigned long long>(got.slip.slips), static_cast<unsigned long long>(want.slip.slips),
                    static_cast<unsigned long long>(got.slip.places_preamble), static_cast<unsigned long long>(want.slip.places_preamble));
        check(got.packets == want.packets && got.st.preambles_missed == want.st.preambles_missed && got.slip.slips == want.slip.slips, "reset() leaves something behind");
    }
}

void back(size_t plan, size_t n) {
    const CarrierLinkConfig cfg = configOf(plan, AirPreambles::Cadence);
    const double fs = cfg.ofdm.sample_rate, frame_s = static_cast<double>(carrierFrameSamples(cfg)) / fs;
    const uint32_t P = cfg.air.preamble_every_frames;
    for (const bool only : {true, false})
        for (const bool stray : {false, true}) {
            size_t returns = 0, locks = 0, found = 0;
            double sum = 0.0, most = 0.0;
            for (size_t i = 0; i < n; ++i) {
                const size_t lock = std::max<size_t>(12, framesFor(cfg, 4.0)), gap = framesFor(cfg, 4.0) + 3 * P + i;
                Air a = send(cfg, 0, lock + gap + framesFor(cfg, 8.0) + P);
                const size_t off = a.at[lock] + i * 311, on = a.at[lock + gap] + i * 173 + static_cast<size_t>(0.3 * frame_s * fs);
                ComplexBuf y = a.x;
                for (size_t k = off; k < on; ++k) y[k] = 0.f;
                if (stray) {   // the station's own preamble gets through, with nothing behind it
                    size_t f = lock + gap / 2;
                    while (a.counter[f] % P != 0) ++f;
                    const size_t pre = carrierPreambleSamples(cfg);
                    std::copy(a.x.begin() + static_cast<std::ptrdiff_t>(a.at[f] - pre), a.x.begin() + static_cast<std::ptrdiff_t>(a.at[f]), y.begin() + static_cast<std::ptrdiff_t>(a.at[f] - pre));
                }
                double e = 0.0;
                for (size_t k = 0; k < off; ++k) e += std::norm(y[k]);
                const double var = e / static_cast<double>(off) * std::pow(10.0, -0.1 * (linkModeLossPointDb(48) + 6.0));
                std::mt19937_64 rng(70 + i);
                std::normal_distribution<float> gn(0.f, static_cast<float>(std::sqrt(0.5 * var)));
                for (ComplexSample& v : y) v += ComplexSample(gn(rng), gn(rng));
                CarrierRx rx(configOf(plan, AirPreambles::Beacon));
                give(rx, y, 0, off);
                CarrierRx::TrackingForTest t;
                t.return_only = only;
                rx.setTrackingForTest(t);
                give(rx, y, off, on);
                const CarrierRxStats was = rx.stats();
                const Run r = give(rx, y, on, y.size());
                returns += static_cast<size_t>(r.st.air_returns - was.air_returns);
                locks += static_cast<size_t>(r.st.air_return_locks - was.air_return_locks);
                if (r.first >= 0.0) { ++found; sum += r.first; most = std::max(most, r.first); }
            }
            std::printf("  %-9s P %u %s, %s: back in %zu of %zu, mean %.2f s most %.2f s, returns tried %zu locks by them %zu\n", kNames[plan], P,
                        only ? "the return alone" : "the whole search", stray ? "a preamble in the pause" : "an empty pause", found, n,
                        found ? sum / static_cast<double>(found) : -1.0, most, returns, locks);
        }
}

} // namespace

int main(int argc, char** argv) {
    const std::string what = argc > 1 ? argv[1] : "";
    const size_t plan = argc > 2 ? static_cast<size_t>(std::atoi(argv[2])) : 0;
    if (what == "weak") weak(plan, argc > 3 ? std::atof(argv[3]) : 6.0, argc > 4 ? std::atof(argv[4]) : 40.0, argc > 5 ? static_cast<size_t>(std::atoi(argv[5])) : 3, argc > 6);
    else if (what == "reset") reset(plan);
    else if (what == "back") back(plan, argc > 3 ? static_cast<size_t>(std::atoi(argv[3])) : 8);
    else return 2;
    std::printf("%d failed\n", g_failures);
    return g_failures ? 1 : 0;
}
