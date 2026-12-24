// air_tune_in_dump: every number of tune-ins that start at a preamble, through
// AirPilotReader and AirAcquire as a receiver runs them. Two builds that must
// behave alike there print the same text.
//
//   air_tune_in_dump PLAN RUNS SEED     PLAN 0 .. 3: FFT 64, SSB, FFT 128,
//                                       FFT 256; 4 .. 10: the factory presets
#include "air_acquire.hpp"
#include "air_pilot_reader.hpp"

#include "air_test_signal.hpp"

#include <cstdio>
#include <cstdlib>
#include <random>

using namespace gw;

namespace {

OFDMParams ofdmOf(size_t i) {
    if (i < 4) return airtest::measuredPlans()[i].p;
    struct Preset { uint16_t fft; uint32_t rate; CyclicPrefix cp; float bw; };
    static const Preset p[7] = {{256, 48000, CyclicPrefix::CP_1_4, 8000.f},   {256, 48000, CyclicPrefix::CP_1_8, 16000.f},
                                {512, 48000, CyclicPrefix::CP_1_8, 16000.f},  {1024, 48000, CyclicPrefix::CP_1_16, 20000.f},
                                {2048, 96000, CyclicPrefix::CP_1_32, 40000.f}, {4096, 192000, CyclicPrefix::CP_1_32, 80000.f},
                                {512, 48000, CyclicPrefix::CP_1_4, 6000.f}};
    OFDMParams q = airtest::ofdmOf(p[i - 4].fft, p[i - 4].rate, p[i - 4].cp, 0);
    q.target_bw_hz = p[i - 4].bw;
    return q;
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 4) {
        std::printf("air_tune_in_dump PLAN RUNS SEED\n");
        return 2;
    }
    const size_t plan_index = static_cast<size_t>(std::atoi(argv[1]));
    const size_t runs = static_cast<size_t>(std::atoi(argv[2]));
    const uint64_t seed = static_cast<uint64_t>(std::atoi(argv[3]));
    if (plan_index > 10) return 2;
    const OFDMParams ofdm = ofdmOf(plan_index);
    std::mt19937_64 rng(seed * 1009 + plan_index);
    for (size_t r = 0; r < runs; ++r) {
        airtest::SignalConfig c;
        c.ofdm = ofdm;
        c.fill_bytes = 2048;
        c.seed = rng();
        c.esn0_db = plan_index < 4 ? -4.37 : -3.37;
        c.cfo_hz = (static_cast<double>(rng() % 2001) - 1000.0) * 1e-5 * ofdm.sample_rate / ofdm.fft_size;
        c.clock_ppm = (r % 4 == 1) ? 100.0 : (r % 4 == 3) ? -200.0 : 0.0;
        const uint32_t pick = static_cast<uint32_t>(rng() % 64);
        uint32_t P_pre = 0;
        {
            airtest::Signal probe(c);
            P_pre = probe.P_pre();
        }
        c.first_frame = pick / P_pre * P_pre;
        airtest::Signal sig(c);
        const auto plan = sig.plan();
        const size_t S = plan->symbols, Ls = sig.symbolSamples();
        const size_t pre = static_cast<size_t>(sig.preambleSymbols()) * Ls;
        AirPilotReader reader(ofdm, plan, P_pre, sig.preambleSymbols());
        AirAcquire acq(plan, P_pre, sig.preambleSymbols());
        reader.reset(c.cfo_hz);
        ComplexBuf x;
        const size_t cp = ofdm.cpLength();
        const auto needed = [&](size_t end) { while (x.size() < end) sig.appendFrames(1, x); };
        const size_t F0 = pre - cp / 2;
        AirAcquire::Status status = AirAcquire::Status::Running;
        uint32_t replaced = 0;
        bool known = false;
        double sum_re = 0.0, sum_im = 0.0;
        size_t symbols = 0;
        const double limit = kAirSlipAgainLimitShare * airSlipGrid(*plan).dmax;
        while (status == AirAcquire::Status::Running) {
            const int64_t at = reader.nextStart();
            const size_t from = static_cast<size_t>(static_cast<int64_t>(F0) + at);
            needed(from + Ls);
            const PilotValues q = reader.read(x.data() + from);
            for (const auto& v : q) { sum_re += v.real(); sum_im += v.imag() * static_cast<double>(1 + symbols % 7); }
            status = acq.push(q);
            ++symbols;
            const CarrierAcquireInfo& info = acq.info();
            if (info.counter_known && (!known || info.counter_replaced != replaced)) {
                known = true;
                replaced = info.counter_replaced;
                reader.setRate(reader.rate() - info.slip_samples / static_cast<double>(S));
                reader.setCorrection(0.5 * sig.K() * reader.rate());
                acq.replaceStored(reader.referencedFrames());
            }
        }
        const CarrierAcquireInfo info = acq.info();
        if (status == AirAcquire::Status::Confirmed && std::fabs(info.slip_again_samples) > limit) {
            acq.failTiming();
            status = acq.status();
        }
        std::printf("%zu: f %llu ppm %.0f status %d fail %d symbols %zu word %d mode %u version %u counter %d %u "
                    "frames %u slip %.17g %.17g replaced %u rate %.17g sum %.17g %.17g",
                    r, static_cast<unsigned long long>(c.first_frame), c.clock_ppm, static_cast<int>(status),
                    static_cast<int>(acq.info().last_fail), symbols, info.word_known, info.mode, info.version,
                    info.counter_known, info.counter, info.frames_read, info.slip_samples, info.slip_again_samples,
                    info.counter_replaced, reader.rate(), sum_re, sum_im);
        if (info.word_known && info.counter_known) {
            const AirPilotTiming t = reader.timing(static_cast<uint8_t>(airWordEncode(info.mode, info.version)), info.counter);
            std::printf(" bd %.17g line %d %zu", t.bd, t.from_line, t.frames_fitted);
        }
        std::printf("\n");
    }
    return 0;
}
