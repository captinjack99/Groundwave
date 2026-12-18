/**
 * @file air_detector_test.cpp
 * @brief Per-symbol impulse and dropout detector (air_detector.hpp): decisions
 *        on fixed seeded inputs for 45 and 197 cells, BPSK and 16-QAM, window
 *        order, look-ahead, applying a result, and mutants that must fail.
 *
 * Every symbol has noise variance 0.5 on every cell (unit signal power). The
 * noise source is a fixed mt19937 stream through Box-Muller, so the cells are
 * the same on every toolchain. `--dump` prints the pinned tables.
 */
#include "air_detector.hpp"
#include "symbol_mapper.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <random>
#include <string>
#include <vector>

using namespace gw;

namespace {

int g_failures = 0;
bool g_dump = false;
bool g_quiet = false;

void check(bool ok, const char* what) {
    if (!ok) { ++g_failures; if (!g_quiet) std::printf("  FAIL: %s\n", what); }
}

bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

constexpr float kNv = 0.5f;

struct Src {
    std::mt19937 gen;
    explicit Src(uint32_t seed) : gen(seed) {}
    uint32_t u32() { return static_cast<uint32_t>(gen()); }
    // two independent standard normals
    void gauss2(double& a, double& b) {
        const double u1 = (static_cast<double>(u32()) + 1.0) / 4294967297.0;
        const double u2 = static_cast<double>(u32()) / 4294967296.0;
        const double r = std::sqrt(-2.0 * std::log(u1));
        const double ph = 2.0 * 3.14159265358979323846 * u2;
        a = r * std::cos(ph);
        b = r * std::sin(ph);
    }
};

const ComplexBuf& points(bool qam) {
    static const ComplexBuf b = SymbolMapper(Modulation::BPSK).constellation();
    static const ComplexBuf q = SymbolMapper(Modulation::QAM16).constellation();
    return qam ? q : b;
}

// One symbol: amp * constellation point + complex noise of total variance noiseVar.
std::vector<ComplexSample> makeSymbol(Src& src, bool qam, size_t D, double amp, double noiseVar) {
    const ComplexBuf& pts = points(qam);
    std::vector<ComplexSample> y(D);
    const double sd = std::sqrt(noiseVar / 2.0);
    for (size_t k = 0; k < D; ++k) {
        const ComplexSample x = pts[src.u32() % pts.size()];
        double a, b;
        src.gauss2(a, b);
        y[k] = ComplexSample(static_cast<float>(amp * x.real() + sd * a),
                             static_cast<float>(amp * x.imag() + sd * b));
    }
    return y;
}

struct Case { size_t D; bool qam; };
const Case kCases[4] = {{45, false}, {45, true}, {197, false}, {197, true}};
const char* kScenario[4] = {"clean", "noise+20dB", "dropout4", "scaled0.5"};
constexpr int kNsym = 34;

struct SymSpec { double amp = 1.0, noise = kNv; };

std::vector<SymSpec> scenario(int sc) {
    std::vector<SymSpec> v(kNsym);
    if (sc == 1) v[17].noise = kNv * 100.0;
    if (sc == 2) for (int i = 15; i <= 18; ++i) v[static_cast<size_t>(i)].amp = 0.0;
    if (sc == 3) v[17].amp = 0.5;
    return v;
}

struct Cells { std::vector<std::vector<ComplexSample>> y; };

Cells makeStream(const Case& c, int sc, uint32_t seed) {
    Src src(seed);
    Cells out;
    for (const SymSpec& s : scenario(sc)) out.y.push_back(makeSymbol(src, c.qam, c.D, s.amp, s.noise));
    return out;
}

uint32_t seedOf(int ci, int sc) { return 1000u * static_cast<uint32_t>(ci + 1) + static_cast<uint32_t>(sc); }

// ---- Mutants: a wrong detector, applied to a real one's results.
enum class Mutant { None, NeverFlags, AlwaysFlags, KeepsVariance };

struct Out { AirDetResult r; float var; };

// What the receiver gets for symbol s: the result and the first cell's output variance.
Out decide(const AirDetector& det, int64_t s, int64_t last, Mutant m, const std::vector<ComplexSample>& y) {
    AirDetResult r = det.judge(s, last);
    if (m == Mutant::NeverFlags) r = AirDetResult();
    if (m == Mutant::AlwaysFlags) { r = AirDetResult(); r.state = AirDetState::Erased; r.m_low = 0.0; }
    std::vector<ComplexSample> yy = y;
    std::vector<float> nv(y.size(), kNv);
    if (m != Mutant::KeepsVariance) AirDetector::apply(r, yy.data(), nv.data(), y.size());
    return {r, nv[0]};
}

char stateChar(AirDetState s) {
    switch (s) {
    case AirDetState::Clean: return 'C';
    case AirDetState::Impulse: return 'I';
    case AirDetState::Rescaled: return 'R';
    case AirDetState::Erased: return 'E';
    }
    return '?';
}

struct Pin { int sym; double m_low; double var; };   // var < 0 stands for +infinity
struct Golden { const char* states; std::vector<Pin> pins; };

// Pinned decisions of the seeded streams, indexed [case][scenario]; full look-ahead.
const Golden kGolden[4][4] = {
    {
        {"CCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCC", {}},   // D=45 BPSK clean
        {"CCCCCCCCCCCCCCCCCICCCCCCCCCCCCCCCC", {{17, 1, 49.0645065}}},   // D=45 BPSK noise+20dB
        {"CCCCCCCCCCCCCCCEEEECCCCCCCCCCCCCCC", {{11, 0.490286459, 0.5}, {12, 0.490286459, 0.5}, {13, 0.446462527, 0.5}, {14, 0.404325746, 0.5}, {15, -0.12352083, -1}, {16, 0.000481385365, -1}, {17, -0.0345839502, -1}, {18, 0.0185955543, -1}, {19, 0.404589679, 0.5}, {20, 0.404716766, 0.5}, {21, 0.418274701, 0.5}, {22, 0.421929831, 0.5}}},   // D=45 BPSK dropout4
        {"CCCCCCCCCCCCCCCCCRCCCCCCCCCCCCCCCC", {{17, 0.14671812, 3.40789557}}}   // D=45 BPSK scaled0.5
    },
    {
        {"CCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCC", {}},   // D=45 16QAM clean
        {"CCCCCCCCCCCCCCCCCICCCCCCCCCCCCCCCC", {{17, 1, 32.5447006}}},   // D=45 16QAM noise+20dB
        {"CCCCCCCCCCCCCRCEEEERCCRCCCCCCCCCCC", {{11, 0.421243407, 0.5}, {12, 0.421243407, 0.5}, {13, 0.365700745, 1.36723804}, {14, 0.365700745, 0.5}, {15, -0.0800167389, -1}, {16, -0.161724514, -1}, {17, -0.162580997, -1}, {18, 0.0448085508, -1}, {19, 0.360947131, 1.38524425}, {20, 0.376822462, 0.5}, {21, 0.413777925, 0.5}, {22, 0.370884279, 1.34812927}}},   // D=45 16QAM dropout4
        {"CCCCCCCCCCCCCCCCCRCCCCCCCCCCCCCCCC", {{17, 0.23406006, 2.13620377}}}   // D=45 16QAM scaled0.5
    },
    {
        {"CCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCC", {}},   // D=197 BPSK clean
        {"CCCCCCCCCCCCCCCCCICCCCCCCCCCCCCCCC", {{17, 1, 51.6169548}}},   // D=197 BPSK noise+20dB
        {"CCCCCCCCCCCCCCCEEEECCCCCCCCCCCCCCC", {{13, 0.462946212, 0.5}, {14, 0.476454956, 0.5}, {15, 0.0349935656, -1}, {16, -0.0307325696, -1}, {17, -0.033723807, -1}, {18, -0.0730418764, -1}, {19, 0.42171089, 0.5}, {20, 0.446397348, 0.5}}},   // D=197 BPSK dropout4
        {"CCCCCCCCCCCCCCCCCRCCCCCCCCCCCCCCCC", {{17, 0.294559411, 1.69745052}}}   // D=197 BPSK scaled0.5
    },
    {
        {"CCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCC", {}},   // D=197 16QAM clean
        {"CCCCCCCCCCCCCCCCCICCCCCCCCCCCCCCCC", {{17, 1, 46.275135}}},   // D=197 16QAM noise+20dB
        {"CCCCCCCCCCCCCCCEEEECCCCCCCCCCCCCCC", {{13, 0.406568748, 0.5}, {14, 0.497871402, 0.5}, {15, -0.0260101614, -1}, {16, -0.0213459007, -1}, {17, -0.0462585794, -1}, {18, -0.0274501773, -1}, {19, 0.234132402, 0.5}, {20, 0.438374317, 0.5}}},   // D=197 16QAM dropout4
        {"CCCCCCCCCCCCCCCCCRCCCCCCCCCCCCCCCC", {{17, 0.336973398, 1.4837966}}}   // D=197 16QAM scaled0.5
    }
};

int runVectors(Mutant m) {
    const int before = g_failures;
    for (int ci = 0; ci < 4; ++ci) {
        const Case& c = kCases[ci];
        for (int sc = 0; sc < 4; ++sc) {
            const Cells cells = makeStream(c, sc, seedOf(ci, sc));
            AirDetector det(points(c.qam), c.D);
            std::vector<float> nv(c.D, kNv);
            for (const auto& y : cells.y) det.push(y.data(), nv.data());
            std::string states;
            std::vector<Out> outs;
            for (int s = 0; s < kNsym; ++s) {
                outs.push_back(decide(det, s, det.pushed() - 1, m, cells.y[static_cast<size_t>(s)]));
                states += stateChar(outs.back().r.state);
            }
            char tag[96];
            std::snprintf(tag, sizeof(tag), "D=%zu %s %s", c.D, c.qam ? "16QAM" : "BPSK", kScenario[sc]);
            if (g_dump) {
                std::printf("    {\"%s\", {", states.c_str());
                for (int s = 0; s < kNsym; ++s) {
                    const Out& o = outs[static_cast<size_t>(s)];
                    if (o.r.state == AirDetState::Clean && o.r.m_low == 1.0) continue;
                    const double v = std::isfinite(o.var) ? static_cast<double>(o.var) : -1.0;
                    std::printf("{%d, %.9g, %.9g}, ", s, o.r.m_low, v);
                }
                std::printf("}},   // %s\n", tag);
                continue;
            }
            const Golden& g = kGolden[ci][sc];
            std::string msg = std::string(tag) + ": states";
            check(states == g.states, msg.c_str());
            if (states != g.states && !g_quiet) std::printf("    got %s\n    want %s\n", states.c_str(), g.states);
            for (const Pin& p : g.pins) {
                const Out& o = outs[static_cast<size_t>(p.sym)];
                msg = std::string(tag) + ": m_low of symbol " + std::to_string(p.sym);
                check(near(o.r.m_low, p.m_low, 1e-4 * std::max(1.0, std::fabs(p.m_low))), msg.c_str());
                msg = std::string(tag) + ": variance of symbol " + std::to_string(p.sym);
                if (p.var < 0) check(!std::isfinite(o.var), msg.c_str());
                else check(near(o.var, p.var, 1e-4 * std::max(1.0, p.var)), msg.c_str());
            }
        }
    }
    return g_failures - before;
}

// Decisions that follow from the cells alone, recomputed here with no detector code.
int runSemantics(Mutant m) {
    const int before = g_failures;
    for (int ci = 0; ci < 4; ++ci) {
        const Case& c = kCases[ci];
        for (int sc = 0; sc < 4; ++sc) {
            const Cells cells = makeStream(c, sc, seedOf(ci, sc));
            AirDetector det(points(c.qam), c.D);
            std::vector<float> nv(c.D, kNv);
            for (const auto& y : cells.y) det.push(y.data(), nv.data());
            char tag[96];
            std::snprintf(tag, sizeof(tag), "D=%zu %s %s", c.D, c.qam ? "16QAM" : "BPSK", kScenario[sc]);
            for (int s = 0; s < kNsym; ++s) {
                const auto& y = cells.y[static_cast<size_t>(s)];
                double P = 0;
                for (const auto& v : y) P += std::norm(v);
                P /= static_cast<double>(c.D);
                const Out o = decide(det, s, det.pushed() - 1, m, y);
                const bool zero = sc == 2 && s >= 15 && s <= 18;
                const std::string base = std::string(tag) + " symbol " + std::to_string(s);
                const bool nearBlock = s >= 15 - static_cast<int>(det.windowSymbols()) &&
                                       s <= 18 + static_cast<int>(det.windowSymbols());
                if (sc == 2 && !zero && nearBlock) continue;   // a clean symbol next to a dropout may be called low
                if (sc == 0 || (sc == 1 && s != 17) || (sc == 2 && !zero) || (sc == 3 && s != 17)) {
                    // a symbol the damage did not touch keeps its variance and values
                    if (o.r.state != AirDetState::Clean || o.var != kNv)
                        check(false, (base + ": untouched symbol changed").c_str());
                } else if (sc == 1) {
                    // an impulse is kept and its variance raised by the excess power
                    check(o.r.state == AirDetState::Impulse, (base + ": impulse flagged").c_str());
                    check(near(o.var, kNv + (P - 1.0 - kNv), 2e-4 * P), (base + ": impulse variance").c_str());
                } else if (zero) {
                    // zero amplitude: the window mean is the symbol's own S = P - nv, below the floor
                    check(o.r.state == AirDetState::Erased, (base + ": dropout erased").c_str());
                    check(!std::isfinite(o.var), (base + ": erased variance not finite").c_str());
                    check(near(o.r.m_low, P - kNv, 1e-5), (base + ": m_low is own S").c_str());
                } else {
                    // a half-amplitude symbol: S = 0.25 on BPSK; weak evidence on 16-QAM with 45 cells
                    if (!c.qam || c.D == 197) {
                        check(o.r.state == AirDetState::Rescaled, (base + ": scaled symbol rescaled").c_str());
                        check(near(o.r.m_low, P - kNv, 1e-5), (base + ": m_low is own S").c_str());
                        const double a2 = std::min(1.0, P - kNv);
                        check(near(o.var, kNv / a2, 2e-5 * (kNv / a2)), (base + ": variance divided by a^2").c_str());
                    }
                }
            }
        }
    }
    return g_failures - before;
}

// ---- Exact cells (no noise) for the window rules.
std::vector<ComplexSample> exactSymbol(size_t D, double S, double impI = 0.0) {
    const double a = std::sqrt(S + static_cast<double>(kNv));   // P = a^2, S = P - nv
    std::vector<ComplexSample> y(D);
    for (size_t k = 0; k < D; ++k)
        y[k] = ComplexSample(static_cast<float>((k & 1) ? -a : a), static_cast<float>(impI));
    return y;
}

void pushAll(AirDetector& det, const std::vector<std::vector<ComplexSample>>& syms) {
    std::vector<float> nv(det.cellsPerSymbol(), kNv);
    for (const auto& y : syms) det.push(y.data(), nv.data());
}

void testWindowOrder() {
    std::printf("window order\n");
    auto eq = [](const std::vector<size_t>& a, std::initializer_list<size_t> b) {
        return a == std::vector<size_t>(b);
    };
    check(eq(AirDetector::windowLengths(197), {1, 2, 4, 5}), "D=197 tries 1, 2, 4, 5");
    check(eq(AirDetector::windowLengths(45), {1, 2, 4, 8, 15}), "D=45 (W=14) tries 1, 2, 4, 8, 15");
    check(eq(AirDetector::windowLengths(65), {1, 2, 4, 8, 11}), "D=65 (W=10) tries 1, 2, 4, 8, 11");
    check(eq(AirDetector::windowLengths(85), {1, 2, 4, 8, 9}), "D=85 (W=8) tries 1, 2, 4, 8, 9");
    check(eq(AirDetector::windowLengths(1024), {1, 2}), "D=1024 (W=1) tries 1, 2");
    check(eq(AirDetector::windowLengths(600), {1, 2}), "D=600 (W=1) tries 1, 2");
    check(eq(AirDetector::windowLengths(1), {1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 601}), "D=1 ends at W+1 = 601");
    AirDetector d197(points(false), 197);
    check(d197.windowSymbols() == 4, "W = 4 on 197 cells");
    check(AirDetector(points(false), 45).windowSymbols() == 14, "W = 14 on 45 cells");

    // The length that decides is the first one in the order, and its mean is m_low.
    const size_t D = 197;
    {   // length 2 decides
        AirDetector det(points(false), D);
        pushAll(det, {exactSymbol(D, 0.40), exactSymbol(D, 0.58)});
        const AirDetResult r = det.judge(1, 1);
        check(r.state == AirDetState::Rescaled && near(r.m_low, 0.49, 1e-5), "length 2 window: m_low 0.49");
        check(near(r.scale, std::sqrt(0.49), 1e-5), "length 2 window: scale sqrt(m_low)");
    }
    {   // length 4 decides
        AirDetector det(points(false), D);
        pushAll(det, {exactSymbol(D, 0.30), exactSymbol(D, 0.55), exactSymbol(D, 0.55), exactSymbol(D, 0.55)});
        const AirDetResult r = det.judge(3, 3);
        check(r.state == AirDetState::Rescaled && near(r.m_low, 0.4875, 1e-5), "length 4 window: m_low 0.4875");
    }
    {   // length W+1 = 5 decides
        AirDetector det(points(false), D);
        pushAll(det, {exactSymbol(D, 0.28), exactSymbol(D, 0.55), exactSymbol(D, 0.55), exactSymbol(D, 0.55),
                      exactSymbol(D, 0.55)});
        const AirDetResult r = det.judge(4, 4);
        check(r.state == AirDetState::Rescaled && near(r.m_low, 0.496, 1e-5), "length 5 window: m_low 0.496");
    }
    {   // a window of 6 is never tried
        AirDetector det(points(false), D);
        pushAll(det, {exactSymbol(D, 0.28), exactSymbol(D, 0.55), exactSymbol(D, 0.55), exactSymbol(D, 0.55),
                      exactSymbol(D, 0.55), exactSymbol(D, 0.55)});
        const AirDetResult r = det.judge(5, 5);
        check(r.state == AirDetState::Clean && r.m_low == 1.0, "no window longer than W+1");
    }
    {   // the first window in order wins: lengths 1 and 2 both low, m_low is the length 1 mean
        AirDetector det(points(false), D);
        pushAll(det, {exactSymbol(D, 0.20), exactSymbol(D, 0.30)});
        const AirDetResult r = det.judge(1, 1);
        check(near(r.m_low, 0.30, 1e-5), "shorter window decides first");
    }
}

void testLookAhead() {
    std::printf("look-ahead\n");
    check(kLookAhead == 0, "kLookAhead is 0");
    const size_t D = 197;
    AirDetector det(points(false), D);
    pushAll(det, {exactSymbol(D, 0.55), exactSymbol(D, 0.20)});
    const AirDetResult p = det.provisional(0);
    check(p.state == AirDetState::Clean, "no look-ahead: symbol 0 is clean");
    const AirDetResult f = det.judge(0, 1);
    check(f.state == AirDetState::Rescaled && near(f.m_low, 0.375, 1e-5), "one symbol of look-ahead: low, m_low 0.375");
    const AirDetResult g = det.judge(0, 50);
    check(g.state == f.state && g.m_low == f.m_low, "last beyond the newest symbol is clamped");
    const AirDetResult p2 = det.provisional(1);
    check(p2.state == AirDetState::Rescaled && near(p2.m_low, 0.20, 1e-5), "symbol 1 alone is low");
}

void testRules() {
    std::printf("rules\n");
    const size_t D = 197;
    {   // erase below the floor, rescale above
        AirDetector det(points(false), D);
        pushAll(det, {exactSymbol(D, 0.05)});
        check(det.judge(0, 0).state == AirDetState::Erased, "S = 0.05 is erased");
        AirDetector d2(points(false), D);
        pushAll(d2, {exactSymbol(D, 0.15)});
        const AirDetResult r = d2.judge(0, 0);
        check(r.state == AirDetState::Rescaled && near(r.scale, std::sqrt(0.15), 1e-5), "S = 0.15 is rescaled by sqrt(0.15)");
    }
    {   // the symbol's own estimate at or above kDropOwn is not low, though its window is
        AirDetector det(points(false), D);
        pushAll(det, {exactSymbol(D, 0.10), exactSymbol(D, 0.10), exactSymbol(D, 0.10), exactSymbol(D, 0.80)});
        const AirDetResult r = det.judge(3, 3);
        check(r.state == AirDetState::Clean && near(r.m_low, 0.45, 1e-5), "own S above kDropOwn stays clean");
    }
    {   // impulse symbols are left out of the windows
        AirDetector det(points(false), D);
        pushAll(det, {exactSymbol(D, 0.40), exactSymbol(D, 0.40), exactSymbol(D, 0.0, 1.0), exactSymbol(D, 0.55)});
        check(det.judge(2, 2).state == AirDetState::Impulse, "a quadrature component is an impulse on BPSK");
        const AirDetResult r = det.judge(3, 3);
        check(r.state == AirDetState::Rescaled && near(r.m_low, 0.45, 1e-5), "impulse symbol left out: mean of the other three");
    }
    {   // an impulse keeps its values and raises the variance by P - 1 - nv
        AirDetector det(points(false), D);
        std::vector<ComplexSample> y = exactSymbol(D, 0.0, 3.0);   // P = 0.5 + 9
        pushAll(det, {y});
        const AirDetResult r = det.judge(0, 0);
        std::vector<float> nv(D, kNv);
        const std::vector<ComplexSample> y0 = y;
        AirDetector::apply(r, y.data(), nv.data(), D);
        const double P = 0.5 + 9.0;
        check(r.state == AirDetState::Impulse && y == y0, "impulse keeps its values");
        check(near(nv[0], kNv + (P - 1.0 - kNv), 1e-4) && near(nv[D - 1], nv[0], 0), "impulse variance P - 1");
    }
    {   // apply: rescale divides values by a and variances by a^2; erase is not finite
        AirDetResult r; r.state = AirDetState::Rescaled; r.scale = 0.5f;
        ComplexSample y[2] = {{1.f, 2.f}, {-1.f, 0.f}};
        float nv[2] = {0.5f, 1.f};
        AirDetector::apply(r, y, nv, 2);
        check(y[0] == ComplexSample(2.f, 4.f) && y[1] == ComplexSample(-2.f, 0.f), "rescale divides values by a");
        check(nv[0] == 2.f && nv[1] == 4.f, "rescale divides variances by a^2");
        r.state = AirDetState::Erased;
        AirDetector::apply(r, y, nv, 2);
        check(!std::isfinite(nv[0]) && !std::isfinite(nv[1]) && nv[0] > 0.f, "erased variance is +infinity");
    }
    {   // cells that are erasures on their own are left out of the statistics
        AirDetector det(points(false), D);
        std::vector<ComplexSample> y = exactSymbol(D, 0.30);
        std::vector<float> nv(D, kNv);
        for (size_t k = 0; k < 20; ++k) y[k] = ComplexSample(std::numeric_limits<float>::quiet_NaN(), 0.f);
        for (size_t k = 20; k < 30; ++k) nv[k] = 0.f;
        det.push(y.data(), nv.data());
        const AirDetResult r = det.judge(0, 0);
        check(r.state == AirDetState::Rescaled && near(r.m_low, 0.30, 1e-5), "erased cells do not enter the statistics");
        std::vector<ComplexSample> all(D, ComplexSample(std::numeric_limits<float>::infinity(), 0.f));
        det.push(all.data(), std::vector<float>(D, kNv).data());
        check(det.judge(1, 1).state == AirDetState::Clean, "a symbol of erasures is clean (nothing to judge)");
    }
    {   // reset, release, bounds
        AirDetector det(points(false), D);
        pushAll(det, {exactSymbol(D, 1.0), exactSymbol(D, 1.0), exactSymbol(D, 1.0)});
        check(det.pushed() == 3 && det.known(0) && det.known(2) && !det.known(3), "symbols known after pushes");
        det.release(2);
        check(!det.known(1) && det.known(2), "release drops earlier symbols");
        bool threw = false;
        try { det.judge(1, 2); } catch (const std::out_of_range&) { threw = true; }
        check(threw, "judge of a released symbol throws");
        det.reset();
        check(det.pushed() == 0 && !det.known(0), "reset forgets every symbol");
        pushAll(det, {exactSymbol(D, 1.0)});
        check(det.known(0) && det.pushed() == 1, "the first push after reset is symbol 0");
        bool bad = false;
        try { AirDetector(points(false), 0); } catch (const std::invalid_argument&) { bad = true; }
        check(bad, "zero cells is refused");
    }
    {   // a window that would reach a released symbol is not used
        AirDetector det(points(false), D);
        pushAll(det, {exactSymbol(D, 0.30), exactSymbol(D, 0.55), exactSymbol(D, 0.55), exactSymbol(D, 0.55)});
        det.release(1);
        const AirDetResult r = det.judge(3, 3);
        check(r.state == AirDetState::Clean, "window reaching a released symbol is skipped");
    }
}

void testFalseAlarms() {
    std::printf("false flags on clean signal\n");
    for (int ci = 0; ci < 4; ++ci) {
        const Case& c = kCases[ci];
        Src src(777u + static_cast<uint32_t>(ci));
        AirDetector det(points(c.qam), c.D);
        std::vector<float> nv(c.D, kNv);
        const int N = 4000;
        for (int s = 0; s < N; ++s) {
            const auto y = makeSymbol(src, c.qam, c.D, 1.0, kNv);
            det.push(y.data(), nv.data());
        }
        int flagged = 0;
        for (int s = 0; s + 20 < N; ++s)
            if (det.judge(s, s + 20).state != AirDetState::Clean) ++flagged;
        if (g_dump) std::printf("  false flags D=%zu %s: %d of %d\n", c.D, c.qam ? "16QAM" : "BPSK", flagged, N - 20);
        char what[96];
        std::snprintf(what, sizeof(what), "D=%zu %s: fewer than 1e-3 of clean symbols flagged", c.D, c.qam ? "16QAM" : "BPSK");
        check(flagged < (N - 20) / 1000, what);
    }
}

// Prints the cells of the sixteen seeded streams, one symbol a line (re im re im ...),
// so another program can run the same cells through its own detector.
void printCells() {
    for (int ci = 0; ci < 4; ++ci)
        for (int sc = 0; sc < 4; ++sc) {
            const Cells cells = makeStream(kCases[ci], sc, seedOf(ci, sc));
            std::printf("STREAM %d %d %zu %d %d\n", ci, sc, kCases[ci].D, kCases[ci].qam ? 1 : 0, kNsym);
            for (const auto& y : cells.y) {
                for (const auto& v : y) std::printf("%.9g %.9g ", v.real(), v.imag());
                std::printf("\n");
            }
        }
}

}  // namespace

int main(int argc, char** argv) {
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--dump")) g_dump = true;
        if (!std::strcmp(argv[i], "--cells")) { printCells(); return 0; }
    }
    if (g_dump) {
        runVectors(Mutant::None);
        testFalseAlarms();
        return 0;
    }

    std::printf("golden vector 18: detector decisions on fixed inputs\n");
    check(runVectors(Mutant::None) == 0, "vectors");
    check(runSemantics(Mutant::None) == 0, "semantics");
    testWindowOrder();
    testLookAhead();
    testRules();
    testFalseAlarms();

    // A detector that never flags, one that always flags, and one that leaves
    // the variance as it was must each fail the vectors and the semantics.
    std::printf("mutants\n");
    const int keep = g_failures;
    const Mutant ms[3] = {Mutant::NeverFlags, Mutant::AlwaysFlags, Mutant::KeepsVariance};
    const char* names[3] = {"never flags", "always flags", "keeps the input variance"};
    int seen[3] = {0, 0, 0};
    for (int i = 0; i < 3; ++i) {
        g_quiet = true;
        seen[i] = runVectors(ms[i]) + runSemantics(ms[i]);
        g_quiet = false;
    }
    g_failures = keep;
    for (int i = 0; i < 3; ++i) {
        char what[96];
        std::snprintf(what, sizeof(what), "a detector that %s fails the vectors", names[i]);
        check(seen[i] > 0, what);
    }

    if (g_failures) { std::printf("air_detector_test: %d FAILED\n", g_failures); return 1; }
    std::printf("air_detector_test: all passed\n");
    return 0;
}
