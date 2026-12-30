/**
 * @file air_detector_test.cpp
 * @brief Per-symbol impulse and dropout detector (air_detector.hpp): decisions
 *        on fixed seeded inputs for 45 and 197 cells, BPSK and 16-QAM, window
 *        order, look-ahead, applying a result, and mutants that must fail.
 *
 * In the pinned streams every cell has noise variance 0.5 (unit signal power);
 * the later parts state their own. The noise source is a fixed mt19937 stream through Box-Muller, so the cells are
 * the same on every toolchain. `--dump` prints the pinned tables.
 */
#include "air_detector.hpp"
#include "symbol_mapper.hpp"

#include <algorithm>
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
        {"CCCCCCCCCCCCCCCCCICCCCCCCCCCCCCCCC", {{17, 1, 51.6922989}}},   // D=45 BPSK noise+20dB
        {"CCCCCCCCCCCCCCCEEEECRCCRCCCCCCCCCC", {{11, 0.43259184, 0.5}, {12, 0.43259184, 0.5}, {13, 0.444737237, 0.5}, {14, 0.470647127, 0.5}, {15, -0.0808467528, -1}, {16, -0.0627881646, -1}, {17, -0.0540090981, -1}, {18, -0.061065293, -1}, {19, 0.45342864, 0.5}, {20, 0.3756312, 1.33109272}, {21, 0.397177623, 0.5}, {22, 0.388576894, 0.5}, {23, 0.489812243, 1.02079928}}},   // D=45 BPSK dropout4
        {"CCCCCCCCCCCCCCCCCRCCCCCCCCCCCCCCCC", {{17, 0.168923674, 2.95991659}}}   // D=45 BPSK scaled0.5
    },
    {
        {"CCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCC", {}},   // D=45 16QAM clean
        {"CCCCCCCCCCCCCCCCCICCCCCCCCCCCCCCCC", {{17, 1, 34.6997223}}},   // D=45 16QAM noise+20dB
        {"CCCCCCCCCCCCCRCEEEERCCRCCCCCCCCCCC", {{11, 0.421243407, 0.5}, {12, 0.421243407, 0.5}, {13, 0.365700745, 1.36723804}, {14, 0.365700745, 0.5}, {15, -0.0800167389, -1}, {16, -0.161724514, -1}, {17, -0.162580997, -1}, {18, 0.0448085508, -1}, {19, 0.360947131, 1.38524425}, {20, 0.376822462, 0.5}, {21, 0.413777925, 0.5}, {22, 0.370884279, 1.34812927}}},   // D=45 16QAM dropout4
        {"CCCCCCCCCCCCCCCCCRCCCCCCCCCCCCCCCC", {{17, 0.23406006, 2.13620377}}}   // D=45 16QAM scaled0.5
    },
    {
        {"CCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCC", {}},   // D=197 BPSK clean
        {"CCCCCCCCCCCCCCCCCICCCCCCCCCCCCCCCC", {{17, 1, 49.2242966}}},   // D=197 BPSK noise+20dB
        {"CCCCCCCCCCCCCCCEEEECCCCCCCCCCCCCCC", {{13, 0.445061698, 0.5}, {14, 0.443818249, 0.5}, {15, -0.00899833371, -1}, {16, 0.0282913834, -1}, {17, -0.00197954954, -1}, {18, -0.0214195796, -1}, {19, 0.446619207, 0.5}, {20, 0.468249557, 0.5}}},   // D=197 BPSK dropout4
        {"CCCCCCCCCCCCCCCCCRCCCCCCCCCCCCCCCC", {{17, 0.313184434, 1.59650338}}}   // D=197 BPSK scaled0.5
    },
    {
        {"CCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCCC", {}},   // D=197 16QAM clean
        {"CCCCCCCCCCCCCCCCCICCCCCCCCCCCCCCCC", {{17, 1, 49.7760696}}},   // D=197 16QAM noise+20dB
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
                double Q = 0;   // twice the quadrature power: the noise on BPSK
                for (const auto& v : y) Q += 2.0 * static_cast<double>(v.imag()) * v.imag();
                Q /= static_cast<double>(c.D);
                const double S = c.qam ? P - kNv : P - Q;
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
                    // an impulse is kept and its variance is the noise in it
                    check(o.r.state == AirDetState::Impulse, (base + ": impulse flagged").c_str());
                    // (16-QAM: read from the points' spread, near the power less the signal's)
                    check(near(o.var, c.qam ? P - 1.0 : Q, c.qam ? 0.2 * P : 2e-4 * P), (base + ": impulse variance").c_str());
                } else if (zero) {
                    // zero amplitude: the window mean is the symbol's own S, below the floor
                    check(o.r.state == AirDetState::Erased, (base + ": dropout erased").c_str());
                    check(!std::isfinite(o.var), (base + ": erased variance not finite").c_str());
                    check(near(o.r.m_low, S, 1e-5), (base + ": m_low is own S").c_str());
                } else {
                    // a half-amplitude symbol: S = 0.25 on BPSK; weak evidence on 16-QAM with 45 cells
                    if (!c.qam || c.D == 197) {
                        check(o.r.state == AirDetState::Rescaled, (base + ": scaled symbol rescaled").c_str());
                        check(near(o.r.m_low, S, 1e-5), (base + ": m_low is own S").c_str());
                        const double a2 = std::min(1.0, S);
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
    // Half of the noise power in each part: S = Re^2 - Im^2. `impI` other than 0
    // is the quadrature amplitude of an impulse.
    const double h = 0.5 * static_cast<double>(kNv);
    const double a = std::sqrt(S + h), b = impI != 0.0 ? impI : std::sqrt(h);
    std::vector<ComplexSample> y(D);
    for (size_t k = 0; k < D; ++k)
        y[k] = ComplexSample(static_cast<float>((k & 1) ? -a : a), static_cast<float>(b));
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
    {   // an impulse keeps its values and its variance becomes the noise measured, twice the quadrature power
        AirDetector det(points(false), D);
        std::vector<ComplexSample> y = exactSymbol(D, 0.0, 3.0);
        pushAll(det, {y});
        const AirDetResult r = det.judge(0, 0);
        std::vector<float> nv(D, kNv);
        const std::vector<ComplexSample> y0 = y;
        AirDetector::apply(r, y.data(), nv.data(), D);
        check(r.state == AirDetState::Impulse && y == y0, "impulse keeps its values");
        check(near(nv[0], 18.0, 1e-4) && near(nv[D - 1], nv[0], 0), "impulse variance: twice the quadrature power");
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

// Signals that carry no damage, seen through a receiver that is a little wrong.
void testHonestReceiver() {
    std::printf("a receiver whose estimates are off\n");
    char what[160];
    // BPSK at the loss point of the lowest mode, the noise estimate 10 % off: no
    // symbol is low. (A level that is the power less that estimate moves by 0.27.)
    for (const size_t D : {size_t(45), size_t(197)})
        for (const double off : {0.9, 1.1}) {
            const double noise = 2.73;
            Src src(900u + static_cast<uint32_t>(D) + (off > 1.0 ? 1u : 0u));
            AirDetector det(points(false), D);
            const std::vector<float> nv(D, static_cast<float>(off * noise));
            const int N = 4000;
            for (int s = 0; s < N; ++s) det.push(makeSymbol(src, false, D, 1.0, noise).data(), nv.data());
            int low = 0;
            for (int s = 0; s + 20 < N; ++s) {
                const AirDetState st = det.judge(s, s + 20).state;
                if (st == AirDetState::Rescaled || st == AirDetState::Erased) ++low;
            }
            std::snprintf(what, sizeof(what), "D=%zu BPSK, noise estimate %.0f %%: %d of %d symbols low, at most 4", D, 100.0 * off, low, N - 20);
            check(low <= 4, what);
        }
    // 16-QAM with five cells in a notch whose gain estimate is three times too
    // small: the other cells keep a variance near their own, but for a few symbols
    // in which chance and the five cells together look like a stronger burst.
    {
        const size_t D = 45;
        Src src(77);
        AirDetector det(points(true), D);
        int bad = 0;
        for (int s = 0; s < 200; ++s) {
            std::vector<ComplexSample> y = makeSymbol(src, true, D, 1.0, 0.02);
            const std::vector<ComplexSample> weak = makeSymbol(src, true, D, 1.0, 2.0);
            std::vector<float> nv(D, 0.02f);
            for (size_t k = 20; k < 25; ++k) { y[k] = weak[k] * 3.f; nv[k] = 2.f; }
            const int64_t i = det.push(y.data(), nv.data());
            const AirDetResult r = det.judge(i, i);
            AirDetector::apply(r, y.data(), nv.data(), D);
            if (!(nv[0] < 0.1f)) ++bad;
        }
        std::snprintf(what, sizeof(what), "16-QAM with a notch: %d of 200 symbols lose their good cells, at most 10", bad);
        check(bad <= 10, what);
    }
    // 1024-QAM whose noise is a little over twice what the receiver holds: the
    // variance follows the noise, not the power of the points that were sent. The
    // few symbols flagged are those whose cells look most like noise alone, and
    // their noise is measured high.
    {
        const size_t D = 50;
        const ComplexBuf pts = SymbolMapper(Modulation::QAM1024).constellation();
        Src src(78);
        AirDetector det(pts, D);
        int bad = 0, flagged = 0;
        for (int s = 0; s < 500; ++s) {
            std::vector<ComplexSample> y(D);
            const double sd = std::sqrt(0.5 * 1.1e-3);
            for (auto& v : y) {
                double a, b;
                src.gauss2(a, b);
                v = pts[src.u32() % pts.size()] + ComplexSample(static_cast<float>(sd * a), static_cast<float>(sd * b));
            }
            std::vector<float> nv(D, 5e-4f);
            const int64_t i = det.push(y.data(), nv.data());
            const AirDetResult r = det.judge(i, i);
            if (r.state == AirDetState::Impulse) ++flagged;
            AirDetector::apply(r, y.data(), nv.data(), D);
            if (!(nv[0] < 2.5e-3f)) ++bad;
        }
        std::snprintf(what, sizeof(what), "1024-QAM, noise 2.2 times the estimate: %d of 500 symbols drowned (%d flagged), at most 5", bad, flagged);
        check(bad <= 5 && flagged > 0, what);
    }
}

// One symbol whose noise is `burst` times what the receiver holds, or whose gain
// has moved, on every order: is it flagged, and what noise does the demapper get.
struct BurstRow { Modulation mod; double nv; size_t D; bool notch; double db; double least; };

// Power gains of D carriers with 20 dB between peak and notch, mean 1.
std::vector<double> notchGains(size_t D) {
    const double g = 9.0 / 11.0;
    std::vector<double> h(D);
    double sum = 0.0;
    for (size_t k = 0; k < D; ++k) {
        h[k] = 1.0 + g * g + 2.0 * g * std::cos(2.0 * 3.14159265358979323846 * 1.3 * (static_cast<double>(k) + 0.5) / static_cast<double>(D) + 0.4);
        sum += h[k];
    }
    for (double& v : h) v *= static_cast<double>(D) / sum;
    return h;
}

void testBurstNoise() {
    std::printf("the noise of a burst\n");
    char what[200];
    // `least`: the share of the symbols that must be flagged. The noise given is
    // the true one within 25 % in the middle and within a factor of two in nine
    // of ten. The middle rows are bursts too strong for the decisions to be right
    // and too weak to show in the power of 45 cells.
    const BurstRow rows[] = {
        {Modulation::BPSK,    2.73,    45,  false, 6.0,  0.95},
        {Modulation::BPSK,    2.73,    45,  true,  6.0,  0.95},
        {Modulation::QAM16,   0.15,    45,  false, 12.0, 0.95},
        {Modulation::QAM16,   0.15,    197, true,  6.0,  0.60},
        {Modulation::QAM16,   0.15,    45,  true,  10.0, 0.90},
        {Modulation::QAM64,   0.032,   197, false, 12.0, 0.90},
        {Modulation::QAM64,   0.032,   65,  false, 15.0, 0.80},
        {Modulation::QAM64,   0.032,   65,  true,  12.0, 0.80},
        {Modulation::QAM256,  0.0042,  65,  false, 20.0, 0.90},
        {Modulation::QAM256,  0.0042,  197, true,  20.0, 0.95},
        {Modulation::QAM1024, 0.00116, 65,  false, 20.0, 0.80},
        {Modulation::QAM1024, 0.00116, 197, false, 25.0, 0.95},
        {Modulation::QAM1024, 0.00116, 65,  false, 30.0, 0.90},
    };
    for (const BurstRow& c : rows) {
        const ComplexBuf pts = SymbolMapper(c.mod).constellation();
        const std::vector<double> h = c.notch ? notchGains(c.D) : std::vector<double>(c.D, 1.0);
        const double burst = std::pow(10.0, c.db / 10.0);
        Src src(500u + static_cast<uint32_t>(c.D + 10.0 * c.db) + (c.notch ? 1u : 0u));
        AirDetector det(pts, c.D);
        std::vector<double> ratio;
        const int N = 200;
        for (int s = 0; s < N; ++s) {
            std::vector<ComplexSample> y(c.D);
            std::vector<float> nv(c.D);
            for (size_t k = 0; k < c.D; ++k) {
                double a, b;
                src.gauss2(a, b);
                const double sd = std::sqrt(0.5 * burst * c.nv / h[k]);
                y[k] = pts[src.u32() % pts.size()] + ComplexSample(static_cast<float>(sd * a), static_cast<float>(sd * b));
                nv[k] = static_cast<float>(c.nv / h[k]);
            }
            const int64_t i = det.push(y.data(), nv.data());
            const AirDetResult r = det.judge(i, i);
            if (r.state == AirDetState::Impulse) ratio.push_back(static_cast<double>(r.var_scale) / burst);
        }
        std::sort(ratio.begin(), ratio.end());
        const auto at = [&](double f) { return ratio.empty() ? 0.0 : ratio[static_cast<size_t>(f * static_cast<double>(ratio.size() - 1))]; };
        const double share = static_cast<double>(ratio.size()) / N;
        std::snprintf(what, sizeof(what), "%zu points, %zu cells%s, burst of %.0f dB: %.2f flagged, noise given over true %.2f / %.2f / %.2f",
                      pts.size(), c.D, c.notch ? ", notch" : "", c.db, share, at(0.05), at(0.5), at(0.95));
        if (g_dump) std::printf("  %s\n", what);
        check(share >= c.least && at(0.5) > 0.8 && at(0.5) < 1.25 && at(0.05) > 0.5 && at(0.95) < 2.0, what);
    }
    // A gain that has moved by 2 dB is no burst: 16-QAM fits its own level. That
    // level wanders with the points sent, so a few symbols are still flagged.
    {
        const size_t D = 65;
        Src src(79);
        AirDetector det(points(true), D);
        const std::vector<float> nv(D, 0.02f);
        int flagged = 0;
        for (int s = 0; s < 300; ++s) {
            const int64_t i = det.push(makeSymbol(src, true, D, s % 2 ? 1.259 : 0.794, 0.02).data(), nv.data());
            if (det.judge(i, i).state != AirDetState::Clean) ++flagged;
        }
        std::snprintf(what, sizeof(what), "16-QAM, gain 2 dB up and down: %d of 300 symbols flagged, at most 20", flagged);
        if (g_dump) std::printf("  %s\n", what);
        check(flagged <= 20, what);
    }
    // 256-QAM whose gain has moved by 1 dB, with noise as held: the symbols that are
    // flagged keep most of their worth, because the noise is measured at their own level.
    {
        const size_t D = 65;
        const ComplexBuf pts = SymbolMapper(Modulation::QAM256).constellation();
        Src src(80);
        AirDetector det(pts, D);
        const std::vector<float> nv(D, 0.0021f);
        const double sd = std::sqrt(0.5 * 0.0021);
        int flagged = 0, high = 0;
        for (int s = 0; s < 1000; ++s) {
            std::vector<ComplexSample> y(D);
            for (auto& v : y) {
                double a, b;
                src.gauss2(a, b);
                v = pts[src.u32() % pts.size()] * 1.122f + ComplexSample(static_cast<float>(sd * a), static_cast<float>(sd * b));
            }
            const int64_t i = det.push(y.data(), nv.data());
            const AirDetResult r = det.judge(i, i);
            if (r.state != AirDetState::Impulse) continue;
            ++flagged;
            if (r.var_scale > 4.f) ++high;
        }
        std::snprintf(what, sizeof(what), "256-QAM, gain 1 dB up: %d of 1000 symbols flagged, %d with more than 4 times the noise", flagged, high);
        if (g_dump) std::printf("  %s\n", what);
        check(flagged > 0 && 4 * high <= 3 * flagged, what);
    }
    bool threw = false;
    try { AirDetector(ComplexBuf{{1.f, 0.f}, {-0.5f, 0.866f}, {-0.5f, -0.866f}}, 45); } catch (const std::invalid_argument&) { threw = true; }
    check(threw, "a constellation that is not a grid is refused");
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

// One cell of any size in a symbol of ordinary ones: the detector comes back,
// and what it says is a number. (A power past the range of a float once kept the
// search for the noise from ending.)
void testHugeCells() {
    std::printf("cells of any size\n");
    for (const bool qam : {false, true})
        for (const float size : {1e6f, 1e12f, 1e15f, 1e18f, 1e19f, 1e20f, 3e38f})
            for (const float var : {0.1f, 1e-12f, 1e-38f}) {
                AirDetector det(points(qam), 197);
                ComplexBuf y(197, points(qam)[0]);
                const std::vector<float> nv(y.size(), var);
                y[100] = ComplexSample(size, 0.f);
                y[101] = ComplexSample(0.f, -size);
                const AirDetResult r = det.judge(det.push(y.data(), nv.data()), 0);
                char what[120];
                std::snprintf(what, sizeof(what), "%s, a cell of %g, noise %g: factor %g", qam ? "16-QAM" : "BPSK",
                              static_cast<double>(size), static_cast<double>(var), static_cast<double>(r.var_scale));
                check(std::isfinite(r.var_scale) && r.var_scale >= 0.f, what);
            }
}

int main(int argc, char** argv) {
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--dump")) g_dump = true;
        if (!std::strcmp(argv[i], "--cells")) { printCells(); return 0; }
    }
    if (g_dump) {
        runVectors(Mutant::None);
        testFalseAlarms();
        testHonestReceiver();
        testBurstNoise();
        return 0;
    }

    std::printf("golden vector 18: detector decisions on fixed inputs\n");
    check(runVectors(Mutant::None) == 0, "vectors");
    check(runSemantics(Mutant::None) == 0, "semantics");
    testWindowOrder();
    testLookAhead();
    testRules();
    testFalseAlarms();
    testHonestReceiver();
    testBurstNoise();
    testHugeCells();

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
