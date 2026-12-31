#pragma once

// Where the FCC lets a US FM station put its subcarriers (47 CFR 73.319).

namespace gw {

/** The part of the composite baseband that 47 CFR 73.319(c) leaves to an FM
 *  station's subcarriers and their significant sidebands: 53 to 99 kHz while the
 *  station sends its program in stereo, 20 to 99 kHz while it sends it in mono or
 *  sends none. The rule states no shape inside or beside it; how much of the
 *  modulation the subcarriers may take is in 73.319(d) (20 % beside a stereo
 *  program, 30 % otherwise, and in each case 10 % above 75 kHz). */
struct ScaBand {
    double low_hz  = 0.0;
    double high_hz = 0.0;
    bool   mono    = false;   ///< open only while the program is in mono
};

/** The band a signal whose lowest edge is `low_edge_hz` has to lie in. */
constexpr ScaBand fccScaBand(double low_edge_hz) {
    return low_edge_hz >= 53000.0 ? ScaBand{53000.0, 99000.0, false} : ScaBand{20000.0, 99000.0, true};
}

} // namespace gw
