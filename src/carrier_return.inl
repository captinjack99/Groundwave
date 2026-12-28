    // The way back to a lock that was lost, without a preamble.
    // Part of CarrierRx::Impl (carrier_rx.cpp).
    //
    // A signal that went away and comes back, behind a hill or under a bridge,
    // has kept its frames, its counter, and its carrier. While a lock is held
    // the receiver notes where the signal last showed itself. When the lock ends
    // because the signal did, attempts of the search (carrier_air_search.inl)
    // begin at the frame that place says comes next: at once, and again every
    // two seconds for ten. Such an attempt has one phase and needs neither the
    // prefix correlation nor the alignment. That is all it is spared: it reads
    // word and counter and confirms them as every other does, and what it reads
    // need not be what the lost lock had.
    //
    // It is a guess, so it is in nobody's way. It does not hold the gain until it
    // has read a word, it leaves no failed place behind, and it gives way to an
    // alignment of the search unless it has read the lost lock's word.
    //
    // After samples were lost the frames stand elsewhere by the length of the
    // hole. Told that length the place moves by it and all of this holds, and a
    // short hole does not end the lock at all. Not told, nothing here helps: the offset alone would spare the search none of
    // the time it takes, which goes into finding the symbols and the frame.

    static constexpr double kReturnSeconds = 10.0;       ///< from the end of the lock on
    static constexpr double kReturnEverySeconds = 2.0;   ///< from the begin of one attempt to that of the next

    /// Where a frame of the stream begins, in input samples (inputIndex()): they
    /// go on while the resampler starts again.
    struct StreamPlace {
        bool     known = false;
        double   at = 0.0;           ///< first sample of the prefix of the frame's first symbol
        uint32_t counter = 0;        ///< of that frame
        uint8_t  word = 0;
        double   offset_hz = 0.0;    ///< whole carrier offset there
        double   rate = 0.0;         ///< and how it moves, Hz a second
        double   stretch = 1.0;      ///< input samples to a sample of the sender
        bool     mid = false, zero = true;   ///< the preambles the lock expected
        std::vector<FrontEvent> steps;   ///< of the front end after it, their `from` counted as `at` is
    };
    StreamPlace last_place;          ///< of the lock held
    StreamPlace lost_place;          ///< of the lock lost last
    bool        at_return = false;   ///< the attempt that runs has begun at lost_place
    uint64_t    lost_at = 0;         ///< where the last lock ended, absolute
    uint64_t    return_until = 0;    ///< none begins past this sample, absolute
    uint64_t    return_next = 0;     ///< nor before this one

    /// buf's absolute index of an input index, and back.
    double placeInBuffer(double input) const {
        return input + static_cast<double>(sfo_active ? SFOResampler::kDelay : 0) + static_cast<double>(buf_abs0 + buf.size()) -
               static_cast<double>(st.samples_in - rawAvail());
    }
    double placeInInput(double at) const { return at - placeInBuffer(0.0); }

    /// The signal has shown itself in the frame that ends at buf[rd], and the
    /// count of this lock is borne out.
    void notePlaceOfSignal() {
        StreamPlace& p = last_place;
        const double here = static_cast<double>(buf_abs0 + rd);
        const double off = demod->windowOffsetSamples(), half = 0.5 * static_cast<double>(cp);
        p.known = true;
        const double ppm = sfo_active ? static_cast<double>(sfo.rateEstimatePpm()) : static_cast<double>(demod->clockRatePpm());
        p.stretch = 1.0 + (std::isfinite(ppm) ? 1e-6 * ppm : 0.0);
        // The window opens half a prefix early.
        p.at = placeInInput(here) + static_cast<double>(pending_advance) + half + (std::fabs(off) < half ? off : 0.0) +
               (preambleDue(air_f) ? static_cast<double>(pre_len) : 0.0);
        p.counter = air_f;
        p.mid = sent_mid;
        p.zero = sent_zero;
        p.word = air_word;
        p.offset_hz = wide_hz + offsetAt(here);
        p.rate = std::fabs(fo_rate) > kDriftRateDeadbandSigmas * std::sqrt(fo_p11) ? fo_rate : 0.0;
        p.steps.erase(std::remove_if(p.steps.begin(), p.steps.end(), [&](const FrontEvent& e) {
            return static_cast<double>(e.from) < placeInInput(here); }), p.steps.end());
        // The end of this lock leaves this place, or none.
        lost_place = StreamPlace();
    }

    /// The front end has stepped at the absolute sample `from`.
    void stepPlaces(uint64_t from, double delta_hz) {
        const auto at = static_cast<uint64_t>(std::max(0.0, placeInInput(static_cast<double>(from))));
        for (StreamPlace* p : {&last_place, &lost_place})
            if (p->known) p->steps.push_back({at, delta_hz, 0.0});
    }

    /// The lock ends. One that never had its count borne out leaves the place of
    /// the lock before it standing.
    void leavePlace(CarrierLockLoss why) {
        const bool stands = why == CarrierLockLoss::SignalGone || why == CarrierLockLoss::PreamblesMissed ||
                            (why == CarrierLockLoss::SamplesLost && hole_told);
        if (!stands) {
            lost_place.known = false;
        } else if (last_place.known) {
            lost_place = last_place;
            return_next = return_until = 0;   // counted from the first step of the search on
        }
        last_place = StreamPlace();
    }
    bool hole_told = false;          ///< the samples being lost are counted

    /// Whether the lock goes on over a hole of `n` samples. The pilots find a
    /// short one by themselves (slipCheck()) and lose a frame or two to it;
    /// tuning in again would cost the listener seconds.
    bool mendsHole(uint64_t n) {
        if (n == 0 || state != CarrierRxState::Locked || !tracking.pilots || !tracking.repair_slips || !slip_count_sure ||
            static_cast<double>(n) > kMendedHoleSeconds * sampleRate()) return false;
        last_place.at -= static_cast<double>(n);
        hole_at = buf_abs0 + buf.size() + (raw.size() - raw_rd);
        return true;
    }
    uint64_t hole_at = kNoStep;      ///< the first sample behind such a hole, absolute; the search beside the lock starts again there
    static constexpr double kMendedHoleSeconds = 0.125;   ///< half the reach of the search for a slip

    /// `n` samples are missing after the last one given; 0: nobody knows how many.
    void movePlaces(uint64_t n) {
        if (n == 0) lost_place.known = false;
        lost_place.at -= static_cast<double>(n);
        for (FrontEvent& e : lost_place.steps) e.from -= std::min(e.from, n);
    }

    /// Whether the attempt that runs is only a guess, which an alignment may end.
    bool guessing() const {
        if (!at_on || !at_return) return false;
        const CarrierAcquireInfo* w = attemptWord();
        return !w || airWordEncode(w->mode, w->version) != lost_place.word;
    }

    /// Open an attempt at the first frame of the lost lock's stream that begins
    /// at the search's position or later, when one is due and none runs.
    void beginReturn() {
        if (!lost_place.known || at_on || tracking.search_only || !tracking.return_to_place) return;
        // Before the end of the lock there was nothing at that place.
        const uint64_t now = std::max(searchFed(), lost_at);
        if (return_until == 0) return_until = now + static_cast<uint64_t>(kReturnSeconds * sampleRate());
        if (now > return_until) { lost_place.known = false; return; }
        if (now < return_next) return;
        double at = lost_place.at;
        uint32_t f = lost_place.counter;
        const double from = std::max(placeInInput(static_cast<double>(now)), 0.0);
        // By what the lock that was lost expected: an attempt made since then
        // has begun with nothing known of the station.
        while (at < from) {
            f = (f + 1) % static_cast<uint32_t>(kAirSuperframeFrames);
            const bool due = f == 0 ? lost_place.zero || lost_place.mid : lost_place.mid && f % cfg.air.preamble_every_frames == 0;
            at += static_cast<double>(frame_len + (due ? pre_len : 0)) * lost_place.stretch;
        }
        double offset_hz = lost_place.offset_hz + lost_place.rate * (at - lost_place.at) / sampleRate();
        for (const FrontEvent& e : lost_place.steps)
            if (static_cast<double>(e.from) < at) offset_hz -= e.delta_hz;
        if (std::fabs(offset_hz) > accept_sc * spacingHz()) { lost_place.known = false; return; }
        const uint64_t begin = static_cast<uint64_t>(std::llround(placeInBuffer(at)));
        at_phases.assign(1, patternPhase(f, lost_place.mid));
        openAttempt(begin, offset_hz, 0);
        at_return = true;
        at_still_from = kNoStep;   // the gain is free until a word is read
        return_next = begin + static_cast<uint64_t>(kReturnEverySeconds * sampleRate());
        ++st.air_attempts;
        ++st.air_returns;
    }
