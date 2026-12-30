    // The search for a signal by its cyclic prefix and its pilots, without a
    // preamble (cfg.search_without_preamble).
    // Part of CarrierRx::Impl (carrier_rx.cpp).
    //
    // It runs while no lock is held, beside the search for preambles and beside
    // the attempt a preamble opens, on the same buffer. Those turn the buffer
    // back by the offset they work at; this search reads it as it was received,
    // so what they find or give up changes nothing here.
    //
    // Which of the two goes first is decided by where in the stream the samples
    // each one waits for end, so the way the input is cut into calls changes
    // nothing either: searchStep().
    //
    // An alignment it finds opens an attempt of its own (AirTuneIn), which reads
    // the word and the counter from the samples as received. One that confirms
    // makes the lock from the pilots (lockFromPilots), from the first whole
    // frame it has read on, so that nothing since the alignment is lost. An
    // attempt that fails has changed nothing and undoes nothing. It confirms by
    // the second reads of word and counter, or before them by a codeword that
    // decodes from the frames it has read: attemptTrial().
    //
    // Beside a lock it runs only while nothing decodes: searchBeside().
    //
    // It runs beside the attempt a preamble has opened, and the first of the two
    // to confirm makes the lock. If that is the one here and the preamble is of
    // the same signal and early enough, the lock is made at the preamble, whose
    // channel estimate is there already, with the word and the counter read here.

    std::unique_ptr<AirPrefixSearch> as_prefix;    ///< stage 1; none: the switch is off
    std::unique_ptr<AirAligner>      as_aligner;   ///< stage 2, for the full cadence of preambles
    std::unique_ptr<AirAligner>      as_bare;      ///< and for a stream without: a beacon is in one look of many
    AirSearchThresholds              as_thr, as_thr_bare;
    size_t     as_every = 0;     ///< the full cadence, in frames
    bool       as_on = false;    ///< stage 1 has a place in the stream; off: it starts at the read position
    uint64_t   as_base = 0;      ///< absolute index of stage 1's sample 0
    bool       as_gate = false;  ///< the gate has opened in the present cycle
    ComplexBuf as_win;           ///< a stretch of the buffer turned back to what was received
    bool       as_log = false;   ///< test seam: keep every alignment
    CarrierRx::SearchStatsForTest as_seen;
    int64_t    as_image = 0;     ///< nearly all pilots read alike at places this many samples apart; 0: at none in one symbol

    /// Whole subcarriers the aligner searches on each side: one past what a lock
    /// may start at. Its cost grows with the range, so beyond this many only a
    /// preamble finds the signal.
    static constexpr double kSearchMaxOffset = 40.0;

    /// Samples the search may need before the read position: one cycle, the last
    /// symbol of it at every timing, and an attempt that begins at its end.
    size_t searchHistory() const {
        if (!cfg.search_without_preamble) return 0;
        const size_t every = std::max<size_t>(cfg.air.preamble_every_frames, 1), frames_most = kAirAcquireEndFrames + 2;
        const size_t attempt = frames_most * frame_len + (1 + frames_most / every) * pre_len;
        return (static_cast<size_t>(kAirSearchCycleSymbols) + 1) * sym + std::min(attempt, hold_limit) + attemptMargin();
    }

    /// The searches of both stages, for the cadence of preambles in force.
    void buildSearch() {
        as_on = as_beside = false;
        at_on = at_own = at_beside = false;
        beside_left = 0;
        if (!cfg.search_without_preamble || (as_prefix)) return;
        as_every = cfg.air.preamble_every_frames;
        // Pilots on every q-th carrier turn by whole circles over N / q samples.
        // A few at the band's edges stand closer.
        std::map<int, size_t> gaps;
        const std::vector<int>& bins = cfg.air.pilots->stream_bin;
        for (size_t k = 1; k < bins.size(); ++k) ++gaps[bins[k] - bins[k - 1]];
        const auto most_seen = std::max_element(gaps.begin(), gaps.end(), [](const auto& a, const auto& c) { return a.second < c.second; });
        as_image = most_seen != gaps.end() && most_seen->first > 1 ? static_cast<int64_t>(N) / most_seen->first : 0;
        AirPreamblePattern pre;
        pre.interval_frames = static_cast<uint32_t>(as_every);
        pre.long_symbols = static_cast<uint32_t>(K);
        pre.short_samples = static_cast<uint32_t>(static_cast<size_t>(kAirPreambleShortSymbols) * sym);
        const int most = static_cast<int>(std::min({std::ceil(accept_sc) + 1.0, kSearchMaxOffset,
                                                    static_cast<double>(N / 2) - 1.0}));
        as_thr = airSearchThresholds(*cfg.air.pilots, pre, {}, most);
        as_prefix = std::make_unique<AirPrefixSearch>(*cfg.air.pilots, as_thr.gate);
        as_aligner = std::make_unique<AirAligner>(cfg.air.pilots, pre, most);
        as_thr_bare = airSearchThresholds(*cfg.air.pilots, AirPreamblePattern(), {}, most);
        as_bare = std::make_unique<AirAligner>(cfg.air.pilots, AirPreamblePattern(), most);
        at_tune = std::make_unique<AirTuneIn>(cfg.ofdm, cfg.air.pilots, pre);
        // The decoder is made here, while nothing waits for a decode. A mode this
        // carrier's plan cannot carry was not sent on it.
        at_tune->setModeCheck([this](uint8_t mode) {
            return carrierModeProblem(cfg, mode).empty() && (at_trial.begun || attemptStream(mode).ok());
        });
        as_win.reserve(static_cast<size_t>(kAirAlignMaxSymbols) * sym);
    }

    /// Stage 1 starts at the absolute sample `at` and knows nothing before it.
    void startSearch(uint64_t at) {
        as_prefix->reset();
        as_base = at;
        as_gate = false;
        as_on = true;
        at_retime = false;
        ++as_seen.starts;
    }

    /// Absolute index of the next sample stage 1 takes.
    uint64_t searchFed() const { return as_base + as_prefix->samplesTaken(); }

    /// The oldest sample a later look may read.
    uint64_t searchFloor() const { return as_base + as_prefix->cycleStart(); }

    /// Samples before the read position that the search and its attempt still need.
    size_t searchKept() const {
        const uint64_t here = buf_abs0 + rd;
        uint64_t from = here;
        if (as_on) from = searchFloor();
        if (at_on) from = std::min(from, at_from - std::min<uint64_t>(at_from, attemptMargin()));
        if (as_prefix && !as_beside && state == CarrierRxState::Locked && slip_dead_from != 0)
            from = std::min(from, slip_dead_from);   // where the search beside the lock would begin
        if (as_prefix && !as_beside && state == CarrierRxState::Locked && pilotsAlone(air_f)) from = std::min(from, alive_at);
        // Where a look at the lock's own place would begin if the next frames
        // read as another word too.
        if (as_prefix && state == CarrierRxState::Locked && other_run > 0 && !as_marks.empty()) {
            const uint64_t most = kOwnLookBack * frame_len + attemptMargin();
            from = std::min(from, std::max(other_at - std::min<uint64_t>(other_at, attemptMargin()), here - std::min<uint64_t>(here, most)));
        }
        from = std::max(from, buf_abs0);
        return here > from ? static_cast<size_t>(here - from) : 0;
    }

    /// The lock ends because its signal fell silent: where the search begins.
    /// What is there now may have begun with that silence. The rounds that ended
    /// beside the lock found nothing and are not done again.
    /// A lock whose signal never showed itself would be made again from the same
    /// samples, and end again: after that one the search goes on where the lock
    /// was read to (kNoStep). For the same reason each step back begins a frame
    /// or more behind the one before it.
    uint64_t stepBack() {
        const uint64_t from = as_beside && as_on ? searchFloor() : alive_at;
        if (alive_at <= lock_from || from < back_least) return kNoStep;
        back_least = from + frame_len;
        return from;
    }
    uint64_t back_least = 0;        ///< no step back begins before this sample, absolute

    /// End of the samples the search takes next, absolute: those up to its next
    /// look, and no more than a symbol of them, so that its work is spread over
    /// the stream. A step of the front end inside a cycle would smear the sums
    /// of every look after it: stage 1 starts again at the step.
    uint64_t searchEnd() {
        if (!as_on) startSearch(buf_abs0 + rd);
        for (;;) {
            const uint64_t look = as_base + as_prefix->nextLookAt();
            uint64_t step = look;
            for (const FrontEvent& e : fe_held)
                if (e.from > as_base) step = std::min(step, e.from);
            if (step == look) return std::min(look, searchFed() + sym);
            startSearch(step);
        }
    }

    static constexpr uint64_t kNoStep = std::numeric_limits<uint64_t>::max();

    /// buf[from, from + n), `from` absolute, as it was received, but for the
    /// steps of the front end from the sample `since` on, which are taken back.
    /// Good until the buffer changes or the next call.
    const ComplexSample* asReceived(uint64_t from, size_t n, uint64_t since = kNoStep) {
        const size_t at = static_cast<size_t>(from - buf_abs0);
        // An attempt or a lock has turned what stands from turned_from on.
        const size_t same = !wide_on ? n : from < turned_from ? static_cast<size_t>(std::min<uint64_t>(n, turned_from - from)) : 0;
        const bool step = since != kNoStep && std::any_of(fe_held.begin(), fe_held.end(), [&](const FrontEvent& e) {
            return e.from >= since && e.from < from + n;
        });
        if (same == n && !step) return buf.data() + at;
        as_win.assign(buf.begin() + static_cast<ptrdiff_t>(at), buf.begin() + static_cast<ptrdiff_t>(at + n));
        if (same < n) rampSamples(as_win.data() + same, n - same, from + same, true);
        if (step) undoSteps(as_win.data(), n, from, since);
        return as_win.data();
    }

    /// Stage 1 takes the samples up to `end`, and stage 2 reads the look that
    /// ends there, if one does. False while they are not all there.
    bool searchTo(uint64_t end) {
        const uint64_t here = buf_abs0 + rd;
        if (end > here && !fill(static_cast<size_t>(end - here))) return false;
        if (!as_on) return true;   // its samples had to make room
        const uint64_t from = searchFed();
        AirPrefixLook look;
        bool ready = false;
        as_prefix->push(asReceived(from, static_cast<size_t>(end - from)), static_cast<size_t>(end - from), ready, look);
        if (ready) searchLook(look);
        return true;
    }

    void searchLook(const AirPrefixLook& look) {
        ++as_seen.looks;
        const bool elsewhere = retimeAttempt(look);
        if (look.gate && !as_gate) ++as_seen.gates;
        as_gate = look.gate;
        if (look.look + 1 == kAirSearchLookCount) {
            ++as_seen.cycles;
            as_gate = false;
        }
        if (!look.gate || (!alignmentWanted(look) && !elsewhere && !as_log && !tracking.search_only)) return;
        // Of a longer look the newest symbols are read: the station may have come on in it.
        AirPrefixLook newest = look;
        newest.symbols = std::min(look.symbols, kAirAlignMaxSymbols);
        newest.window_start += static_cast<uint64_t>(look.symbols - newest.symbols) * sym;
        const uint64_t from = as_base + newest.window_start;
        const size_t n = static_cast<size_t>(newest.symbols) * sym;
        const ComplexSample* const x = asReceived(from, n);
        const AirAlignment a = airEitherPattern(
            as_aligner->align(x, n, look.fraction, look.symbols, as_thr.align[look.look], as_thr.own[look.look], as_prefix->taps()),
            as_bare->align(x, n, look.fraction, look.symbols, as_thr_bare.align[look.look], as_thr_bare.own[look.look], as_prefix->taps()),
            newest.symbols, *as_aligner, static_cast<uint32_t>(S), static_cast<uint32_t>(as_every));
        ++as_seen.reads;
        if (!a.aligned) return;
        ++as_seen.alignments;
        if (as_log) as_found.push_back({from, newest.symbols, a.offset, look.fraction, a.phase < as_aligner->period() ? a.phase : a.phase - as_aligner->period(), static_cast<uint32_t>(a.phase_count)});
        if (elsewhere && sameSignal(from, (a.offset + look.fraction) * spacingHz(), a)) {
            at_work += kAlignWork;
            moveAttempt(shiftTo(look), look.symbols);
        } else {
            startAttempt(newest, a);
        }
    }
    std::vector<CarrierRx::SearchFoundForTest> as_found;

    /// The sample after the last one that the next step of what preambles open
    /// reads, absolute; 0 when that step waits for none.
    uint64_t preambleStepEnd() const {
        if (state == CarrierRxState::Searching) return buf_abs0 + rd + acq_window;
        const int64_t end = tunePreambleNext()
                                ? tune_reader->symbolStart(tune_reader->nextFrame(), 0) + static_cast<int64_t>(sym + cp)
                                : tune_reader->nextStart() + static_cast<int64_t>(sym);
        if (end > static_cast<int64_t>(hold_limit)) return 0;   // the attempt ends there
        return static_cast<uint64_t>(static_cast<int64_t>(tune_base) + end);
    }

    /// One step without a lock: of the search here, of its attempt, or of what
    /// preambles open, whichever needs the fewest samples. On a tie the preamble
    /// goes first and the attempt last: a look may give it its timing again.
    /// `looked` counts the preamble's samples alone. False while the samples of
    /// that step are not there; the others need more.
    bool searchStep(size_t& looked) {
        if (as_prefix) {
            const uint64_t look = searchEnd();
            beginReturn();
            const uint64_t own = attemptEnd();
            if (std::min(look, own) < preambleStepEnd()) return look <= own ? searchTo(look) : attemptStep(own);
        }
        return preambleStep(looked);
    }

    // ---- the attempt an alignment opens ----
    std::unique_ptr<AirTuneIn> at_tune;   ///< its samples are counted as buf_abs0 is
    bool       at_on = false;       ///< an attempt runs
    bool       at_ready = false;    ///< it has confirmed, and waits for the frames a lock is begun from
    bool       at_retime = false;   ///< a later look of the same cycle may still give the timing
    uint64_t   at_from = 0;         ///< its first symbol as the look placed it, absolute
    double     at_offset_hz = 0.0;  ///< carrier offset there
    std::vector<uint32_t> at_phases;
    PilotPlace at_place;            ///< once confirmed: its first whole frame
    size_t     at_held = 0;         ///< whole frames read from there on
    struct SignalFrom { size_t phase = SIZE_MAX; size_t frames = 0; uint32_t counter = 0; uint64_t frame = 0; };
    SignalFrom at_signal;           ///< attemptSignalFrame() of the frames read
    size_t     at_frames = 0;       ///< and those the start of the lock reads
    CarrierAcquireInfo at_info;     ///< and what it has read
    unsigned   at_word_fails = 0;   ///< attempts in a row that had a word and failed
    uint64_t   at_pause = 0;        ///< none begins before this sample, absolute, but at a signal that has risen
    uint64_t   at_word_last = 0;    ///< when the last of them failed
    double     at_strength = 0.0;   ///< signalOf() the look that opened the attempt
    double     at_word_strength = 0.0;   ///< the strongest of those that had a word and failed
    uint64_t   at_still_from = 0;   ///< a gain ahead stands still for the attempt from this sample on, absolute
    uint64_t   at_free_until = 0;   ///< and for none without a word before this one

    /// Samples kept before an attempt's first symbol: a later look may put the
    /// timing half a symbol earlier, and a lock wants some history.
    size_t attemptMargin() const { return sym + 2 * hist_keep; }

    /// Places where an attempt read no word. A signal of another plan aligns
    /// again in every cycle, at the same offset and the same place of the
    /// pattern. A place is left alone longer each time it fails: a fade can take
    /// the word of a good signal once, and that one is not to wait long.
    struct FailedPlace {
        double   offset_hz = 0.0;
        uint64_t at = 0;             ///< when it failed last
        unsigned times = 0;
        double   strength = 0.0;     ///< signalOf() the strongest look that led there
        std::vector<int64_t> origin; ///< where a frame began, for each phase
    };
    std::vector<FailedPlace> at_failed;
    static constexpr size_t kFailedPlacesMost = 16;
    static constexpr double kFailedPlaceSeconds[4] = {4.0, 8.0, 16.0, 30.0};
    /// Past its time a place is still known this long, so that one more failure counts on.
    static constexpr double kFailedPlaceKnownSeconds = 60.0;

    /// Signal over noise that a look's prefixes show. A station too weak to read
    /// is not tried again all the time; one that has since come up this much is
    /// tried at once, whatever failed before.
    static double signalOf(const AirPrefixLook& look) {
        const double r = std::sqrt(std::clamp(look.r2, 0.0, 1.0));
        return r / std::max(1.0 - r, 0.01);
    }
    static constexpr double kRisenSignal = 2.0;

    uint64_t failedHold(const FailedPlace& p) const {
        return static_cast<uint64_t>(kFailedPlaceSeconds[std::min<size_t>(std::max(p.times, 1u), 4) - 1] * sampleRate());
    }

    /// Where a frame begins by the phase of a window at `from`. The one thing
    /// phases of both kinds say alike, and the one a later look says again: which
    /// frame of the preambles' cycle a stretch without preambles is in, and
    /// which of the two kinds an alignment puts first, is noise.
    int64_t originOf(uint64_t from, uint32_t phase) const {
        const uint32_t T = at_tune->period(), slots = patternSlots(), rows = static_cast<uint32_t>(S);
        const int64_t into = phase >= T ? phase - T
                             : phase >= slots ? (phase - slots) % rows
                                              : static_cast<int64_t>(phase) - slots;   // inside a preamble
        return static_cast<int64_t>(from) - into * static_cast<int64_t>(sym);
    }

    /// The failed place an alignment is at, whether its time is over or not.
    FailedPlace* failedPlace(double offset_hz, uint64_t from, const uint32_t* phases, size_t count, uint64_t now) {
        const int64_t cycle = static_cast<int64_t>(S) * static_cast<int64_t>(sym);
        for (FailedPlace& p : at_failed) {
            if (std::fabs(p.offset_hz - offset_hz) >= 0.5 * spacingHz()) continue;
            // Half a symbol, and what a clock 250 ppm off has moved since.
            const double most = 0.5 * static_cast<double>(sym) + 250e-6 * static_cast<double>(now - p.at);
            for (size_t i = 0; i < count; ++i)
                for (const int64_t was : p.origin) {
                    const int64_t d = (((originOf(from, phases[i]) - was) % cycle) + cycle) % cycle;
                    if (static_cast<double>(std::min(d, cycle - d)) <= most) return &p;
                }
        }
        return nullptr;
    }

    void rememberFailed(double offset_hz, uint64_t from, const uint32_t* phases, size_t count, uint64_t now, double strength) {
        const double known = kFailedPlaceKnownSeconds * sampleRate();
        at_failed.erase(std::remove_if(at_failed.begin(), at_failed.end(), [&](const FailedPlace& p) {
            return static_cast<double>(now - p.at) > static_cast<double>(failedHold(p)) + known;
        }), at_failed.end());
        FailedPlace* p = failedPlace(offset_hz, from, phases, count, now);
        if (!p) {
            if (at_failed.size() >= kFailedPlacesMost) at_failed.erase(at_failed.begin());
            p = &at_failed.emplace_back();
        }
        p->offset_hz = offset_hz;
        p->at = now;
        p->strength = std::max(p->strength, strength);
        ++p->times;
        p->origin.clear();
        for (size_t i = 0; i < count; ++i) p->origin.push_back(originOf(from, phases[i]));
    }

    /// What was learned from failures holds no more: after a gap, a step of the
    /// front end, or a lock.
    void forgetFailed() {
        at_failed.clear();
        at_word_fails = 0;
        at_word_strength = 0.0;
        at_pause = 0;
        at_free_until = 0;
    }

    /// The longest a gain stands still for an attempt without a word: the frames
    /// it has for the word, the one it began in, and the preambles among them.
    uint64_t stillMost() const {
        const size_t frames_most = kAirWordDeadlineFrames + 1;
        const size_t preambles = as_every > 0 ? 1 + frames_most / as_every : 0;
        return frames_most * frame_len + preambles * pre_len;
    }

    /// The attempt ends at the sample `now`. One that had no word leaves the
    /// gain free for as long as it held it: signals of other plans, one attempt
    /// after another, would keep it where it is.
    void freeGain(uint64_t now) {
        if (at_beside || at_return || at_tune->sawWord()) return;
        const uint64_t end = std::min(now, at_still_from + stillMost());
        if (end > at_still_from) at_free_until = end + (end - at_still_from);
    }

    /// A gain ahead of the receiver is to stand still: what comes in now is
    /// decoded later, or the pilots of several symbols are being compared.
    bool gainHeld() const {
        if (state != CarrierRxState::Searching) return true;
        if (!at_on) return false;
        const uint64_t now = buf_abs0 + buf.size();
        return at_tune->sawWord() || (now >= at_still_from && now - at_still_from < stillMost());
    }

    /// Whether an alignment could open an attempt now. Reading a look costs more
    /// than all the rest of the search, and most of them come while one runs.
    bool alignmentWanted(const AirPrefixLook& look) const {
        if (tracking.search_only || tracking.return_only) return false;
        if (searchFed() < at_pause && signalOf(look) < kRisenSignal * at_word_strength) return false;
        // A look at the lock's own place that has no word gives way to a place
        // where the pilots are.
        return !at_on || guessing() || (at_own && !at_ready && !at_tune->sawWord());
    }

    /// Open an attempt at an alignment, unless one runs or this place has led
    /// nowhere before.
    void startAttempt(const AirPrefixLook& look, const AirAlignment& a) {
        if (!alignmentWanted(look)) return;
        const uint64_t from = as_base + look.window_start, now = searchFed();
        const double offset_hz = (a.offset + look.fraction) * spacingHz();
        if (state == CarrierRxState::Locked && atLock(from, offset_hz, a)) return;
        const FailedPlace* failed = failedPlace(offset_hz, from, a.phases.data(), a.phase_count, now);
        if (failed && now - failed->at < failedHold(*failed) && signalOf(look) < kRisenSignal * failed->strength) {
            ++st.air_refused_places;
            return;
        }
        if (std::fabs(offset_hz) > accept_sc * spacingHz()) {
            // Not a carrier to lock on. Every look would say so again.
            ++st.offset_refused;
            st.refused_hz_last = offset_hz;
            rememberFailed(offset_hz, from, a.phases.data(), a.phase_count, now, signalOf(look));
            return;
        }
        dropAttempt();   // at the place of a lost lock, or a look at the lock's own
        at_phases.assign(a.phases.begin(), a.phases.begin() + static_cast<ptrdiff_t>(a.phase_count));
        openAttempt(from, offset_hz, look.symbols);
        at_strength = signalOf(look);
        at_work += kAlignWork;
        ++st.air_attempts;
        at_still_from = std::max(now, at_free_until);
        at_look_end = from + static_cast<uint64_t>(look.symbols) * sym;
    }

    /// An attempt that read no word began where its look did. A long look aligns
    /// on a signal that came on, or came back, in the middle of it, and by then
    /// the attempt has read noise for all the time a word is given. So it is made
    /// again from where it ended, as long as that is inside the look: its samples
    /// are held, and the time of a failed place is not lost on a good one. It
    /// counts as the one attempt of that alignment.
    bool attemptLater() {
        const uint32_t symbols = kAirWordDeadlineFrames * static_cast<uint32_t>(S);
        const uint64_t from = at_from + static_cast<uint64_t>(symbols) * sym;
        if (from >= at_look_end) return false;
        double offset_hz = at_offset_hz;
        for (const FrontEvent& e : fe_held)
            if (e.from > at_from && e.from <= from) offset_hz -= e.delta_hz;
        for (uint32_t& p : at_phases) p = at_tune->advanced(p, symbols);
        const uint64_t left = (at_look_end - from) / sym;
        openAttempt(from, offset_hz, static_cast<uint32_t>(left));
        at_retime = false;   // its look was over 64 symbols and more
        return true;
    }
    uint64_t at_look_end = 0;   ///< of the look that opened the attempt, absolute

    /// An attempt at at_phases, its first symbol at `from`. `symbols`: of the look it was found by.
    void openAttempt(uint64_t from, double offset_hz, uint32_t symbols) { openAttempt(from, offset_hz, symbols, as_prefix->taps()); }
    void openAttempt(uint64_t from, double offset_hz, uint32_t symbols, const ComplexBuf& taps) {
        at_on = true;
        at_ready = false;
        at_return = at_own = false;
        at_beside = state == CarrierRxState::Locked;
        at_signal = SignalFrom();
        at_trial.begun = at_trial.on = false;
        at_trial_due = 0;
        at_retime = symbols > 0 && symbols < kRetimeSymbols;
        at_from = from;
        at_shift = 0;
        at_offset_hz = offset_hz;
        at_tune->start(static_cast<int64_t>(from), offset_hz, symbols, at_phases.data(), at_phases.size(), taps);
    }
    static constexpr uint32_t kRetimeSymbols = 64;   ///< the last look an attempt takes its timing from

    static constexpr uint32_t kOwnRetimeSymbols = 16;   ///< the first look that may move a look at the lock's own place
    int64_t at_shift = 0;   ///< what the looks have moved the attempt by, samples

    /// How much later than the attempt's symbols those of a look begin, samples,
    /// to the nearest symbol.
    int64_t shiftTo(const AirPrefixLook& look) const {
        const int64_t Ls = static_cast<int64_t>(sym);
        int64_t d = (static_cast<int64_t>(as_base + look.window_start) - static_cast<int64_t>(at_from)) % Ls;
        if (d < 0) d += Ls;
        return d >= Ls / 2 ? d - Ls : d;
    }

    /// A later look of the cycle has read the timing over more symbols. Farther
    /// off than the prefix it is not this signal's, as a rule. But the first look
    /// can take noise for the prefix, and where the pilots read the same as at
    /// the true place neither the word, the counter, nor their timing shows it:
    /// a lock made there decodes nothing. A lock may stand at such a place
    /// already, and a look at its own place has nothing but pilots to go by, so
    /// that one is moved as well. True when the look is at such a place: whether
    /// it is the same signal is the alignment's to say (sameSignal()).
    bool retimeAttempt(const AirPrefixLook& look) {
        const bool own = at_own && look.symbols >= kOwnRetimeSymbols;
        if (!at_on || at_ready || !(at_retime || own)) return false;
        at_retime = at_retime && look.symbols < kRetimeSymbols;
        if (look.symbols > kRetimeSymbols) return false;
        const int64_t d = shiftTo(look), most = static_cast<int64_t>(cp);
        // At the lock's own place its timing is better than a look's.
        if (std::abs(d) <= most) {
            if (!at_own || at_shift != 0) moveAttempt(d, look.symbols);
            return false;
        }
        if (std::abs(d - at_shift) <= most) {
            moveAttempt(d, look.symbols);
            return false;
        }
        if (as_image == 0) return false;
        const int64_t k = std::llround(static_cast<double>(d) / static_cast<double>(as_image));
        return k != 0 && std::abs(d - k * as_image) <= most;
    }

    void moveAttempt(int64_t d, uint32_t symbols) {
        if (std::abs(d - at_shift) > static_cast<int64_t>(cp)) {   // the frames decoded so far were cut elsewhere
            at_trial.begun = at_trial.on = false;
            at_trial_due = 0;
            at_signal = SignalFrom();
        }
        at_shift = d;
        at_tune->retime(d, 0.5 * symbols);
    }

    /// An alignment at `from` is on the attempt's carrier and has its frames
    /// where the attempt has them, to half a symbol.
    bool sameSignal(uint64_t from, double offset_hz, const AirAlignment& a) const {
        if (!at_on || std::fabs(at_offset_hz - offset_hz) >= 0.5 * spacingHz()) return false;
        const int64_t cycle = static_cast<int64_t>(S) * static_cast<int64_t>(sym);
        for (size_t i = 0; i < a.phase_count; ++i)
            for (const uint32_t p : at_phases) {
                const int64_t d = (((originOf(from, a.phases[i]) - originOf(at_from, p)) % cycle) + cycle) % cycle;
                if (2 * std::min(d, cycle - d) <= static_cast<int64_t>(sym)) return true;
            }
        return false;
    }

    /// The sample after the last one the attempt's next step reads, absolute.
    uint64_t attemptEnd() const {
        if (!at_on) return kNoStep;
        if (at_ready) {
            const size_t span = framesSpan(at_place, at_frames);
            // A lock that moves makes them again at another ratio: a few more
            // are to be there.
            return at_place.first + span + cp + (at_beside && sfo_active ? span / 1000 + cp : 0);
        }
        return at_trial_due != 0 ? at_trial_due : static_cast<uint64_t>(at_tune->needEnd());
    }

    /// The attempt reads its next symbol, or makes the lock. False while the
    /// samples up to `end` are not there.
    bool attemptStep(uint64_t end) {
        at_waits = false;
        const uint64_t here = buf_abs0 + rd;
        if (end > here && !fill(static_cast<size_t>(end - here))) return false;
        if (!at_on) return true;   // its samples had to make room
        if (end - at_from > hold_limit + attemptMargin()) {
            attemptFailed(CarrierAcquireFail::SamplesLost, end);
            return true;
        }
        if (at_ready) {
            if (!workFits(kStartWork)) return true;
            if (at_beside) moveToAttempt(end);
            else lockFromAttempt(end);
            return true;
        }
        AirTuneIn::Status now = AirTuneIn::Status::Running;
        if (at_trial_due == 0) {
            // The filter against an interferer wants the samples before the first one read.
            const uint64_t first = static_cast<uint64_t>(at_tune->needFrom());
            const uint64_t from = first - std::min<uint64_t>(first - buf_abs0, at_tune->leadIn());
            const size_t n = static_cast<size_t>(end - from);
            // The offset was measured at its first symbol: steps after that are taken back.
            const unsigned counters = countersDecided();
            now = at_tune->step(asReceived(from, n, at_from + 1), static_cast<int64_t>(from), n);
            at_work += 1 + (countersDecided() > counters ? kTimingWork : 0);
        }
        at_trial_due = 0;
        if (now == AirTuneIn::Status::Running && attemptTrial(end)) now = at_tune->confirmByPayload(at_phase);
        if (at_trial_due != 0) return true;
        if (now == AirTuneIn::Status::Failed)
            attemptFailed(at_tune->ambiguous() ? CarrierAcquireFail::None : at_tune->failure(), end);
        else if (now == AirTuneIn::Status::Confirmed) {
            placeAttempt(end);
            // Where the lock stands already, but its pilots say nothing to it, or
            // a codeword was read while it decoded none of either layer, what it
            // holds of the channel is wrong: it starts afresh there.
            if (at_beside) { if (agreesWithLock() && (!at_info.by_payload || weak_ok_at > at_place.first) && slip_dead_from == 0) lockAgreed(end); }
            else lockAtPreamble();
        }
        return true;
    }

    // ---- what one call does of it ----
    // An attempt begins on samples held since its look began, up to 256 symbols,
    // and reads them, decodes their frames, and starts from their pilots as fast
    // as it is let. A caller that limits the frames of a call gets the work in
    // parts: process() stops at at_work_most and goes on in the next call, in the
    // same order of steps. The unit is one symbol read. A call that brings no
    // samples goes on with the share of the one before it if that has decoded a
    // frame: such calls follow each other at once.
    bool       at_same_share = false;   ///< the last call decoded a frame
    size_t     at_work = 0;         ///< done under the share in force
    size_t     at_work_most = std::numeric_limits<size_t>::max();
    bool       at_waits = false;    ///< the last step is not finished: a piece of it waits for the next call
    uint64_t   at_trial_due = 0;    ///< that piece is the trial of the symbol that ends here, which is read
    static constexpr size_t kAlignWork = 16;    ///< the look that has opened the attempt
    static constexpr size_t kTimingWork = 32;   ///< the first timing under a counter, over all symbols read
    static constexpr size_t kStartWork = 32;    ///< a start from the pilots
    static constexpr size_t kDecodeWork = 48;   ///< a held frame that does not decode
    static constexpr size_t kCallWork = 48;     ///< what a call may do whatever it brings

    /// The most a call that brings `n` samples does. An attempt that is behind
    /// catches up: it is twice what they may need, or more.
    size_t workOfCall(size_t n) const {
        return std::max(kCallWork, 2 * (S + kDecodeWork) * n / frame_len);
    }

    /// Whether this call still does a piece of `units`, which counts then. One
    /// that has done nothing yet does any piece.
    bool workFits(size_t units) {
        if (at_work > 0 && at_work + units > at_work_most) {
            at_work = at_work_most;
            at_waits = true;
            return false;
        }
        at_work += units;
        return true;
    }

    /// Counters the attempt has decided so far, those replaced among them.
    unsigned countersDecided() const {
        unsigned n = 0;
        for (size_t i = 0; i < at_tune->phases(); ++i)
            if (at_tune->info(i).counter_known) n += 1 + static_cast<unsigned>(at_tune->info(i).counter_replaced);
        return n;
    }

    // ---- the decode of its frames ----
    Trial      at_trial;
    size_t     at_phase = 0;        ///< the phase whose frames are decoded
    uint32_t   at_replaced = 0;     ///< counters replaced in that phase when it began
    size_t     at_tried = 0;        ///< frames its start from the pilots was read from
    PilotPlace at_begin;            ///< its first frame
    /// Its own decoder: a preamble's attempt may decode the same mode meanwhile.
    std::unique_ptr<AirLayeredDecoder> at_stream;
    uint8_t    at_stream_mode = 0;

    AirLayeredDecoder& attemptStream(uint8_t mode) {
        if (!at_stream || at_stream_mode != mode) at_stream = makeStream(mode);
        at_stream_mode = mode;
        factsFor(mode);
        return *at_stream;
    }

    /// Decode the next held frame of the first phase that has a word and a
    /// counter, one for each symbol read at most. True when it confirms them.
    /// One decode runs at a time, and that of a preamble's attempt goes first:
    /// this one rests meanwhile and catches up.
    bool attemptTrial(uint64_t end) {
        if (!trial_wanted || (state == CarrierRxState::Acquiring && trial.begun && trial.on)) return false;
        if (at_trial.begun && !at_tune->live(at_phase)) at_trial.begun = false;
        if (at_trial.begun && at_tune->info(at_phase).counter_replaced != at_replaced) {
            ++st.trial_restarts;
            at_trial.begun = false;
        }
        if (!at_trial.begun) {
            size_t i = 0;
            const auto known = [&] { return at_tune->live(i) && at_tune->info(i).word_known && at_tune->info(i).counter_known; };
            while (i < at_tune->phases() && !known()) ++i;
            if (i == at_tune->phases()) return false;
            at_phase = i;
            at_replaced = at_tune->info(i).counter_replaced;
            at_tried = 0;
            at_trial.begun = true;
            at_trial.on = false;
        }
        if (!at_trial.on) {
            beginAttemptTrial(end);
            return false;
        }
        const bool pre = at_trial.frame > 0 && dueAt(at_begin, at_trial.frame);
        const int64_t at = at_trial.at + static_cast<int64_t>(pre ? pre_len : 0);
        if (static_cast<int64_t>(at_trial.from.base) + at + static_cast<int64_t>(frame_len) > static_cast<int64_t>(end)) return false;
        if (!workFits(kDecodeWork)) {
            at_trial_due = end;
            return false;
        }
        if (pre) {   // what it says of the channel is left unread
            at_trial.demod->passTime(static_cast<double>(pre_len) / static_cast<double>(sym));
            at_trial.n += static_cast<double>(pre_len);
        }
        return trialFrame(at_trial, at);
    }

    /// Its start from the pilots of the frames read so far. One that finds
    /// nothing is made again when there are more, up to those of a lock.
    void beginAttemptTrial(uint64_t end) {
        size_t held = 0;
        const PilotPlace p = attemptPlace(at_phase, held);
        const size_t frames = std::min(held, pilotStartFrames());
        const uint64_t begin = p.first - cp / 2;
        if (frames <= at_tried || begin + cp + framesSpan(p, frames) > end) return;
        if (!workFits(kStartWork)) {
            at_trial_due = end;
            return;
        }
        at_tried = frames;
        at_begin = p;
        const CarrierAcquireInfo& info = at_tune->info(at_phase);
        const uint8_t mode = trialMode(info);
        resetTrial(at_trial, attemptStream(mode), mode, p.counter);
        if (!at_trial.stream->ok()) return;
        PilotPlace q = p;
        q.word = static_cast<uint8_t>(airWordEncode(mode, info.version));
        PilotStart start;
        if (!startFromPilots(*at_trial.demod, *at_trial.signs, q, at_trial.f0, frames, 0, start)) return;
        at_trial.from = {buf_abs0 + static_cast<uint64_t>(start.at), start.offset_hz, true, begin};
        at_trial.on = true;
    }

    /// The attempt here has confirmed. If one by a preamble of the same signal
    /// runs, and its first frame is early enough (preambleOfAttempt()), the lock
    /// is made there. Otherwise false: more frames would be lost than a
    /// preamble's channel estimate is worth, or it is of another signal.
    bool lockAtPreamble() {
        uint32_t counter = 0;
        if (state != CarrierRxState::Acquiring || !preambleOfAttempt(counter)) return false;
        const CarrierAcquireInfo info = attemptInfo(at_info);
        if (tune_info.counter_known && tune_info.counter != counter) ++as_seen.disagreed;
        const size_t held = static_cast<size_t>(tune_reader->framesRead());
        const uint8_t word = at_place.word;
        at_on = false;
        if (tune_gone > buf_abs0) dropFront(static_cast<size_t>(tune_gone - buf_abs0));
        tune_info = info;
        startStream(word, counter, held);
        ++st.acquisitions;
        ++st.air_locks;
        st.air_by_payload += info.by_payload;
        st.air_return_locks += at_return;
        ++as_seen.at_preamble;
        return true;
    }

    /// Whether the preamble that opened the running attempt stands on the grid
    /// of the frames read here, on the same carrier, and early enough.
    /// `counter`: of the frame behind it.
    bool preambleOfAttempt(uint32_t& counter) const {
        double offset_hz = at_offset_hz;   // here, at the preamble
        for (const FrontEvent& e : fe_held)
            if (e.from > at_from && e.from < tune_base) offset_hz -= e.delta_hz;
        if (std::fabs(offset_hz / spacingHz() - prov_offset_sc) >= 0.5) return false;
        // From the first whole frame to the one behind the preamble, whose
        // window opens half a prefix early.
        const double to = static_cast<double>(static_cast<int64_t>(tune_base + cp / 2) - static_cast<int64_t>(at_place.first));
        const double stretch = 1.0 + at_tune->result().rate / static_cast<double>(sym);
        const double near = static_cast<double>(cp);
        const bool full = at_place.kind == PilotPlace::Full;
        const uint32_t P = cfg.air.preamble_every_frames;
        const auto due = [&](uint32_t f) { return full && f % P == 0 ? static_cast<double>(pre_len) : 0.0; };
        uint32_t f = at_place.counter;
        double at = 0.0;
        if (to > near) {
            // One frame on at most, and none if a codeword has confirmed: it may
            // begin in that frame, and the start from the pilots has shown itself.
            if (at_info.by_payload) return false;
            f = (f + 1) % kAirSuperframeFrames;
            at = (static_cast<double>(frame_len) + due(f)) * stretch;
        }
        while (at - to > near) {
            at -= (static_cast<double>(frame_len) + due(f)) * stretch;
            f = (f + kAirSuperframeFrames - 1) % kAirSuperframeFrames;
        }
        counter = f;
        // Read as without preambles, the one found is the first among the frames.
        if (!full && at - to < -near) at += static_cast<double>(pre_len) * stretch;
        return std::fabs(at - to) <= near && f % P == 0;
    }

    /// The frame of phase `i`, as its reader counts them, the signal is there
    /// from. A look counts back over what came before a station came on or a
    /// fade let go, and a start from the pilots of a frame of noise is none, or
    /// worse, one that decodes nothing. An eighth of a frame that lacks does no harm.
    uint64_t attemptSignalFrame(size_t i, const CarrierAcquireInfo& info) {
        const AirPilotReader& q = at_tune->reader(i);
        if (at_signal.phase != i || at_signal.frames != q.framesRead() || at_signal.counter != info.counter) {
            const size_t from = q.signalFrom(static_cast<uint8_t>(airWordEncode(info.mode, info.version)), info.counter);
            const size_t before = static_cast<size_t>(q.nextFrame()) * S + q.nextSymbol() - q.symbolsRead();   // of frame 0, not read
            at_signal = {i, q.framesRead(), info.counter, from > 0 ? (from + before + S - 1 - S / 8) / S : 0};
        }
        return at_signal.frame;
    }

    /// The first whole frame of phase `i`, which has a word and a counter, that
    /// is held and has a signal, and what is known of it. `held`: whole frames
    /// read from there on.
    PilotPlace attemptPlace(size_t i, size_t& held) {
        const CarrierAcquireInfo& info = at_tune->info(i);
        const AirPilotReader& q = at_tune->reader(i);
        // The reader counts from the frame its first symbol is in. A phase
        // inside a preamble begins with the symbol after it.
        const uint32_t rows = static_cast<uint32_t>(S), phase = at_tune->phase(i);
        const uint32_t slots = at_tune->bare(i) ? at_tune->period() : patternSlots();
        const int64_t zero = static_cast<int64_t>(at_from) + static_cast<int64_t>(phase < slots && !at_tune->bare(i) ? slots - phase : 0) * static_cast<int64_t>(sym);
        uint64_t f = phase >= slots && (phase - slots) % rows != 0 ? 1 : 0;
        // No more may wait to be cut than the buffer's limit allows, with two
        // frames to spare for what comes in until then.
        uint64_t oldest = buf_abs0;
        const size_t held_now = buf.size() + rawAvail() + 3 * (pre_len + frame_len);
        if (held_now > cap) oldest += held_now - cap;
        while (zero + q.symbolStart(f, 0) - static_cast<int64_t>(cp / 2) < static_cast<int64_t>(oldest)) ++f;
        f = std::max(f, attemptSignalFrame(i, info));
        PilotPlace p;
        p.kind = at_tune->bare(i) ? PilotPlace::Bare : PilotPlace::Full;
        p.first = static_cast<uint64_t>(zero + q.symbolStart(f, 0));
        p.word = static_cast<uint8_t>(airWordEncode(info.mode, info.version));
        p.counter = static_cast<uint32_t>((info.counter + f) % kAirSuperframeFrames);
        p.offset_hz = at_offset_hz;
        for (const FrontEvent& e : fe_held)
            if (e.from > at_from && e.from < p.first - cp / 2) p.offset_hz -= e.delta_hz;
        held = q.nextFrame() > f ? static_cast<size_t>(q.nextFrame() - f) : 0;
        return p;
    }

    /// It has confirmed, having read up to `end`.
    void placeAttempt(uint64_t end) {
        const AirTuneInResult& r = at_tune->result();
        at_place = attemptPlace(r.index, at_held);
        at_info = r.info;
        // A codeword that has decoded shows that the frames read so far are
        // enough for a start.
        at_frames = pilotStartFrames();
        if (r.info.by_payload) {
            at_frames = std::min(at_frames, std::max<size_t>(at_held, 1));
            at_info.at_confirmed = end;
        }
        at_ready = true;
    }

    /// The lock is made at the attempt's first whole frame. The search for
    /// preambles may have read past it: the read position goes back.
    void lockFromAttempt(uint64_t end) {
        if (lockAtPreamble()) return;
        // An attempt by a preamble that is of another signal, or comes later, has lost.
        const bool beside = state == CarrierRxState::Acquiring;
        if (beside) {
            undoLock();
            ++as_seen.undone;
        }
        const size_t rd_was = rd, searched_was = searched;
        const uint64_t from = std::max(at_place.first - std::min<uint64_t>(at_place.first, cp / 2 + cp), buf_abs0);
        if (from < buf_abs0 + rd) {
            const size_t back = static_cast<size_t>(buf_abs0 + rd - from);
            rd -= back;
            searched -= std::min(searched, back);
        }
        const CarrierAcquireInfo info = attemptInfo(at_info);
        at_on = false;
        if (lockFromPilots(at_place, at_frames, at_held)) {
            tune_info = info;
            // What came before is of use to the search alone.
            tune_gone = std::min(tune_gone, buf_abs0 + rd - std::min(rd, 2 * hist_keep));
            ++st.air_locks;
            st.air_by_payload += info.by_payload;
            st.air_return_locks += at_return;
            return;
        }
        rd = rd_was;
        searched = searched_was;
        if (beside) {
            // The preamble's attempt gets its turn again: back to before it.
            const uint64_t here = buf_abs0 + rd;
            const size_t back = static_cast<size_t>(std::min<uint64_t>(here - std::min(here, at_from), short_total + 2 * sym));
            rd -= back;
            searched -= std::min(searched, back);
        }
        at_on = true;
        if (at_frames < pilotStartFrames()) at_frames = pilotStartFrames();   // once more, from all it can use
        else attemptFailed(CarrierAcquireFail::Timing, end);
    }

    /// The attempt ends without a lock, `end` the sample after the last one it
    /// read. A late look opens it on samples held for long: the search is ahead.
    void attemptFailed(CarrierAcquireFail why, uint64_t end) {
        if (at_own) {
            at_on = at_own = false;
            ++st.looks_failed;
            look_read = end - at_from;
            at_own_after = end;
            endLook(false);
            return;
        }
        const uint64_t now = std::max(end, searchFed());
        if (!at_return && !at_tune->sawWord() && !at_tune->ambiguous() && attemptLater()) return;
        ++st.air_failed[static_cast<size_t>(why)];
        at_on = false;
        if (at_return) {
            // The search may still find a signal there.
            return_next = std::max(return_next, now);
            return;
        }
        freeGain(now);
        if (!at_tune->sawWord()) {
            rememberFailed(at_offset_hz, at_from, at_phases.data(), at_phases.size(), now, at_strength);
            return;
        }
        // It was at a signal of this plan, which is tried again at the next
        // look. One that reads and never confirms is not to be read all the time.
        if (static_cast<double>(now - at_word_last) > kFailedPlaceKnownSeconds * sampleRate() + static_cast<double>(end - at_from)) {
            at_word_fails = 0;
            at_word_strength = 0.0;
        }
        at_word_last = now;
        at_word_strength = std::max(at_word_strength, at_strength);
        if (++at_word_fails >= 2)
            at_pause = now + (end - at_from) * (uint64_t{1} << std::min(at_word_fails - 2, 2u));
    }

    /// The attempt is given up for a reason that is not its own.
    void dropAttempt() {
        if (!at_on) return;
        if (!at_own) ++st.air_dropped;
        at_on = at_own = false;
        freeGain(buf_abs0 + buf.size());
    }

    // ---- beside a lock on which nothing decodes ----
    // The lock may be at a place where no signal is any more, while another
    // stands elsewhere: a station that has gone and one that has come, or the
    // same one begun anew. The search then runs on the samples the lock has
    // consumed, and writes nothing the lock reads. It begins when a look is due
    // and ends with the next codeword that decodes. What it finds at the lock's
    // own place it passes over: whether the word and the counter there still
    // hold is a look's to say, from a preamble, or where none is held by an
    // attempt of the same kind that begins at a frame of the lock (at_own): the
    // first one that read as another word or whose pilots say nothing, which is
    // held for it, so that nothing of a new mode is lost.
    // An attempt that confirms anything but what the lock holds moves the lock.
    bool     as_beside = false;     ///< the search is wanted until a codeword decodes
    uint64_t as_slips = 0;          ///< slip_st.slips when it last ran
    bool     at_beside = false;     ///< the attempt was opened beside a lock
    bool     at_own = false;        ///< and as a look at the lock's own place
    uint64_t at_rest = 0;           ///< dead pilots alone open no such look before this sample, absolute
    uint64_t at_own_after = 0;      ///< and none reads what the last one has read up to here
    static constexpr size_t kOwnLookBack = 4;   ///< frames that are held for one

    /// A frame of the lock and the counts when it was about to be cut.
    struct FrameMark {
        uint64_t at;                ///< first sample of its first symbol, absolute
        uint32_t f;
        uint64_t frames, failed, failed_weak;
    };
    std::deque<FrameMark> as_marks; ///< since a codeword last decoded, as far back as the search reaches, and the next frame

    void endBeside() {
        if (as_beside || at_beside) forgetFailed();
        if (at_beside) dropAttempt();
        if (as_beside) as_on = false;
        as_beside = at_beside = false;
        beside_left = 0;
        as_marks.clear();
    }

    /// After a frame of the lock: the search goes on up to the read position.
    /// `own`: a look is wanted, and there is no preamble to begin it on;
    /// `by_word`: because of what the frames from other_at on read as.
    void searchBeside(bool decoded, bool own, bool by_word) {
        if (!as_prefix || tracking.search_only) return;
        if (decoded) endBeside();
        if (as_slips != slip_st.slips || buf_abs0 + rd >= hole_at) {
            // Samples were put in or taken out, or are missing: nothing reads
            // across that.
            as_slips = slip_st.slips;
            hole_at = kNoStep;
            if (as_beside) as_on = false;
            if (at_beside) dropAttempt();
            as_marks.clear();
        }
        as_marks.push_back({buf_abs0 + rd + pending_advance + (preambleDue(air_f) ? pre_len : 0) + cp / 2, air_f, st.frames,
                            st.codewords - st.codewords_ok, st.layer[1].codewords - st.layer[1].decoded});
        const uint64_t now = buf_abs0 + rd, floor = now - std::min<uint64_t>(now, searchKept());
        while (as_marks.size() > 2 && as_marks[1].at <= floor) as_marks.pop_front();
        if (decoded) return;
        if (!as_beside && (look_due || slip_look)) {
            as_beside = true;
            // Pilots that have said nothing for a while: what is there now may
            // have begun with their silence.
            startSearch(slip_dead_from != 0 ? std::max(slip_dead_from, buf_abs0) : now);
        } else if (as_beside && !as_on) {
            startSearch(now);
        }
        if (own && !at_on) lookAtOwnPlace(by_word ? other_at : slip_dead_from != 0 ? slip_dead_from : now);
        // An attempt that begins on samples held for long catches up, some
        // frames of it for each one cut.
        beside_left = kLookPace * S;
        at_work += kDecodeWork;   // the frame just cut
        goOnBeside();
    }
    size_t beside_left = 0;   ///< symbols the attempt may still read before the lock cuts its next frame

    /// The search beside the lock up to the read position, or as far as the share
    /// of this call reaches: then beside_left is not 0, and the next call goes on
    /// before it cuts a frame.
    void goOnBeside() {
        const uint64_t now = buf_abs0 + rd;
        while (beside_left > 0) {
            const uint64_t look = as_on ? searchEnd() : kNoStep, step = attemptEnd();
            if (std::min(look, step) > now) break;
            if (at_work >= at_work_most) return;
            if (look <= step) { searchTo(look); continue; }
            attemptStep(step);
            if (!at_waits && beside_left > 0) --beside_left;
        }
        beside_left = 0;
    }

    /// Hz the receiver turns back at the absolute sample `a`.
    double turnedHz(uint64_t a) const {
        if (!wide_on) return 0.0;
        size_t s = 0;
        while (s + 1 < wsegs.size() && wsegs[s + 1].from <= a) ++s;
        return wsegs[s].step * sampleRate() / (2.0 * kPi);
    }
    /// The lock's carrier there, as the samples were received.
    double lockOffsetHz(uint64_t a) const { return turnedHz(a) + static_cast<double>(demod->fractionalCFOHz()); }

    uint32_t patternSlots() const { return at_tune->period() - static_cast<uint32_t>(as_every * S); }
    /// Position in the pattern of the first symbol of a frame with counter `f`,
    /// for the preambles the station was last found to send.
    uint32_t patternPhase(uint32_t f) const { return patternPhase(f, sent_mid); }
    uint32_t patternPhase(uint32_t f, bool mid) const {
        return mid ? patternSlots() + static_cast<uint32_t>(f % as_every * S) : at_tune->period();
    }

    /// The alignment is the lock's own: its carrier, its symbols, and its place
    /// in the pattern.
    bool atLock(uint64_t from, double offset_hz, const AirAlignment& a) const {
        if (as_marks.empty() || std::fabs(offset_hz - lockOffsetHz(from)) >= 0.5 * spacingHz()) return false;
        size_t i = as_marks.size() - 1;
        while (i > 0 && as_marks[i].at > from + cp) --i;
        const double off = static_cast<double>(static_cast<int64_t>(from - as_marks[i].at));
        const int64_t k = std::llround(off / static_cast<double>(sym));   // symbols from the frame's first
        if (std::fabs(off - static_cast<double>(k * static_cast<int64_t>(sym))) > static_cast<double>(cp)) return false;
        const int64_t rows = static_cast<int64_t>(S), slots = patternSlots(), first = patternPhase(as_marks[i].f);
        const auto end = a.phases.begin() + static_cast<ptrdiff_t>(a.phase_count);
        const auto among = [&](int64_t phase) { return std::find(a.phases.begin(), end, static_cast<uint32_t>(phase)) != end; };
        if (k < rows + 1 && among(static_cast<int64_t>(at_tune->period()) + ((k % rows) + rows) % rows)) return true;
        if (!sent_mid) return false;
        const int64_t phase = k < rows ? first + k : k - rows;   // behind the frame: the preamble that follows it
        return phase >= 0 && !(k >= rows && phase >= slots) && among(phase);
    }

    /// A look without a preamble: the word and the counter are read from the
    /// first frame on that begins at the sample `from` or later and is held.
    void lookAtOwnPlace(uint64_t from) {
        from = std::max({from, at_own_after, buf_abs0 + attemptMargin()});
        size_t i = 0;
        while (i + 1 < as_marks.size() && as_marks[i].at < from) ++i;
        const FrameMark& m = as_marks[i];
        at_retime = false;
        at_phases.assign(1, patternPhase(m.f));
        openAttempt(m.at, lockOffsetHz(m.at), 0, as_on ? as_prefix->taps() : ComplexBuf());
        at_own = true;
        slip_look = false;
        ++st.looks;
    }

    /// The attempt has confirmed what the lock holds. A place before the first
    /// frame marked is not compared: going back there and starting afresh loses
    /// fewer codewords than staying does (256 against 396 of 13,500 where a
    /// tone comes on right on a pilot).
    bool agreesWithLock() const {
        if (at_place.word != air_word || std::fabs(at_place.offset_hz - lockOffsetHz(at_place.first)) >= 0.5 * spacingHz()) return false;
        return std::any_of(as_marks.begin(), as_marks.end(), [&](const FrameMark& m) {
            return m.f == at_place.counter && (m.at > at_place.first ? m.at - at_place.first : at_place.first - m.at) <= cp;
        });
    }

    /// Then the channel is bad, and the lock stays as it is.
    void lockAgreed(uint64_t end) {
        ++(at_own ? st.looks_same : st.air_same);
        at_on = at_own = false;
        at_rest = end + static_cast<uint64_t>(kLookPauseSeconds * sampleRate());
        endLook(true);
    }

    /// The attempt has confirmed another place, word, or counter, and the frames
    /// a start needs have been consumed: what the lock did to the samples from
    /// there on is undone, and they are cut again from the attempt's first whole
    /// frame. A start that would find nothing leaves the lock where it is.
    void moveToAttempt(uint64_t end) {
        const PilotPlace p = at_place;
        const uint64_t from = std::max(p.first - std::min<uint64_t>(p.first, cp / 2 + cp), buf_abs0), now = buf_abs0 + rd;
        if (buf_abs0 + buf.size() - from + rawAvail() + pre_len + frame_len > cap) {
            attemptFailed(CarrierAcquireFail::SamplesLost, end);   // more to cut again than may wait
            return;
        }
        PilotStart start;
        if (!startFromPilots(*at_trial.demod, *at_trial.signs, p, p.counter, at_frames, static_cast<long>(from - buf_abs0), start)) {
            if (at_frames < pilotStartFrames()) at_frames = pilotStartFrames();   // once more, from all it can use
            else attemptFailed(CarrierAcquireFail::Timing, end);
            return;
        }
        // Frames cut on the wrong place, from the one that holds the new first sample on.
        FrameMark was = as_marks.front();
        size_t again = 0;
        bool same_grid = false;
        for (const FrameMark& m : as_marks) {
            if (m.at <= p.first + cp) was = m;
            same_grid = same_grid || (m.at > p.first ? m.at - p.first : p.first - m.at) <= cp;
        }
        while (p.first + framesSpan(p, again + 1) <= now) ++again;
        const bool keep_loop = ref_power > 0.f && same_grid;   // the clock of the frames that decoded
        ++st.lock_moves;
        if (!at_own) ++st.air_moves;
        as_seen.afresh += agreesWithLock();
        at_on = at_own = false;
        forgetLooks();
        rd = static_cast<size_t>(from - buf_abs0);
        clearWide();
        pending_advance = 0;
        if (sfo_active) {
            resampleAgain(keep_loop);
            fill(static_cast<size_t>(p.first - (buf_abs0 + rd)) + framesSpan(p, at_frames) + cp);
        }
        lb_run = 0; lb_pre.clear();
        disc_marks.clear();
        for (const FrontEvent& e : fe_held)
            if (e.from + discGuard() >= p.first) disc_marks.push_back(e.from);
        st.frames_again += st.frames - was.frames;
        const uint64_t again_strong = st.codewords - st.codewords_ok - was.failed;
        st.codewords_again += again_strong;
        st.layer[0].again += again_strong;
        st.layer[1].again += st.layer[1].codewords - st.layer[1].decoded - was.failed_weak;
        dep.onStreamBreak();
        dep_weak.onStreamBreak();
        if (!lockFromPilots(p, at_frames, again, true)) loseLock(CarrierLockLoss::SamplesLost);
    }

    /// What the attempt has read, of the first phase that has a word; null: none has.
    const CarrierAcquireInfo* attemptWord() const {
        for (size_t i = 0; at_on && i < at_tune->phases(); ++i)
            if (at_tune->live(i) && at_tune->info(i).word_known) return &at_tune->info(i);
        return nullptr;
    }
    /// The same with its times as input sample indices.
    CarrierAcquireInfo attemptInfo(CarrierAcquireInfo info) const {
        for (uint64_t* t : {&info.at_preamble, &info.at_word, &info.at_counter, &info.at_confirmed})
            if (*t != 0 || t == &info.at_preamble) *t = inputIndex(static_cast<size_t>(*t - buf_abs0));
        return info;
    }

    CarrierRxState shownState() const {
        return state == CarrierRxState::Searching && attemptWord() ? CarrierRxState::Acquiring : state;
    }
    CarrierAcquireInfo shownAcquisition() const {
        const CarrierAcquireInfo* own = attemptWord();
        const bool preamble = state == CarrierRxState::Acquiring && tune_info.word_known;
        return own && !preamble ? attemptInfo(*own) : tune_info;
    }
