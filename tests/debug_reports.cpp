/**
 * @file debug_reports.cpp
 * @brief Linked into every test program on Windows: what a check of the Debug
 *        library finds goes to the log and ends the program.
 *
 * Without it such a check opens an error box and waits for a click, which
 * nobody makes on the hosted builds.
 */
#include <windows.h>

#include <crtdbg.h>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>

namespace {

void invalidParameter(const wchar_t* expression, const wchar_t* function, const wchar_t* file, unsigned line, uintptr_t) {
    std::fprintf(stderr, "invalid parameter: %ls in %ls (%ls:%u)\n", expression ? expression : L"?",
                 function ? function : L"?", file ? file : L"?", line);
    std::fflush(nullptr);
    std::_Exit(3);
}

const bool g_to_the_log = [] {
    SetErrorMode(SEM_FAILCRITICALERRORS | SEM_NOGPFAULTERRORBOX | SEM_NOOPENFILEERRORBOX);
    _set_abort_behavior(0, _WRITE_ABORT_MSG | _CALL_REPORTFAULT);
    _set_invalid_parameter_handler(invalidParameter);
    for (const int kind : {_CRT_WARN, _CRT_ERROR, _CRT_ASSERT}) {
        // Macros without an effect in a Release build.
        (void)kind;
        (void)_CrtSetReportMode(kind, _CRTDBG_MODE_FILE);
        (void)_CrtSetReportFile(kind, _CRTDBG_FILE_STDERR);
    }
    return true;
}();

} // namespace
