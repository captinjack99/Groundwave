/**
 * @file cli_text.hpp
 * @brief Text the command-line tools print that may hold a file or device name.
 */
#pragma once

#include <cstdarg>
#include <cstdio>
#include <string>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <io.h>
#endif

namespace gw {
namespace cli {

/** printf to stdout or stderr for UTF-8 text. A pipe or a file gets the bytes
 *  as they are. A Windows console reads bytes in its own code page, so it is
 *  given the text as UTF-16 instead, and its code page is left alone. */
#if defined(__GNUC__) || defined(__clang__)
__attribute__((format(printf, 2, 3)))
#endif
inline void say(std::FILE* out, const char* fmt, ...) {
    va_list ap, again;
    va_start(ap, fmt);
    va_copy(again, ap);
    const int n = std::vsnprintf(nullptr, 0, fmt, ap);
    va_end(ap);
    std::string text(n > 0 ? static_cast<size_t>(n) + 1 : 1, '\0');
    std::vsnprintf(&text[0], text.size(), fmt, again);
    va_end(again);
    text.resize(text.size() - 1);
    if (text.empty()) return;
#ifdef _WIN32
    const HANDLE h = reinterpret_cast<HANDLE>(_get_osfhandle(_fileno(out)));
    DWORD mode = 0;
    if (GetConsoleMode(h, &mode)) {
        const int len = static_cast<int>(text.size());
        const int wide_len = MultiByteToWideChar(CP_UTF8, 0, text.data(), len, nullptr, 0);
        std::wstring wide(static_cast<size_t>(wide_len), L'\0');
        MultiByteToWideChar(CP_UTF8, 0, text.data(), len, &wide[0], wide_len);
        std::fflush(out);
        DWORD written = 0;
        if (WriteConsoleW(h, wide.data(), static_cast<DWORD>(wide.size()), &written, nullptr))
            return;
    }
#endif
    std::fwrite(text.data(), 1, text.size(), out);
}

} // namespace cli
} // namespace gw
