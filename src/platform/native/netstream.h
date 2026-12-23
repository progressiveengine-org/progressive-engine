// SPDX-License-Identifier: AGPL-3.0-only
/**
 * 2.4 (lane w): the native network beneath the WebSocket and the check that proves it works.
 *
 * The WebSocket (websocket_native.cpp) speaks RFC 6455 over a byte stream to the server.  A plain
 * `ws://` stream is a socket of its own (POSIX); a `wss://` stream needs TLS, which each system lends
 * in its own way – nothing is bundled, and each checks the server's certificate against the system's
 * roots and the host name (no way to switch that off here):
 *  - Linux: the system's OpenSSL 3, borrowed at run time (libssl.so.3) – websocket_native.cpp;
 *  - macOS: Network.framework (tls_apple.cpp);
 *  - Android: Java's own TLS (javax.net.ssl.SSLSocket through JNI – platform/sdl/android_tls.cpp, set
 *    with setSecureStreams by the SDL program, as setNetwork is);
 *  - Windows: the whole WebSocket (ws:// and wss://) and the HTTP requests through WinHTTP
 *    (net_windows.cpp) – the system's TLS (Schannel) with its certificate store.
 */
#pragma once

#include <functional>
#include <memory>
#include <string>

#include "core/config.h"

#include "platform/plat.h"

namespace fs::plat::native {

/** A connected byte stream to a server (used on one thread: the connection's own). */
class NetStream {
 public:
  virtual ~NetStream() = default;
  /** wait until something can be read (or written: `write`); false after `ms` */
  virtual bool wait(bool write, int ms) = 0;
  /** all of `data` written; false: the connection is gone */
  virtual bool writeAll(const char* data, size_t n) = 0;
  /** what has come (at most `n` bytes): > 0 bytes, 0 nothing now, < 0 the connection is gone */
  virtual long readSome(char* into, size_t n) = 0;
  /** bytes already received and not yet read (TLS buffers them: wait() need not be asked) */
  virtual bool pending() const = 0;
};

/** a TLS stream to host:port within `ms` – the certificate checked; null when it could not be made */
using SecureOpener = std::function<std::unique_ptr<NetStream>(const std::string& host, const std::string& port, int ms)>;
/** how `wss://` streams are made from now on (Android's SDL program sets Java's; unset: the system's default above) */
void setSecureStreams(SecureOpener opener);

#if defined(__APPLE__)
/** (tls_apple.cpp) Network.framework's TLS */
std::unique_ptr<NetStream> appleSecureStream(const std::string& host, const std::string& port, int ms);
#endif
#if defined(_WIN32)
/** (net_windows.cpp) an HTTP request through WinHTTP – the host's network on Windows */
Response winhttpFetch(const Request& request);
#endif

/**
 * Can this build reach a server?  HTTPS: `GET <server>/api/v1/info` through plat::fetch; WebSocket:
 * a guest at `<server>/api/v1/ws` (wss:// for an https:// server) to a session code that is made up –
 * the server opens, says `bye` (not_found) and closes; a guest is harmless.  Each step is printed
 * ("fahrsim-sdl: net-check: …"), the last line "passed" or "FAILED".  It runs the host's loop itself
 * (pump()) for at most about two minutes: call it before the game starts.  The network must be on
 * (useNetwork).
 */
bool networkCheck(const std::string& server = PE_GAME_SITE);

}  // namespace fs::plat::native
