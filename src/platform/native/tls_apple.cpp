// SPDX-License-Identifier: AGPL-3.0-only
/**
 * 2.4 (lane w): `wss://` on macOS (and iOS) – a TLS stream through Network.framework
 * (platform/native/netstream.h).  The connection is made and kept by the system on a dispatch
 * queue of its own; this side waits for it: what arrives is gathered in a buffer that readSome()
 * takes from, what is written waits until the system has taken it.  The certificate is checked
 * by the system's own trust evaluation (its roots, the host name of the endpoint) – the defaults of
 * nw_parameters_create_secure_tcp, nothing is loosened.  The plain `ws://` socket stays the POSIX one.
 */
#if defined(__APPLE__)

#include <Network/Network.h>
#include <dispatch/dispatch.h>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <string>

#include "platform/native/netstream.h"

namespace fs::plat::native {

namespace {

/** what the system's queue and the connection's thread share */
struct State {
  std::mutex m;
  std::condition_variable cv;
  /** 0 connecting, 1 ready, -1 failed (or cancelled) */
  int phase = 0;
  bool cancelled = false;
  std::string in;
  bool eof = false;
  /** sends the system has not finished yet; a failed send */
  int sending = 0;
  bool sendFailed = false;
};

/** one receive after the other, for as long as the connection lasts */
void receiveMore(nw_connection_t conn, std::shared_ptr<State> st) {
  nw_connection_receive(conn, 1, 65536, ^(dispatch_data_t content, nw_content_context_t context, bool complete, nw_error_t error) {
    bool more = true;
    {
      std::lock_guard<std::mutex> lock(st->m);
      if (content) {
        dispatch_data_apply(content, ^bool(dispatch_data_t, size_t, const void* buffer, size_t size) {
          st->in.append(static_cast<const char*>(buffer), size);
          return true;
        });
      }
      if (error || st->phase < 0 || (complete && (!context || nw_content_context_get_is_final(context)))) {
        st->eof = true;
        more = false;
      }
    }
    st->cv.notify_all();
    if (more) receiveMore(conn, st);
  });
}

class AppleTls : public NetStream {
 public:
  nw_connection_t conn = nullptr;
  dispatch_queue_t queue = nullptr;
  std::shared_ptr<State> st = std::make_shared<State>();

  ~AppleTls() override {
    if (conn) {
      nw_connection_cancel(conn);
      // (the last word of the system: cancelled – nothing of this connection runs afterwards)
      std::unique_lock<std::mutex> lock(st->m);
      st->cv.wait_for(lock, std::chrono::seconds(5), [this] { return st->cancelled; });
      lock.unlock();
      nw_release(conn);
    }
    if (queue) dispatch_release(queue);
  }

  bool wait(bool write, int ms) override {
    if (write) return true;
    std::unique_lock<std::mutex> lock(st->m);
    return st->cv.wait_for(lock, std::chrono::milliseconds(ms), [this] { return !st->in.empty() || st->eof; });
  }

  bool writeAll(const char* data, size_t n) override {
    if (n == 0) return true;
    {
      std::lock_guard<std::mutex> lock(st->m);
      if (st->eof || st->sendFailed || st->phase != 1) return false;
      st->sending++;
    }
    dispatch_data_t bytes = dispatch_data_create(data, n, queue, DISPATCH_DATA_DESTRUCTOR_DEFAULT);
    std::shared_ptr<State> s = st;
    nw_connection_send(conn, bytes, NW_CONNECTION_DEFAULT_MESSAGE_CONTEXT, false, ^(nw_error_t error) {
      {
        std::lock_guard<std::mutex> lock(s->m);
        s->sending--;
        if (error) s->sendFailed = true;
      }
      s->cv.notify_all();
    });
    dispatch_release(bytes);
    std::unique_lock<std::mutex> lock(st->m);
    // (the system has taken it – or the connection is gone)
    st->cv.wait_for(lock, std::chrono::seconds(30), [this] { return st->sending == 0 || st->phase < 0; });
    return st->sending == 0 && !st->sendFailed;
  }

  long readSome(char* into, size_t n) override {
    std::lock_guard<std::mutex> lock(st->m);
    if (!st->in.empty()) {
      const size_t k = std::min(n, st->in.size());
      st->in.copy(into, k);
      st->in.erase(0, k);
      return static_cast<long>(k);
    }
    return st->eof ? -1 : 0;
  }

  bool pending() const override {
    std::lock_guard<std::mutex> lock(st->m);
    return !st->in.empty();
  }
};

}  // namespace

std::unique_ptr<NetStream> appleSecureStream(const std::string& host, const std::string& port, int ms) {
  auto c = std::make_unique<AppleTls>();
  nw_endpoint_t endpoint = nw_endpoint_create_host(host.c_str(), port.c_str());
  // (TLS with the system's defaults: the certificate's chain to the system's roots, the endpoint's host name – and SNI)
  nw_parameters_t params = nw_parameters_create_secure_tcp(NW_PARAMETERS_DEFAULT_CONFIGURATION, NW_PARAMETERS_DEFAULT_CONFIGURATION);
  c->conn = nw_connection_create(endpoint, params);
  nw_release(endpoint);
  nw_release(params);
  if (!c->conn) return nullptr;
  c->queue = dispatch_queue_create("org.progressiveengine.wss", DISPATCH_QUEUE_SERIAL);
  nw_connection_set_queue(c->conn, c->queue);
  std::shared_ptr<State> st = c->st;
  nw_connection_set_state_changed_handler(c->conn, ^(nw_connection_state_t state, nw_error_t) {
    {
      std::lock_guard<std::mutex> lock(st->m);
      if (state == nw_connection_state_ready) st->phase = 1;
      else if (state == nw_connection_state_failed || state == nw_connection_state_cancelled) {
        st->phase = -1;
        st->eof = true;
        if (state == nw_connection_state_cancelled) st->cancelled = true;
      }
      // (waiting: no way there yet – the system tries again; the time limit below decides)
    }
    st->cv.notify_all();
  });
  nw_connection_start(c->conn);
  {
    std::unique_lock<std::mutex> lock(st->m);
    st->cv.wait_for(lock, std::chrono::milliseconds(ms), [&st] { return st->phase != 0; });
    if (st->phase != 1) return nullptr;   // (the destructor cancels it)
  }
  receiveMore(c->conn, st);
  return c;
}

}  // namespace fs::plat::native

#endif  // __APPLE__
