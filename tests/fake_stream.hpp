// Streaming test fixture: a scripted UART plus a scripted LastReadPositionHandler.
//
// The driver polls the injected LastReadPositionHandler to learn how many
// bytes of the circular response buffer are valid. Real hardware fills the
// buffer via IRQ over time; this fixture models that two ways:
//
//  - chunked mode (`StreamScript::whole` / `StreamScript::chunked`): bytes are
//    revealed `chunk` at a time, written into the ring as they arrive and
//    wrapping modulo the ring capacity. The stream length is not limited by
//    the ring size, so read/write positions wrapping around the buffer are
//    exercised. This mirrors the hardware ring, which also wraps.
//  - explicit steps: `steps` are replayed one per poll and the whole payload
//    is written into the ring up front (bytes at offset i land at i %
//    capacity). Useful for byte-at-a-time partial-frame tests. Payloads must
//    stay below the ring capacity for this mode to be meaningful.
//
// When the poll sequence is exhausted, the last step repeats forever.
#ifndef HM11_TEST_FAKE_STREAM_HPP
#define HM11_TEST_FAKE_STREAM_HPP

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "hm11/driver.hpp"
#include "hm11/response_buffer.hpp"
#include "hm11/uart.hpp"

namespace hm11test {

struct StreamScript {
  struct Step {
    std::size_t zero;   // write position reported to the driver
    bool closed;        // stream closed flag reported to the driver
  };
  std::string payload;         // bytes that have "arrived" from the module
  std::vector<Step> steps;     // explicit mode: replayed one per poll
  std::size_t cursor = 0;      // index into steps
  int polls = 0;

  // Chunked mode: bytes are revealed `chunk` per poll, written into the ring
  // as they arrive. `chunk == 0` selects explicit-step mode.
  std::size_t chunk = 0;
  std::size_t revealed = 0;    // bytes revealed so far (chunked mode)
  std::uint8_t* dest = nullptr;  // ring buffer captured by the receive handler
  hm11::UartStatus drainStatus = hm11::UartStatus::Ok;  // non-stream drain result

  // Reveal the next slice of the payload into the ring, wrapping modulo the
  // ring capacity exactly like the hardware write pointer.
  void revealNextChunk() {
    const std::size_t cap = hm11::ResponseBuffer::kCapacity;
    const std::size_t end = (std::min)(revealed + chunk, payload.size());
    for (std::size_t i = revealed; i < end; ++i) {
      dest[i % cap] = static_cast<std::uint8_t>(payload[i]);
    }
    revealed = end;
  }

  // A script that reveals the whole payload in `chunks` increments, then
  // closes the stream. Positions are reported modulo the ring capacity.
  static StreamScript whole(std::string payload, std::size_t chunks = 1) {
    StreamScript s;
    s.payload = std::move(payload);
    const std::size_t n = s.payload.size();
    s.chunk = n == 0 ? 1 : (n + chunks - 1) / chunks;
    return s;
  }

  // Reveal the payload `chunk` bytes per poll. Use for streams larger than
  // the ring capacity (wrap-around coverage).
  static StreamScript chunked(std::string payload, std::size_t chunk) {
    StreamScript s;
    s.payload = std::move(payload);
    s.chunk = chunk == 0 ? 1 : chunk;
    return s;
  }
};

inline hm11::ReceiveHandler makeStreamReceive(const std::shared_ptr<StreamScript>& s) {
  return [s](hm11::IUartPort&, std::uint8_t* dest, std::size_t length,
             std::uint32_t /*timeout_ms*/, bool as_stream) -> hm11::UartStatus {
    if (as_stream) {
      if (s->chunk != 0) {
        // Bytes arrive incrementally (see LastReadPositionHandler); capture
        // the ring pointer here and fill it in poll order.
        s->dest = dest;
        return hm11::UartStatus::Ok;
      }
      const std::size_t cap = length;  // dest is the whole ring buffer
      const std::size_t n = s->payload.size();
      for (std::size_t i = 0; i < n; ++i) {
        dest[i % cap] = static_cast<std::uint8_t>(s->payload[i]);
      }
      return hm11::UartStatus::Ok;
    }
    return s->drainStatus;  // non-stream drain after stream end
  };
}

inline hm11::LastReadPositionHandler makeStreamPosition(const std::shared_ptr<StreamScript>& s) {
  return [s](bool& closed, std::size_t& zero) {
    ++s->polls;
    const std::size_t cap = hm11::ResponseBuffer::kCapacity;
    if (s->chunk != 0) {
      if (s->dest == nullptr) {
        // Stream receive was never called; nothing to report.
        closed = true;
        zero = 0;
        return;
      }
      if (s->revealed < s->payload.size()) {
        s->revealNextChunk();
        closed = false;
      } else {
        closed = true;
      }
      zero = s->revealed % cap;
      return;
    }
    const StreamScript::Step step =
        s->steps.empty() ? StreamScript::Step{0, true}
        : (s->cursor < s->steps.size() ? s->steps[s->cursor++] : s->steps.back());
    closed = step.closed;
    zero = step.zero;
  };
}

}  // namespace hm11test

#endif  // HM11_TEST_FAKE_STREAM_HPP
