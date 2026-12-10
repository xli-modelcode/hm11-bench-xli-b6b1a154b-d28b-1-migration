#include "hm11/response_buffer.hpp"

#include "test_harness.hpp"

#include <cstring>
#include <string>

using namespace hm11;

static ResponseBuffer makeBuffer(const std::string& bytes, std::size_t at = 0) {
  ResponseBuffer b;
  std::memcpy(b.data() + at, bytes.data(), bytes.size());
  return b;
}

HMT_TEST(calc_length_linear) {
  ResponseBuffer b;
  HMT_CHECK_EQ(b.calc_length(0, 0), 0u);
  HMT_CHECK_EQ(b.calc_length(3, 10), 7u);
  HMT_CHECK_EQ(b.calc_length(0, ResponseBuffer::kCapacity), ResponseBuffer::kCapacity);
}

HMT_TEST(calc_length_wrapped) {
  ResponseBuffer b;
  const std::size_t n = ResponseBuffer::kCapacity;
  // from near end, zero near start
  HMT_CHECK_EQ(b.calc_length(n - 3, 5), 8u);
  HMT_CHECK_EQ(b.calc_length(n - 1, 0), 1u);
}

HMT_TEST(start_with_linear) {
  auto b = makeBuffer("OK+DISC:AABB");
  HMT_CHECK(b.start_with("OK+DISC:", 0, 11));
  HMT_CHECK(!b.start_with("OK+NAME:", 0, 11));
  HMT_CHECK(b.start_with("OK+DISC:", 0, 7));   // exactly fits
  HMT_CHECK(!b.start_with("OK+DISC:", 0, 6));  // too short a window
}

HMT_TEST(start_with_wrapped) {
  const std::size_t n = ResponseBuffer::kCapacity;
  ResponseBuffer b;
  // Place "OK+DISC:" straddling the end of the buffer.
  const std::string pat = "OK+DISC:";
  const std::size_t from = n - 3;
  std::memcpy(b.data() + from, pat.data(), 3);
  std::memcpy(b.data(), pat.data() + 3, pat.size() - 3);
  const std::size_t to = pat.size() - 4;
  HMT_CHECK(b.start_with(pat, from, to));
  HMT_CHECK(!b.start_with("XX+DISC:", from, to));
}

HMT_TEST(find_zero_basic) {
  ResponseBuffer b;
  std::memset(b.data(), 'A', ResponseBuffer::kCapacity);
  std::memcpy(b.data(), "AB", 2);
  b.at(2) = 0;
  HMT_CHECK_EQ(b.find_zero(0), 2u);
  HMT_CHECK_EQ(b.find_zero(3), ResponseBuffer::kCapacity);
}

HMT_TEST(find_linear) {
  auto b = makeBuffer("xxOK+DISC:yy");
  HMT_CHECK_EQ(b.find("OK+DISC:", 0, 11), 2u);
  HMT_CHECK_EQ(b.find("NOPE", 0, 11), ResponseBuffer::kNotFound);
}

HMT_TEST(find_wrapped) {
  const std::size_t n = ResponseBuffer::kCapacity;
  const std::string pat = "OK+RSSI:";
  ResponseBuffer b;

  // Match entirely in the tail part of the wrapped range.
  std::memset(b.data() + n - pat.size(), 0, pat.size());
  std::memcpy(b.data() + n - pat.size(), pat.data(), pat.size());
  HMT_CHECK_EQ(b.find(pat, n - pat.size(), 3), n - pat.size());

  // Match entirely in the head part of the wrapped range.
  ResponseBuffer b2;
  std::memcpy(b2.data(), pat.data(), pat.size());
  HMT_CHECK_EQ(b2.find(pat, n - 2, pat.size() - 1), 0u);

  // Straddling the wrap boundary IS a match (porting instruction requires the
  // find-style helper to detect straddling matches; Ada semantics diverge here).
  ResponseBuffer b3;
  const std::size_t from = n - 4;
  std::memcpy(b3.data() + from, pat.data(), 4);
  std::memcpy(b3.data(), pat.data() + 4, pat.size() - 4);
  HMT_CHECK_EQ(b3.find(pat, from, pat.size() - 5), from);
  // ...but not when the wrapped tail would extend past `to`.
  HMT_CHECK_EQ(b3.find(pat, from, pat.size() - 6), ResponseBuffer::kNotFound);

  // CRLF straddling the ring end: CR at kCapacity-1, LF at 0.
  ResponseBuffer b4;
  b4.at(n - 1) = '\r';
  b4.at(0) = '\n';
  HMT_CHECK_EQ(b4.find("\r\n", 3, 0), n - 1);
}

HMT_TEST(move_forward_wraps) {
  ResponseBuffer b;
  const std::size_t n = ResponseBuffer::kCapacity;
  std::size_t pos = n - 2;
  std::size_t len = b.move_forward(pos, 5, 3);
  HMT_CHECK_EQ(pos, 3u);
  HMT_CHECK_EQ(len, 0u);  // pos == zero => 0
  pos = n - 2;
  len = b.move_forward(pos, 4, 10);
  HMT_CHECK_EQ(pos, 2u);
  HMT_CHECK_EQ(len, 8u);  // (n - 2) + 10
}

HMT_TEST(append_and_copy_out) {
  const std::size_t n = ResponseBuffer::kCapacity;
  ResponseBuffer b;
  std::memcpy(b.data() + n - 3, "ABC", 3);
  std::memcpy(b.data(), "DE", 2);
  std::string out;
  b.append(out, n - 3, 1);  // wrapped append
  HMT_CHECK_EQ(out, std::string("ABCDE"));

  std::uint8_t buf[5]{};
  b.copy_out(buf, 5, n - 3);
  HMT_CHECK(std::memcmp(buf, "ABCDE", 5) == 0);
  HMT_CHECK_EQ(b.copy_string(5, n - 3), std::string("ABCDE"));
}

HMT_TEST(append_linear) {
  ResponseBuffer b;
  std::memcpy(b.data() + 2, "HELLO", 5);
  std::string out;
  b.append(out, 2, 6);
  HMT_CHECK_EQ(out, std::string("HELLO"));
}


HMT_TEST(start_with_wrapped_rejects_tail_beyond_to) {
  const std::size_t n = ResponseBuffer::kCapacity;
  ResponseBuffer b;
  std::memset(b.data(), 'X', n);
  std::memcpy(b.data() + n - 3, "OK+", 3);
  std::memcpy(b.data(), "DISCE", 5);
  // Pattern "OK+DISCE" wraps the boundary; tail is 5 bytes but `to` only allows 3.
  HMT_CHECK(!b.start_with("OK+DISCE", n - 3, 2));
  // With a sufficient `to`, the same buffer must match.
  HMT_CHECK(b.start_with("OK+DISCE", n - 3, 4));
}

HMT_MAIN()
