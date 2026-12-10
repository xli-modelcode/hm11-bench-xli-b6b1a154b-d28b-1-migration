#include "hm11/response_buffer.hpp"

namespace hm11 {

ResponseBuffer::ResponseBuffer() { data_.fill(0); }

bool ResponseBuffer::start_with(std::string_view value, std::size_t from,
                                std::size_t to) const {
  if (from >= kCapacity || to >= kCapacity) return false;
  const std::size_t n = value.size();
  if (n == 0) return true;

  if (from <= to) {
    if (from + n - 1 > to) return false;
    for (std::size_t i = 0; i < n; ++i) {
      if (data_[from + i] != static_cast<std::uint8_t>(value[i])) return false;
    }
    return true;
  }

  // Wrapped: the match window is [from, end) U [0, to]. Compare the head
  // bytes that fit before the end of the ring, then the tail bytes at the
  // start of the ring — the tail may not exceed `to + 1` bytes (Ada semantics).
  const std::size_t head = kCapacity - from;  // bytes from `from` to end
  if (n <= head) {
    for (std::size_t i = 0; i < n; ++i) {
      if (data_[from + i] != static_cast<std::uint8_t>(value[i])) return false;
    }
    return true;
  }
  const std::size_t tail = n - head;
  if (tail > to + 1) return false;
  for (std::size_t i = 0; i < head; ++i) {
    if (data_[from + i] != static_cast<std::uint8_t>(value[i])) return false;
  }
  for (std::size_t i = 0; i < tail; ++i) {
    if (data_[i] != static_cast<std::uint8_t>(value[head + i])) return false;
  }
  return true;
}

std::size_t ResponseBuffer::find(std::string_view value, std::size_t from,
                                 std::size_t to) const {
  const std::size_t n = value.size();
  if (n == 0) return from;
  if (from >= kCapacity || to >= kCapacity) return kNotFound;

  // Ada Do_Find: matches must lie fully inside [begin, beginEnd+n-1]; the
  // match itself is contiguous (no wrap inside a single match).
  auto scan = [&](std::size_t begin, std::size_t last_start) -> std::size_t {
    if (last_start < begin) return kNotFound;
    for (std::size_t i = begin; i <= last_start; ++i) {
      bool ok = true;
      for (std::size_t j = 0; j < n; ++j) {
        if (data_[i + j] != static_cast<std::uint8_t>(value[j])) {
          ok = false;
          break;
        }
      }
      if (ok) return i;
    }
    return kNotFound;
  };

  if (from <= to) {
    if (to + 1 < n) return kNotFound;
    return scan(from, to + 1 - n);
  }
  std::size_t r = scan(from, kCapacity - n);
  if (r != kNotFound) return r;
  // Matches straddling the end of the ring: start at i in (kCapacity-n, kCapacity),
  // wrapping into the start of the ring. The wrapped tail must not extend past `to`.
  if (kCapacity >= n + 1) {
    for (std::size_t i = kCapacity - n + 1; i < kCapacity; ++i) {
      const std::size_t head = kCapacity - i;
      const std::size_t tail = n - head;
      if (tail > to + 1) break;
      bool ok = true;
      for (std::size_t j = 0; j < head && ok; ++j) {
        if (data_[i + j] != static_cast<std::uint8_t>(value[j])) ok = false;
      }
      for (std::size_t j = 0; j < tail && ok; ++j) {
        if (data_[j] != static_cast<std::uint8_t>(value[head + j])) ok = false;
      }
      if (ok) return i;
    }
  }
  if (to + 1 >= n) return scan(0, to + 1 - n);
  return kNotFound;
}

std::size_t ResponseBuffer::calc_length(std::size_t from, std::size_t zero) const {
  if (from == zero) return 0;
  if (from < zero) return zero - from;
  return (kCapacity - from) + zero;
}

std::size_t ResponseBuffer::move_forward(std::size_t& pos, std::size_t add,
                                         std::size_t zero) const {
  pos += add;
  if (pos >= kCapacity) pos -= kCapacity;
  return calc_length(pos, zero);
}

void ResponseBuffer::append(std::string& out, std::size_t from,
                            std::size_t to) const {
  auto emit = [&](std::size_t a, std::size_t b) {
    for (std::size_t i = a; i <= b; ++i) out.push_back(static_cast<char>(data_[i]));
  };
  if (from <= to) {
    emit(from, to);
  } else {
    emit(from, kCapacity - 1);
    emit(0, to);
  }
}

void ResponseBuffer::copy_out(std::uint8_t* out, std::size_t count,
                              std::size_t from) const {
  for (std::size_t i = 0; i < count; ++i) {
    out[i] = data_[(from + i) % kCapacity];
  }
}

std::string ResponseBuffer::copy_string(std::size_t count, std::size_t from) const {
  std::string out;
  out.resize(count);
  copy_out(reinterpret_cast<std::uint8_t*>(out.data()), count, from);
  return out;
}

}  // namespace hm11

namespace hm11 {

std::size_t ResponseBuffer::find_zero(std::size_t from) const {
  for (std::size_t i = from; i < kCapacity; ++i) {
    if (data_[i] == 0) return i;
  }
  return kCapacity;
}

}  // namespace hm11
