// HM-11/CC2541 BLE UART driver — circular response buffer.
// Mirrors the Ada Responce array and its index helpers. All indices are
// 0-based here; `size() == MaxMessageLength * 5` matches the Ada `Responce`.
#ifndef HM11_RESPONSE_BUFFER_HPP
#define HM11_RESPONSE_BUFFER_HPP

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include <span>
#include <string>

#include "hm11/types.hpp"

namespace hm11 {

class ResponseBuffer {
 public:
  static constexpr std::size_t kCapacity = MaxMessageLength * 5;

  ResponseBuffer();

  std::size_t size() const { return kCapacity; }
  std::uint8_t at(std::size_t index) const { return data_[index]; }
  std::uint8_t& at(std::size_t index) { return data_[index]; }
  std::uint8_t* data() { return data_.data(); }
  const std::uint8_t* data() const { return data_.data(); }

  // Direct access to the backing store as bytes (used for span-based receive).
  std::span<std::uint8_t> bytes() { return std::span<std::uint8_t>(data_); }

  // Ada Start_With: true if `value` appears at [from, to] (inclusive),
  // with wrap-around when from > to.
  bool start_with(std::string_view value, std::size_t from, std::size_t to) const;

  // Ada Find_Zero: index of first 0 byte in [from, end], or size() if none.
  std::size_t find_zero(std::size_t from) const;

  // Ada Find: first index in [from, to] (wrapping if from > to) where `value`
  // matches; returns size() when not found (Ada returns 0; callers here use
  // kNotFound).
  static constexpr std::size_t kNotFound = static_cast<std::size_t>(-1);
  std::size_t find(std::string_view value, std::size_t from, std::size_t to) const;

  // Ada Calc_Lenght.
  std::size_t calc_length(std::size_t from, std::size_t zero) const;

  // Ada Move: advance `pos` by `add` (wrapping); returns new length to `zero`.
  std::size_t move_forward(std::size_t& pos, std::size_t add, std::size_t zero) const;

  // Ada Append: copy [from, to] (wrapping) into a growable char buffer.
  void append(std::string& out, std::size_t from, std::size_t to) const;

  // Ada Copy: copy `count` bytes starting at `from` (wrapping) into `out`.
  void copy_out(std::uint8_t* out, std::size_t count, std::size_t from) const;

  // Ada Copy overload copying into a string of fixed size.
  std::string copy_string(std::size_t count, std::size_t from) const;

 private:
  std::array<std::uint8_t, kCapacity> data_{};
};

}  // namespace hm11

#endif  // HM11_RESPONSE_BUFFER_HPP
