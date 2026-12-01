#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <new>

namespace esphome { namespace meshcore { namespace contact_safety {

// Allocate once at startup, explicitly report failure, never reallocate in RX.
template<class T, size_t Limit> class Table {
 public:
  bool init() { if (!data_) data_.reset(new (std::nothrow) T[Limit]{}); return bool(data_); }
  size_t size() const { return size_; }
  void clear() { size_ = 0; }
  T *begin() { return data_.get(); }
  const T *begin() const { return data_.get(); }
  T *end() { return size_ ? begin() + size_ : begin(); }
  const T *end() const { return size_ ? begin() + size_ : begin(); }
  T &operator[](size_t i) { return data_[i]; }
  const T &operator[](size_t i) const { return data_[i]; }
  bool emplace_back() { return push_back(T{}); }
  bool push_back(const T &v) {
    if (!data_ || size_ == Limit) return false;
    data_[size_++] = v; return true;
  }
  void erase(T *it) { std::move(it + 1, end(), it); data_[--size_] = T{}; }
 private:
  std::unique_ptr<T[]> data_;
  size_t size_{0};
};

// Length-delimited UTF-8 validation: no strlen, allocation, or partial codepoints.
inline bool valid_text(const char *text, size_t length) {
  if (!text && length) return false;
  for (size_t i = 0; i < length;) {
    const uint8_t a = static_cast<uint8_t>(text[i++]);
    if (a < 0x80) {
      if ((a < 0x20 && a != '\n' && a != '\r' && a != '\t') || a == 0x7f) return false;
      continue;
    }
    unsigned n; uint32_t cp, minimum;
    if (a >= 0xc2 && a <= 0xdf) { n=1; cp=a&0x1f; minimum=0x80; }
    else if (a >= 0xe0 && a <= 0xef) { n=2; cp=a&0x0f; minimum=0x800; }
    else if (a >= 0xf0 && a <= 0xf4) { n=3; cp=a&7; minimum=0x10000; }
    else return false;
    if (length-i < n) return false;
    while (n--) {
      const uint8_t b = static_cast<uint8_t>(text[i++]);
      if ((b&0xc0) != 0x80) return false;
      cp=(cp<<6)|(b&0x3f);
    }
    if (cp < minimum || cp > 0x10ffff || (cp >= 0xd800 && cp <= 0xdfff)) return false;
  }
  return true;
}

// Upstream reads flagged fields BEFORE checking their bounds. Check first.
inline bool valid_advert(const uint8_t *data, size_t length, size_t maximum) {
  if (!data || !length || length > maximum || length > 255) return false;
  const uint8_t flags=data[0], type=flags&15;
  if (type < 1 || type > 4) return false;
  const size_t fields=1 + ((flags&0x10) ? 8 : 0) + ((flags&0x20) ? 2 : 0) + ((flags&0x40) ? 2 : 0);
  if (length < fields) return false;
  if (!(flags&0x80)) return length == fields;
  const size_t name_length=length-fields;
  return name_length > 0 && name_length <= 31 && valid_text(reinterpret_cast<const char *>(data+fields), name_length);
}

inline bool auto_add(bool cache_only, bool manual, uint8_t flags, uint8_t type, uint8_t hops, uint8_t max_hops) {
  return !cache_only && type >= 1 && type <= 4 && (!manual || (flags & (1U<<type))) && (!max_hops || hops < max_hops);
}

}}}  // namespace esphome::meshcore::contact_safety
