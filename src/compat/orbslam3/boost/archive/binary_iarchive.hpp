#pragma once
// No-op stub for boost::archive::binary_iarchive.
#include <boost/serialization/jo_stub_core.hpp>
namespace boost { namespace archive {
class binary_iarchive {
 public:
  template <class Stream> explicit binary_iarchive(Stream&) {}
  template <class T> binary_iarchive& operator&(T&) { return *this; }
  template <class T> binary_iarchive& operator<<(const T&) { return *this; }
  template <class T> binary_iarchive& operator>>(T&) { return *this; }
  template <class T> void save_binary(const T&, std::size_t) {}
  void close() {}
};
}}  // namespace boost::archive
