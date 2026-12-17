#pragma once
// No-op stub for boost::archive::binary_oarchive.
#include <boost/serialization/jo_stub_core.hpp>
namespace boost { namespace archive {
class binary_oarchive {
 public:
  template <class Stream> explicit binary_oarchive(Stream&) {}
  template <class T> binary_oarchive& operator&(T&) { return *this; }
  template <class T> binary_oarchive& operator<<(const T&) { return *this; }
  template <class T> binary_oarchive& operator>>(T&) { return *this; }
  template <class T> void save_binary(const T&, std::size_t) {}
  void close() {}
};
}}  // namespace boost::archive
