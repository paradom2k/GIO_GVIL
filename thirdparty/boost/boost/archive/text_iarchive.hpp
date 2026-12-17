#pragma once
// No-op stub for boost::archive::text_iarchive.
#include <boost/serialization/jo_stub_core.hpp>
namespace boost { namespace archive {
class text_iarchive {
 public:
  template <class Stream> explicit text_iarchive(Stream&) {}
  template <class T> text_iarchive& operator&(T&) { return *this; }
  template <class T> text_iarchive& operator<<(const T&) { return *this; }
  template <class T> text_iarchive& operator>>(T&) { return *this; }
  template <class T> void save_binary(const T&, std::size_t) {}
  void close() {}
};
}}  // namespace boost::archive
