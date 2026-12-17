#pragma once
// No-op stub for boost::archive::xml_oarchive.
#include <boost/serialization/jo_stub_core.hpp>
namespace boost { namespace archive {
class xml_oarchive {
 public:
  template <class Stream> explicit xml_oarchive(Stream&) {}
  template <class T> xml_oarchive& operator&(T&) { return *this; }
  template <class T> xml_oarchive& operator<<(const T&) { return *this; }
  template <class T> xml_oarchive& operator>>(T&) { return *this; }
  template <class T> void save_binary(const T&, std::size_t) {}
  void close() {}
};
}}  // namespace boost::archive
