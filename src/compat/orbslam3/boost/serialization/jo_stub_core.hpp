#pragma once
// Common definitions for the Boost.Serialization stub headers.
#include <cstddef>
namespace boost {
namespace serialization {
struct access {
  template <class Archive, class T> static void serialize(Archive&, T&, unsigned int) {}
};
template <class T, std::size_t N> T* make_array(T (&array)[N]) { return array; }
/// Lvalue wrapper used by make_array(pointer, size).
template <class T> struct array_wrapper {
  T* data = nullptr;
  std::size_t count = 0;
};
template <class T> array_wrapper<T>& make_array(T* data, std::size_t count) {
  static array_wrapper<T> wrapper;
  wrapper.data = data;
  wrapper.count = count;
  return wrapper;
}
/// Cast a derived object to its base type for serialization.
template <class Base, class Derived> Base& base_object(Derived& derived) {
  return static_cast<Base&>(derived);
}
template <class Archive, class T> void serialize(Archive&, T&, unsigned int) {}
}  // namespace serialization
namespace archive { namespace detail { struct nvp {}; } }
}  // namespace boost
