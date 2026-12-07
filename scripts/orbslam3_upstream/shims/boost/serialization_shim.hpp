// Stand-in for the parts of Boost.Serialization that ORB-SLAM3's headers mention.
// ORB-SLAM3 uses Boost only to save and load its map (atlas) to a file. That feature is
// left out of this build, so the serialize() templates are never instantiated and all that
// is needed is for their declarations to parse.
#pragma once
#include <cstddef>

namespace boost {
namespace serialization {

class access {};

template <class Base, class Derived>
Base& base_object(Derived& d) { return d; }

template <class T>
struct array_wrapper {};

template <class T>
array_wrapper<T> make_array(T*, std::size_t) { return array_wrapper<T>(); }

template <class Archive, class T>
void split_free(Archive&, T&, const unsigned int) {}

template <class Archive, class T>
void split_member(Archive&, T&, const unsigned int) {}

}  // namespace serialization
}  // namespace boost

#define BOOST_SERIALIZATION_SPLIT_FREE(T)
#define BOOST_SERIALIZATION_SPLIT_MEMBER()
#define BOOST_SERIALIZATION_NVP(x) x
#define BOOST_SERIALIZATION_ASSUME_ABSTRACT(T)
#define BOOST_CLASS_EXPORT_KEY(T)
#define BOOST_CLASS_EXPORT_IMPLEMENT(T)
#define BOOST_CLASS_EXPORT_GUID(T, name)
