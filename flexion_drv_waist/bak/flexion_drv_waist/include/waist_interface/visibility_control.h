#ifndef EYOU_INTERFACE__VISIBILITY_CONTROL_H_
#define EYOU_INTERFACE__VISIBILITY_CONTROL_H_

// This logic was borrowed (then namespaced) from the examples on the gcc wiki:
//     https://gcc.gnu.org/wiki/Visibility

#if defined _WIN32 || defined __CYGWIN__
  #ifdef __GNUC__
    #define EYOU_INTERFACE_EXPORT __attribute__ ((dllexport))
    #define EYOU_INTERFACE_IMPORT __attribute__ ((dllimport))
  #else
    #define EYOU_INTERFACE_EXPORT __declspec(dllexport)
    #define EYOU_INTERFACE_IMPORT __declspec(dllimport)
  #endif
  #ifdef EYOU_INTERFACE_BUILDING_LIBRARY
    #define EYOU_INTERFACE_PUBLIC EYOU_INTERFACE_EXPORT
  #else
    #define EYOU_INTERFACE_PUBLIC EYOU_INTERFACE_IMPORT
  #endif
  #define EYOU_INTERFACE_PUBLIC_TYPE EYOU_INTERFACE_PUBLIC
  #define EYOU_INTERFACE_LOCAL
#else
  #define EYOU_INTERFACE_EXPORT __attribute__ ((visibility("default")))
  #define EYOU_INTERFACE_IMPORT
  #if __GNUC__ >= 4
    #define EYOU_INTERFACE_PUBLIC __attribute__ ((visibility("default")))
    #define EYOU_INTERFACE_LOCAL  __attribute__ ((visibility("hidden")))
  #else
    #define EYOU_INTERFACE_PUBLIC
    #define EYOU_INTERFACE_LOCAL
  #endif
  #define EYOU_INTERFACE_PUBLIC_TYPE
#endif

#endif  // EYOU_INTERFACE__VISIBILITY_CONTROL_H_
