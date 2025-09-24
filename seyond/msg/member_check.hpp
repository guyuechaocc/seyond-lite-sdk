/*
 *  Copyright (C) 2025 Seyond Inc.
 *
 *  License: Apache License
 *
 *  $Id$
 */

#pragma once

#include <type_traits>
#include <cstdint>

#define DEFINE_MEMBER_CHECKER(member)                                                                                  \
  template <typename T, typename V = bool>                                                                             \
  struct has_##member : std::false_type                                                                                \
  {                                                                                                                    \
  };                                                                                                                   \
  template <typename T>                                                                                                \
  struct has_##member<                                                                                                 \
      T, typename std::enable_if<!std::is_same<decltype(std::declval<T>().member), void>::value, bool>::type>          \
      : std::true_type                                                                                                 \
  {                                                                                                                    \
  };

#define SEYOND_HAS_MEMBER(C, member) has_##member<C>::value
DEFINE_MEMBER_CHECKER(x)
DEFINE_MEMBER_CHECKER(y)
DEFINE_MEMBER_CHECKER(z)
DEFINE_MEMBER_CHECKER(h_angle)
DEFINE_MEMBER_CHECKER(v_angle)
DEFINE_MEMBER_CHECKER(intensity)
DEFINE_MEMBER_CHECKER(ring)
DEFINE_MEMBER_CHECKER(timestamp)
DEFINE_MEMBER_CHECKER(radius)
DEFINE_MEMBER_CHECKER(scan_id)
DEFINE_MEMBER_CHECKER(scan_idx)
DEFINE_MEMBER_CHECKER(facet)
DEFINE_MEMBER_CHECKER(channel)
DEFINE_MEMBER_CHECKER(in_roi)
DEFINE_MEMBER_CHECKER(elongation)
DEFINE_MEMBER_CHECKER(is_2nd_return)
DEFINE_MEMBER_CHECKER(multi_return)
DEFINE_MEMBER_CHECKER(confidence_level)


template <typename T_Point>
inline typename std::enable_if<!SEYOND_HAS_MEMBER(T_Point, x)>::type setX(T_Point& point, const float& value) {
}

template <typename T_Point>
inline typename std::enable_if<SEYOND_HAS_MEMBER(T_Point, x)>::type setX(T_Point& point, const float& value) {
  point.x = value;
}

template <typename T_Point>
inline typename std::enable_if<!SEYOND_HAS_MEMBER(T_Point, y)>::type setY(T_Point& point, const float& value) {
}

template <typename T_Point>
inline typename std::enable_if<SEYOND_HAS_MEMBER(T_Point, y)>::type setY(T_Point& point, const float& value) {
  point.y = value;
}

template <typename T_Point>
inline typename std::enable_if<!SEYOND_HAS_MEMBER(T_Point, z)>::type setZ(T_Point& point, const float& value) {
}

template <typename T_Point>
inline typename std::enable_if<SEYOND_HAS_MEMBER(T_Point, z)>::type setZ(T_Point& point, const float& value) {
  point.z = value;
}

template <typename T_Point>
inline typename std::enable_if<!SEYOND_HAS_MEMBER(T_Point, h_angle)>::type setHAngle(T_Point& point,
                                                                                      const float& value) {
}
template <typename T_Point>
inline typename std::enable_if<SEYOND_HAS_MEMBER(T_Point, h_angle)>::type setHAngle(T_Point& point,
                                                                                     const float& value) {
  point.h_angle = value;
}

template <typename T_Point>
inline typename std::enable_if<!SEYOND_HAS_MEMBER(T_Point, v_angle)>::type setVAngle(T_Point& point,
                                                                                      const float& value) {
}

template <typename T_Point>
inline typename std::enable_if<SEYOND_HAS_MEMBER(T_Point, v_angle)>::type setVAngle(T_Point& point,
                                                                                     const float& value) {
  point.v_angle = value;
}

template <typename T_Point>
inline typename std::enable_if<!SEYOND_HAS_MEMBER(T_Point, intensity)>::type setIntensity(T_Point& point,
                                                                                      const uint16_t& value) {
}

template <typename T_Point>
inline typename std::enable_if<SEYOND_HAS_MEMBER(T_Point, intensity)>::type setIntensity(T_Point& point,
                                                                                     const uint16_t& value) {
  point.intensity = value;
}

template <typename T_Point>
inline typename std::enable_if<!SEYOND_HAS_MEMBER(T_Point, ring)>::type setRing(T_Point& point, const uint16_t& value) {
}

template <typename T_Point>
inline typename std::enable_if<SEYOND_HAS_MEMBER(T_Point, ring)>::type setRing(T_Point& point, const uint16_t& value) {
  point.ring = value;
}

template <typename T_Point>
inline typename std::enable_if<!SEYOND_HAS_MEMBER(T_Point, timestamp)>::type setTimestamp(T_Point& point,
                                                                                      const double& value) {
}

template <typename T_Point>
inline typename std::enable_if<SEYOND_HAS_MEMBER(T_Point, timestamp)>::type setTimestamp(T_Point& point,
                                                                                     const double& value) {
  point.timestamp = value;
}

template <typename T_Point>
inline typename std::enable_if<!SEYOND_HAS_MEMBER(T_Point, radius)>::type setRadius(T_Point& point,
                                                                                      const float& value) {
}

template <typename T_Point>
inline typename std::enable_if<SEYOND_HAS_MEMBER(T_Point, radius)>::type setRadius(T_Point& point,
                                                                                     const float& value) {
  point.radius = value;
}

template <typename T_Point>
inline typename std::enable_if<!SEYOND_HAS_MEMBER(T_Point, scan_id)>::type setScanId(T_Point& point,
                                                                                       const uint16_t& value) {
}
template <typename T_Point>
inline typename std::enable_if<SEYOND_HAS_MEMBER(T_Point, scan_id)>::type setScanId(T_Point& point,
                                                                                        const uint16_t& value) {
  point.scan_id = value;
}

template <typename T_Point>
inline typename std::enable_if<!SEYOND_HAS_MEMBER(T_Point, scan_idx)>::type setScanIdx(T_Point& point,
                                                                                       const uint16_t& value) {
}

template <typename T_Point>
inline typename std::enable_if<SEYOND_HAS_MEMBER(T_Point, scan_idx)>::type setScanIdx(T_Point& point,
                                                                                        const uint16_t& value) {
  point.scan_idx = value;
}

template <typename T_Point>
inline typename std::enable_if<!SEYOND_HAS_MEMBER(T_Point, facet)>::type setFacet(T_Point& point,
                                                                                       const uint16_t& value) {
}

template <typename T_Point>
inline typename std::enable_if<SEYOND_HAS_MEMBER(T_Point, facet)>::type setFacet(T_Point& point,
                                                                                        const uint16_t& value) {
  point.facet = value;
}

template <typename T_Point>
inline typename std::enable_if<!SEYOND_HAS_MEMBER(T_Point, channel)>::type setChannel(T_Point& point,
                                                                                      const uint8_t& value) {
}

template <typename T_Point>
inline typename std::enable_if<SEYOND_HAS_MEMBER(T_Point, channel)>::type setChannel(T_Point& point,
                                                                                     const uint8_t& value) {
  point.channel = value;
}

template <typename T_Point>
inline typename std::enable_if<!SEYOND_HAS_MEMBER(T_Point, in_roi)>::type setInRoi(T_Point& point,
                                                                                   const uint8_t& value) {
}

template <typename T_Point>
inline typename std::enable_if<SEYOND_HAS_MEMBER(T_Point, in_roi)>::type setInRoi(T_Point& point,
                                                                                  const uint8_t& value) {
  point.in_roi = value;
}

template <typename T_Point>
inline typename std::enable_if<!SEYOND_HAS_MEMBER(T_Point, elongation)>::type setElongation(T_Point& point,
                                                                                            const uint8_t& value) {
}

template <typename T_Point>
inline typename std::enable_if<SEYOND_HAS_MEMBER(T_Point, elongation)>::type setElongation(T_Point& point,
                                                                                           const uint8_t& value) {
  point.elongation = value;
}

template <typename T_Point>
inline typename std::enable_if<!SEYOND_HAS_MEMBER(T_Point, is_2nd_return)>::type setIs2ndReturn(T_Point& point,
                                                                                                const uint8_t& value) {
}

template <typename T_Point>
inline typename std::enable_if<SEYOND_HAS_MEMBER(T_Point, is_2nd_return)>::type setIs2ndReturn(T_Point& point,
                                                                                               const uint8_t& value) {
  point.is_2nd_return = value;
}

template <typename T_Point>
inline typename std::enable_if<!SEYOND_HAS_MEMBER(T_Point, multi_return)>::type setMultiReturn(T_Point& point,
                                                                                               const uint16_t& value) {
}
template <typename T_Point>
inline typename std::enable_if<SEYOND_HAS_MEMBER(T_Point, multi_return)>::type setMultiReturn(T_Point& point,
                                                                                              const uint16_t& value) {
  point.multi_return = value;
}

template <typename T_Point>
inline typename std::enable_if<!SEYOND_HAS_MEMBER(T_Point, confidence_level)>::type setConfidenceLevel(
    T_Point& point, const uint16_t& value) {
}

template <typename T_Point>
inline typename std::enable_if<SEYOND_HAS_MEMBER(T_Point, confidence_level)>::type setConfidenceLevel(
    T_Point& point, const uint16_t& value) {
  point.confidence_level = value;
}
