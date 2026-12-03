#pragma once

#include <array>

namespace wql {
// Public robot contact order is FR, FL, RR, RL. OCS2 contact modes use
// LF, RF, LH, RH, independently of the URDF joint order.
template <class T>
constexpr std::array<T, 4> contactsFromOcs2(const std::array<T, 4>& native) {
    return {native[1], native[0], native[3], native[2]};
}

template <class T>
constexpr std::array<T, 4> contactsToOcs2(const std::array<T, 4>& canonical) {
    return {canonical[1], canonical[0], canonical[3], canonical[2]};
}
}  // namespace wql
