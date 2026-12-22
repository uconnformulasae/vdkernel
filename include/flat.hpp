#pragma once
#include <array>
#include <bit>
#include <concepts>
#include <cstddef>
#include <type_traits>
#include <utility>
#include "Eigen/Core"

// marker so that state vectors and derivative vectors don't get mixed up
enum class Kind { State, Derivative };

// converts to float and nothing else, used for ensuring all struct fields are float
// when flattening them into a vector
struct FloatProbe {
    template <std::same_as<float> T>
    operator T() const;
};

// true if all float sized slots in S (including nested slots) are floats
// i.e. they can be initialized by FloatProbe
template <class S, std::size_t... I>
consteval bool all_floats(std::index_sequence<I...>) {
    return requires { S{(void(I), FloatProbe{})...}; };
}

// throws a descriptive compile error if S can't be flattened
template <class S>
struct FlatLayout {
    static_assert(
        std::is_aggregate_v<S>,
        "flat state: must be a plain struct (no constructors, private members or virtual functions)"
    );
    static_assert(
        std::is_trivially_copyable_v<S>,
        "flat state: must be trivially copyable (no std::vector, std::string, etc.)"
    );
    static_assert(
        sizeof(S) % sizeof(float) == 0 && all_floats<S>(std::make_index_sequence<sizeof(S) / sizeof(float)>{}),
        "flat state: every field must be a float or a struct/array of floats (no int, bool, double, enum or empty struct)"
    );

    static constexpr int size = sizeof(S) / sizeof(float);
};

template <class S>
inline constexpr int flat_size = FlatLayout<S>::size;

template <class S>
using Flat = Eigen::Vector<float, flat_size<S>>;

// copy a (nested) struct of floats into a flat vector
// indices are in declaration order
template <class S>
Flat<S> flatten(const S& s) {
    auto values = std::bit_cast<std::array<float, flat_size<S>>>(s);
    return Eigen::Map<const Flat<S>>(values.data());
}

// inverse of flatten
template <class S>
S unflatten(const Flat<S>& vec) {
    std::array<float, flat_size<S>> values;
    Eigen::Map<Flat<S>>(values.data()) = vec;
    return std::bit_cast<S>(values);
}