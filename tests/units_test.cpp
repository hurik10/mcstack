#include "mcstack/units.hpp"

#include <gtest/gtest.h>

#include <type_traits>

namespace mcstack {
namespace {

// True if none of the Others converts implicitly to T.
template <typename T, typename... Others>
inline constexpr bool none_convertible_to_v = (!std::is_convertible_v<Others, T> && ...);

// True if T can be built explicitly from a double, costs no extra memory
// and is trivially copyable.
template <typename T>
inline constexpr bool is_strong_type_v =
    std::is_constructible_v<T, double> && sizeof(T) == sizeof(double) &&
    std::is_trivially_copyable_v<T>;

// Each type is a strong type.
static_assert(is_strong_type_v<Position>);
static_assert(is_strong_type_v<Velocity>);
static_assert(is_strong_type_v<Force>);
static_assert(is_strong_type_v<Seconds>);

// Nothing converts implicitly into a unit type: not a double, not another unit.
static_assert(none_convertible_to_v<Position, double, Velocity, Force, Seconds>);
static_assert(none_convertible_to_v<Velocity, double, Position, Force, Seconds>);
static_assert(none_convertible_to_v<Force, double, Position, Velocity, Seconds>);
static_assert(none_convertible_to_v<Seconds, double, Position, Velocity, Force>);

// Usable at compile time.
static_assert(Position{1.5}.value == 1.5);
static_assert(Seconds{0.001}.value == 0.001);

TEST(Units, ConstructionStoresValue) {
  EXPECT_DOUBLE_EQ(Position{1.5}.value, 1.5);
  EXPECT_DOUBLE_EQ(Velocity{-2.0}.value, -2.0);
  EXPECT_DOUBLE_EQ(Force{10.0}.value, 10.0);
  EXPECT_DOUBLE_EQ(Seconds{0.001}.value, 0.001);
}

}  // namespace
}  // namespace mcstack

/*  part checks
Part	Requirement it protects
- is_constructible_v<T, double>	Position{1.0} works, so the types are usable
- sizeof(T) == sizeof(double)	The safety costs no memory
- is_trivially_copyable_v<T>	Passing by value is cheap, relevant for phase 5
- none_convertible_to_v	Position p = 1.0; and mixing Velocity with Position don't compile
- static_assert(Position{1.5}.value == 1.5)	The types work in constexpr
TEST	A run time test, so ctest lists something*/