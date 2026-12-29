#include <gtest/gtest.h>

#include "courier_core/personal_space.hpp"

using courier_core::Person;
using courier_core::personal_space;
using courier_core::reach;

TEST(PersonalSpace, IsRoundWhenStanding)
{
  const Person person{1, {2, 3}, {0, 0}};
  EXPECT_DOUBLE_EQ(personal_space(person, {2, 3}), 1);
  EXPECT_NEAR(personal_space(person, {2.5, 3}), personal_space(person, {2, 2.5}), 1e-9);
}

TEST(PersonalSpace, IsLongerWhereThePersonGoes)
{
  const Person person{1, {0, 0}, {0, 1}};
  EXPECT_GT(personal_space(person, {0, 3}), 0.7);
  EXPECT_LT(personal_space(person, {0, 7}), 0.1);
  EXPECT_LT(personal_space(person, {0, -1.8}), 0.01);
  EXPECT_NEAR(personal_space(person, {0.6, 0}), personal_space(person, {-0.6, 0}), 1e-9);
}

TEST(PersonalSpace, FadesWithinItsReach)
{
  const Person person{1, {0, 0}, {1.2, 0}};
  EXPECT_LT(personal_space(person, {reach(person), 0}), 0.02);
}
