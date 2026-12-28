#include <gtest/gtest.h>

#include "racer_core/keyboard_drive.hpp"

using racer_core::KeyboardDrive;

TEST(KeyboardDrive, StandsStillUntilAKeyIsPressed)
{
  const KeyboardDrive drive;
  EXPECT_DOUBLE_EQ(drive.command(0.0).linear, 0.0);
  EXPECT_DOUBLE_EQ(drive.command(0.0).angular, 0.0);
}

TEST(KeyboardDrive, KeepsSpeedAfterTheKeyIsReleased)
{
  KeyboardDrive drive;
  drive.press('w', 0.0);
  drive.press('W', 0.1);
  EXPECT_NEAR(drive.command(60.0).linear, 0.4, 1e-9);
}

TEST(KeyboardDrive, NeverExceedsMaxSpeedInEitherDirection)
{
  KeyboardDrive drive;
  for (int i = 0; i < 50; ++i) {drive.press('w', 0.0);}
  EXPECT_DOUBLE_EQ(drive.command(0.0).linear, 3.0);
  for (int i = 0; i < 50; ++i) {drive.press('s', 0.0);}
  EXPECT_DOUBLE_EQ(drive.command(0.0).linear, -3.0);
}

TEST(KeyboardDrive, SteersOnlyWhileTheKeyRepeats)
{
  KeyboardDrive drive;
  drive.press('a', 1.0);
  EXPECT_GT(drive.command(1.4).angular, 0.0);
  EXPECT_DOUBLE_EQ(drive.command(1.6).angular, 0.0);
  drive.press('d', 2.0);
  EXPECT_LT(drive.command(2.1).angular, 0.0);
}

TEST(KeyboardDrive, SpaceStopsEverything)
{
  KeyboardDrive drive;
  drive.press('w', 0.0);
  drive.press('a', 0.0);
  drive.press(' ', 0.1);
  EXPECT_DOUBLE_EQ(drive.command(0.1).linear, 0.0);
  EXPECT_DOUBLE_EQ(drive.command(0.1).angular, 0.0);
}

TEST(KeyboardDrive, ReportsUnusedKeys)
{
  KeyboardDrive drive;
  EXPECT_FALSE(drive.press('x', 0.0));
}
