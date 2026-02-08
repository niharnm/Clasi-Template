#pragma once

// User configuration lives here. Edit only this file to get started.

namespace clasi_config {

enum class Profile {
  kBeginner,
  kAdvanced
};

// Template profile
constexpr Profile kProfile = Profile::kBeginner;

enum class DriveType {
  kTank,
  kArcade,
  kHolonomic
};

// Drivetrain selection
constexpr DriveType kDriveType = DriveType::kTank;

// Motor ports (V5 ports 1-21)
constexpr int kLeftFrontPort = 1;
constexpr int kLeftBackPort = 2;
constexpr int kRightFrontPort = 9;
constexpr int kRightBackPort = 10;

// Optional holonomic center/strafe motors
constexpr int kHoloLeftPort = 3;
constexpr int kHoloRightPort = 8;

// Motor reversals
constexpr bool kLeftReversed = false;
constexpr bool kRightReversed = true;
constexpr bool kHoloLeftReversed = false;
constexpr bool kHoloRightReversed = true;

// Physical dimensions
constexpr double kWheelDiameterIn = 3.25;
constexpr double kTrackWidthIn = 12.5;   // distance between left and right wheel contact patches
constexpr double kWheelBaseIn = 12.0;    // front-back wheelbase, used for holonomic

// Gear ratio (wheel rotations per motor rotation)
constexpr double kDriveGearRatio = 1.0;

// Inertial
constexpr bool kUseImu = true;
constexpr int kImuPort = 11;

// Tracking wheels (rotation sensors)
constexpr bool kUseTrackingWheels = true;
constexpr int kLeftTrackingPort = 4;
constexpr int kRightTrackingPort = 5;
constexpr int kBackTrackingPort = 6;

constexpr double kTrackingWheelDiameterIn = 2.75;
constexpr double kLeftTrackingOffsetIn = 6.0;   // lateral offset from center
constexpr double kRightTrackingOffsetIn = 6.0;
constexpr double kBackTrackingOffsetIn = 5.5;   // forward offset from center

// Odometry update rate
constexpr int kOdomUpdateMs = 10;

// PID defaults
constexpr double kDriveKp = 0.9;
constexpr double kDriveKi = 0.0;
constexpr double kDriveKd = 4.5;

constexpr double kTurnKp = 2.0;
constexpr double kTurnKi = 0.0;
constexpr double kTurnKd = 12.0;

// Motion limits
constexpr double kMaxDrivePct = 80.0;  // percent
constexpr double kMaxTurnPct = 70.0;

// Motion safety
constexpr bool kEnableTimeouts = true;
constexpr int kDriveTimeoutBaseMs = 1500;
constexpr int kDriveTimeoutPerInMs = 40;
constexpr int kTurnTimeoutBaseMs = 1200;
constexpr int kTurnTimeoutPerDegMs = 8;
constexpr int kPoseTimeoutBaseMs = 1800;
constexpr int kPoseTimeoutPerInMs = 50;
constexpr int kStallWindowMs = 300;
constexpr double kStallMinDeltaIn = 0.1;

// Driver input shaping (percent inputs from -100 to 100)
constexpr bool kEnableInputCurve = true;
constexpr double kDriveDeadzonePct = 5.0;
constexpr double kDriveExpo = 1.6;  // 1.0 = linear, >1 softens center
constexpr double kTurnDeadzonePct = 5.0;
constexpr double kTurnExpo = 1.6;
constexpr double kMinOutputPct = 3.0;  // minimum output once outside deadzone

// Path settings
constexpr double kLookaheadIn = 10.0;
constexpr double kPathMaxPct = 60.0;

// Advanced features
constexpr bool kEnablePurePursuit = (kProfile == Profile::kAdvanced);
constexpr bool kEnableBoomerang = (kProfile == Profile::kAdvanced);
constexpr bool kEnableTuner = (kProfile == Profile::kAdvanced);

}  // namespace clasi_config
