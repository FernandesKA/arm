#include <stdint.h>
#include <stdio.h>

#include "servo_logic.h"

static int failures = 0;

#define CHECK(cond)                                                          \
  do                                                                         \
  {                                                                          \
    if (!(cond))                                                             \
    {                                                                        \
      fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);        \
      failures++;                                                            \
    }                                                                        \
  } while (0)

static void test_crc16(void)
{
  static const uint8_t vector[] = "123456789";
  uint16_t crc = 0xFFFFU;

  CHECK(Servo_LogicCrc16(vector, 9U) == 0x29B1U);
  for (uint16_t i = 0U; i < 9U; i++)
  {
    crc = Servo_LogicCrc16Update(crc, vector[i]);
  }
  CHECK(crc == 0x29B1U);
  CHECK(Servo_LogicCrc16(NULL, 0U) == 0xFFFFU);
}

static void test_calibration_mapping(void)
{
  CHECK(Servo_LogicLogicalToRaw(0U, 10U, 90U, 170U) == 10U);
  CHECK(Servo_LogicLogicalToRaw(90U, 10U, 90U, 170U) == 90U);
  CHECK(Servo_LogicLogicalToRaw(180U, 10U, 90U, 170U) == 170U);
  CHECK(Servo_LogicLogicalToRaw(45U, 10U, 90U, 170U) == 50U);
  CHECK(Servo_LogicLogicalToRaw(135U, 10U, 90U, 170U) == 130U);

  CHECK(Servo_LogicRawToLogical(5U, 10U, 90U, 170U) == 0U);
  CHECK(Servo_LogicRawToLogical(10U, 10U, 90U, 170U) == 0U);
  CHECK(Servo_LogicRawToLogical(90U, 10U, 90U, 170U) == 90U);
  CHECK(Servo_LogicRawToLogical(175U, 10U, 90U, 170U) == 180U);
  CHECK(Servo_LogicRawToLogical(50U, 10U, 90U, 170U) == 45U);

  /* Degenerate spans must not divide by zero. */
  CHECK(Servo_LogicRawToLogical(90U, 90U, 90U, 90U) == 0U);
  CHECK(Servo_LogicRawToLogical(0U, 0U, 0U, 180U) == 0U);
}

static void test_stepper_angle_conversion(void)
{
  CHECK(Servo_LogicMilliDegToSteps(360000, 4096U) == 4096);
  CHECK(Servo_LogicMilliDegToSteps(90000, 4096U) == 1024);
  CHECK(Servo_LogicMilliDegToSteps(-90000, 4096U) == -1024);
  CHECK(Servo_LogicMilliDegToSteps(0, 4096U) == 0);
  CHECK(Servo_LogicMilliDegToSteps(100000, 4096U) == 1138);

  CHECK(Servo_LogicStepsToMilliDeg(4096, 4096U) == 360000);
  CHECK(Servo_LogicStepsToMilliDeg(1024, 4096U) == 90000);
  CHECK(Servo_LogicStepsToMilliDeg(-1024, 4096U) == -90000);
  CHECK(Servo_LogicStepsToMilliDeg(1, 4096U) == 88);
  CHECK(Servo_LogicStepsToMilliDeg(0, 4096U) == 0);

  for (int32_t deg = -720; deg <= 720; deg += 45)
  {
    int32_t mdeg = deg * 1000;
    int32_t steps = Servo_LogicMilliDegToSteps(mdeg, 4096U);
    int32_t back = Servo_LogicStepsToMilliDeg(steps, 4096U);
    CHECK(back > mdeg - 100 && back < mdeg + 100);
  }

  CHECK(Servo_LogicMilliDegToSteps(90000, 0U) == 0);
  CHECK(Servo_LogicStepsToMilliDeg(100, 0U) == 0);

  /* Custom steps-per-rev (e.g. 2048 half-steps/rev motor). */
  CHECK(Servo_LogicMilliDegToSteps(180000, 2048U) == 1024);
  CHECK(Servo_LogicStepsToMilliDeg(1024, 2048U) == 180000);
  CHECK(Servo_LogicMilliDegToSteps(-360000, 2048U) == -2048);
}

static void test_s_curve_profile(void)
{
  ServoProfile profile;
  const float p0 = 10.0f;
  const float p1 = 100.0f;
  float pos = p0;
  float vel = 0.0f;
  float acc = 0.0f;
  float max_pos = p0;
  float max_vel = 0.0f;
  float mid_pos = 0.0f;
  int steps = 0;
  const float dt = 0.001f;

  Servo_LogicProfilePlan(&profile, p0, 0.0f, 0.0f, p1, 200.0f, 1333.333f, 26666.67f);
  CHECK(profile.active == 1U);
  while (Servo_LogicProfileStep(&profile, dt, &pos, &vel, &acc) != 0U)
  {
    steps++;
    if (pos > max_pos) { max_pos = pos; }
    if (vel > max_vel) { max_vel = vel; }
    if (steps == (int)(profile.T / dt / 2.0f)) { mid_pos = pos; }
    CHECK(steps < 5000);
  }
  CHECK(pos >= p1 - 0.01f && pos <= p1 + 0.01f);
  CHECK(max_pos <= p1 + 0.05f);
  CHECK(max_vel <= 200.0f);
  CHECK(mid_pos > (p0 + p1) * 0.48f && mid_pos < (p0 + p1) * 0.52f);

  /* Retarget from mid-move: profile stays finite and continuous in position. */
  Servo_LogicProfilePlan(&profile, 50.0f, 120.0f, 0.0f, 20.0f, 200.0f, 1333.333f, 26666.67f);
  pos = 50.0f;
  while (Servo_LogicProfileStep(&profile, dt, &pos, &vel, &acc) != 0U)
  {
  }
  CHECK(profile.active == 0U);
}

static void test_stepper_profile(void)
{
  StepperProfile profile = {0.0f, 0.0f};
  int32_t pos = 0;
  const int32_t target = 256;
  const float vmax = 1.0f / 3.0f;
  const float accel = vmax / 120.0f;
  int ticks = 0;
  int32_t max_pos = 0;

  while (pos != target && ticks < 5000)
  {
    int8_t delta = Servo_LogicStepperStep(&profile, target - pos, vmax, accel);
    pos += delta;
    if (pos > max_pos) { max_pos = pos; }
    CHECK(profile.vel_steps_ms <= vmax + 1e-6f);
    CHECK(profile.vel_steps_ms >= -1e-6f);
    ticks++;
  }
  CHECK(pos == target);
  CHECK(max_pos <= target);
  CHECK(ticks > 768 && ticks < 1200);

  /* Reverse direction must be symmetric in step count and never overshoot. */
  StepperProfile rev = {0.0f, 0.0f};
  int32_t rpos = 0;
  const int32_t rtarget = -256;
  int rticks = 0;
  while (rpos != rtarget && rticks < 5000)
  {
    int8_t delta = Servo_LogicStepperStep(&rev, rtarget - rpos, vmax, accel);
    rpos += delta;
    CHECK(rpos >= rtarget);
    rticks++;
  }
  CHECK(rpos == rtarget);
  CHECK(rticks == ticks);

  /* Single-step move still completes. */
  StepperProfile one = {0.0f, 0.0f};
  int32_t opos = 0;
  int oticks = 0;
  while (opos != 1 && oticks < 1000)
  {
    opos += Servo_LogicStepperStep(&one, 1 - opos, vmax, accel);
    oticks++;
  }
  CHECK(opos == 1);
  CHECK(oticks < 1000);
}

int main(void)
{
  test_crc16();
  test_calibration_mapping();
  test_stepper_angle_conversion();
  test_s_curve_profile();
  test_stepper_profile();

  if (failures != 0)
  {
    fprintf(stderr, "%d test(s) failed\n", failures);
    return 1;
  }
  printf("test_servo_logic: all tests passed\n");
  return 0;
}
