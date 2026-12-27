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

int main(void)
{
  test_crc16();
  test_calibration_mapping();
  test_stepper_angle_conversion();

  if (failures != 0)
  {
    fprintf(stderr, "%d test(s) failed\n", failures);
    return 1;
  }
  printf("test_servo_logic: all tests passed\n");
  return 0;
}
