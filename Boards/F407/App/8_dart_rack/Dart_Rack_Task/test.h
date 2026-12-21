//
// Created by lemon on 2026/12/21.
//

#ifndef HORIZON_CONTROL_FRAMEWORK_TEST_H
#define HORIZON_CONTROL_FRAMEWORK_TEST_H

#include <stdint.h>
#include <math.h>

#include "Classic_Control.h"
#include "cmsis_os.h"
#include "Robot_Config.h"
#include "serial_servo.h"
#include "System_State.h"
#include "Robot_Cmd.h"

typedef struct
{
    //电机参数
    struct
    {
        float test_output;
    }Motor_Number;
}Test_Number;

void Test_f();

#endif //HORIZON_CONTROL_FRAMEWORK_TEST_H
