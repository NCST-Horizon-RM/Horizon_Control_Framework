//
// Created by lemon on 2026/12/21.
//

#include "test.h"

Test_Number test_number = {0};

void Test_f()
{
    test_number.Motor_Number.test_output = 10000;
    AK_Motor_IQ_Send(&hfdcan1 ,0x102 ,test_number.Motor_Number.test_output);
}
