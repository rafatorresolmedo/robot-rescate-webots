/**
 * @file    proyecto_final.cpp
 * @brief   Controlador final
 */

#include "MyRobot.h"

int main(int argc, char **argv)
{
    MyRobot *mi_robot = new MyRobot();
    mi_robot->run();
    delete mi_robot;
    return 0;
}
