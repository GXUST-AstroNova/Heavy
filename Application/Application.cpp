#include "Application.h"

#include "ChassisApp.h"
#include "fdcan.h"
#include "hfdcan_bsp.h"



void Application_Init() {
    // FDCAN3 预留给另一块控制板：经典 CAN，1 Mbps，标准 11 位帧。
    if (!can_bus::start(&hfdcan1) || !can_bus::start(&hfdcan2) ||
        !can_bus::start(&hfdcan3) || !ChassisApp::Init()) {
        Error_Handler();
    }
}

void Application_Loop() {
    ChassisApp::Loop();

}

void Application_Timer_Callback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM7){
        ChassisApp::Tick();
    }

}
