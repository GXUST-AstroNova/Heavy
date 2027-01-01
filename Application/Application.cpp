#include "Application.h"

#include "ChassisApp.h"
#include "fdcan.h"
#include "hfdcan_bsp.h"



void Application_Init() {
    if (!can_bus::start(&hfdcan1) || !can_bus::start(&hfdcan2) || !ChassisApp::Init()){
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
