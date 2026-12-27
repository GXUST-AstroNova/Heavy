#include "Application.h"
#include "fdcan.h"
#include "hfdcan_bsp.h"
#include "vofa.h"
#include "dm_models.hpp"
#include "m3508.hpp"
#include "pid.hpp"
#include "referee_service.hpp"

namespace Application {
    vofa DebugUart(&huart1);
    uint32_t loop_count = 0;
}

void Application_Init() {
    //can总线初始化
    can_bus::start(&hfdcan1);
    can_bus::start(&hfdcan2);
    can_bus::start(&hfdcan3);

}

void Application_Loop() {
    if(Application::loop_count<5000){
        
    }else if(Application::loop_count==5000){

    }
}

void Application_Timer_Callback(TIM_HandleTypeDef *htim) {
    (void)htim;
    if(htim->Instance == TIM7) {
        //1khz
        if(Application::loop_count < 5000) {
            Application::loop_count++;
        }
    }
}
