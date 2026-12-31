/**
 ********************************************************************************************************
 *                                               示例代码
 *                                             EXAMPLE  CODE
 *
 *                      (c) Copyright 2024; SaiShu.Lcc.; Leo; https://bjsstech.com
 *                                   版权所属[SASU-北京赛曙科技有限公司]
 *
 *            The code is for internal use only, not for commercial transactions(开源学习,请勿商用).
 *            The code ADAPTS the corresponding hardware circuit board(代码适配百度Edgeboard-智能汽车赛事版),
 *            The specific details consult the professional(欢迎联系我们,代码持续更正，敬请关注相关开源渠道).
 *********************************************************************************************************
 * @file motion.cpp
 * @author Leo
 * @brief 运动控制器：PD姿态控制||速度控制
 * @version 0.1
 * @date 2023-12-26
 *
 * @copyright Copyright (c) 2023
 *
 */

#include <fstream>
#include <iostream>
#include <cmath>
#include "../include/common.hpp"
#include "../include/json.hpp"
// #include "controlcenter.cpp"

using namespace std;
using namespace cv;

/**
 * @brief 运动控制器
 *
 */
class Motion
{

public:
/************************************************
函数名：loadParams
功  能：参数加载（在主函数中调用）
参  数：void
返回值：void
************************************************/
    void loadParams()
    {
        string jsonPath = "../src/config/config.json";
        std::ifstream config_is(jsonPath);
        if (!config_is.good())
        {
            std::cout << "Error: Params file path:[" << jsonPath
                      << "] not find .\n";
            exit(-1);
        }

        nlohmann::json js_value;
        config_is >> js_value;

        try
        {
            params = js_value.get<Params>();
        }
        catch (const nlohmann::detail::exception &e)
        {
            std::cerr << "Json Params Parse failed :" << e.what() << '\n';
            exit(-1);
        }
      motorSpeed = params.base_speed;
      cout<<" |  base_speed: "<<params.base_speed<<endl;

    }

/************************************************
结构体名：struct Params
功  能：各种参数（用于控制及场景使能）
参  数：params
返回值：void
************************************************/
    struct Params
    {
        float base_speed = 1.7;
        float straight_speed = 2.0;
        bool crossEnable = true;                          // 十字使能
        bool ringEnable = true;                           // 环岛使能
        bool debug = false;                               // 调试模式使能
        bool bridgeEnable = true;                         // 坡道区使能
        bool chargeEnable = true;                         // 充电区使能
        bool caterEnable = true;                          // 餐饮区使能
        bool laybyEnable = true;                          // 临时停车区使能
        bool parkingEnable = true;                        // 斑马线使能
        bool obstacleEnable = true;                       // 障碍区使能
        bool saveImg = false;                             // 存图
        bool show_image = false;                          // 图传
        float score = 0.5;                                // AI检测置信度
        float speedDown = 0.8;                            // 低速慢行
        float speedbridge = 1.9;                          // 坡道速度
        float speedobstacle = 1.7;                        // 障碍区速度
        float speedcharge = 1.3;                          // 充电区速度
        float speedcater  = 1.7;                           // 餐饮区速度
        float speedlaby   = 1.3;                           // 临时停车区速度
        float speedring   = 1.7;                          // 环岛速度
        string model = "../res/model/yolov3_mobilenet_v1"; // 模型路径
        string video = "../res/samples/demo/samples.mp4";        // 视频路径

        NLOHMANN_DEFINE_TYPE_INTRUSIVE(Params,base_speed,straight_speed,crossEnable,ringEnable,debug,bridgeEnable,chargeEnable,caterEnable,laybyEnable,parkingEnable,obstacleEnable,saveImg,show_image,score,speedDown,speedbridge,speedobstacle,speedcharge,speedcater,speedlaby,speedring,model,video); // 添加构造函数
    };

    Params params;
    float motorSpeed = 1.5;          // 发送给电机的速度
/************************************************
函数名：SpeedController_Scene
功  能：根据场景来控制速度
返回值：void
************************************************/
    void SpeedController_Scene()
    {
      if(my_equal(track_info.maintype,"base"))
      {
        motorSpeed = params.base_speed;
        if(straight_speedup)
        {
          straight_speedup = false;
          motorSpeed = params.straight_speed;
        }
      }
      else if(my_equal(track_info.maintype,"charge"))
      {
        motorSpeed = params.speedcharge;
        if(my_equal(track_info.subtype,"charge finish"))
        {
          motorSpeed = params.base_speed;
        }
      }
      else if(my_equal(track_info.maintype,"laby"))
      {
        motorSpeed = params.speedlaby;
      }
      else if(my_equal(track_info.maintype,"bridge"))
      {
        motorSpeed = params.speedbridge;
      }
      else if(my_equal(track_info.maintype,"obstacle"))
      {
        motorSpeed = params.speedobstacle;
      }
      else if(my_equal(track_info.maintype,"cater"))
      {
        motorSpeed = params.speedcater;
      }
      else if(my_equal(track_info.maintype,"Left Ring")||my_equal(track_info.maintype,"Right Ring"))
      {
        motorSpeed = params.speedring;
      }
    }
};
