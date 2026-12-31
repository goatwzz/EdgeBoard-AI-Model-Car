#pragma once
/**
 ********************************************************************************************************
 *                                               示例代码
 *                                             EXAMPLE  CODE
 *
 *                      (c) Copyright 2025; SaiShu.Lcc.; HC; https://bjsstech.com
 *                                   版权所属[SASU-北京赛曙科技有限公司]
 *
 *            The code is for internal use only, not for commercial transactions(开源学习,请勿商用).
 *            The code ADAPTS the corresponding hardware circuit board(代码适配百度Edgeboard-智能汽车赛事版),
 *            The specific details consult the professional(欢迎联系我们,代码持续更正，敬请关注相关开源渠道).
 *********************************************************************************************************
 * @file catering.cpp
 * @author HC (sasu@saishukeji.com)
 * @brief 餐饮区
 * @version 0.1
 * @date 2025/03/03 09:53:17
 * @copyright  :Copyright (c) 2024
 *
 */

#include <fstream>
#include <iostream>
#include <cmath>
#include <opencv2/highgui.hpp>
#include <opencv2/opencv.hpp>
#include "../../include/common.hpp"
#include "../../include/detection.hpp"
#include "../recognition/tracking.cpp"

using namespace cv;
using namespace std;

class Catering
{
private:

    uint16_t counterSession = 0;    // 图像场次计数器
    uint16_t counterRec = 0;        // 汉堡标志检测计数器
    bool burgerLeft = true;         // 汉堡在左侧
    int stopTime = 30;              // 停车时间 50帧
    enum Step
    {
        find_buger = 0, // 找汉堡
        stop,           // 停车
        finish        // 区域结束
    };
    Step step = Step::find_buger; // 场景状态
public:
    bool cater_stopEnable = false;  // 停车使能标志
    bool process(Track *track, vector<PredictResult> predict)
    {
        switch (step)
        {
        case Step::find_buger:   //找汉堡
            for (size_t i = 0; i < predict.size(); i++)
            {
                if (predict[i].type == LABEL_BURGER && predict[i].score > 0.8 && (predict[i].y + predict[i].height) > ROWSIMAGE * 0.1)
                {
                    counterRec++;
                    cout<<"find burger"<<endl;
                    if (predict[i].x < COLSIMAGE / 2)   // 汉堡在左侧
                        burgerLeft = true;
                    else
                        burgerLeft = false;
                    break;
                }
            }
            if (counterRec)
            {
                counterSession++;
                if (counterRec >= 3 && counterSession < 8) //识别到汉堡后7帧图像至少有2帧再次识别到汉堡
                {
                    counterRec = 0;
                    counterSession = 0;
                    step = Step::stop;

                }
                else if (counterSession >= 8)
                {
                    counterRec = 0;
                    counterSession = 0;
                }
            }
            break;
        case Step::stop:                //准备停车
            if(cater_stopEnable == false)
            {
                if(burgerLeft == true)  //汉堡在左侧
                {
                    if(track -> Lpt0_found && track ->LeftDownAnglePoint.y<180  && track ->LeftDownAnglePoint.y>130)
                    cater_stopEnable = true;
                }
                else                    //汉堡在右侧
                {
                    if(track -> Lpt1_found && track ->RightDownAnglePoint.y<180 && track ->RightDownAnglePoint.y>130)
                    cater_stopEnable = true;
                }
            }
            if(cater_stopEnable == true)
            {
                stopTime--;
                if(stopTime<=0)
                {
                    step = Step::finish;
                    cater_stopEnable = false;
                    stopTime = 30;
                }
            }
            break;
        case Step::finish:         //出餐饮区
            if(burgerLeft == true)  //汉堡在左侧
            {
                if(track ->is_straight0)
                {
                    step = Step::find_buger;
                }
            }
            else //汉堡在右侧
            {
                if(track ->is_straight1)
                {
                    step = Step::find_buger;
                }
            }
            break;
        }

        if(step == Step::stop ||step == Step::finish)
        {
            track ->use_right_for_center = false; //推线重置
            track ->use_left_for_center = false;

            if(burgerLeft == true)  //汉堡在左侧
            {
              track ->use_right_for_center = true;
            }
            else //汉堡在右侧
              track ->use_left_for_center = true;

        }

        // 输出场景状态结果
        if (step == Step::find_buger)
            return false;
        else
            return true;
    }

    // /**
    //  * @brief 识别结果图像绘制
    //  *
    //  */
    // void drawImage(Tracking track, Mat &image)
    // {
    //     // 赛道边缘
    //     for (size_t i = 0; i < track.pointsEdgeLeft.size(); i++)
    //     {
    //         circle(image, Point(track.pointsEdgeLeft[i].y, track.pointsEdgeLeft[i].x), 1,
    //                Scalar(0, 255, 0), -1); // 绿色点
    //     }
    //     for (size_t i = 0; i < track.pointsEdgeRight.size(); i++)
    //     {
    //         circle(image, Point(track.pointsEdgeRight[i].y, track.pointsEdgeRight[i].x), 1,
    //                Scalar(0, 255, 255), -1); // 黄色点
    //     }

    //     if (cateringEnable)
    //         putText(image, "[1] Burger - ENABLE", Point(COLSIMAGE / 2 - 30, 10), cv::FONT_HERSHEY_TRIPLEX, 0.3, cv::Scalar(0, 255, 0), 1, CV_AA);
    // }

};
