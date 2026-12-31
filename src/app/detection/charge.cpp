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
 * @file parking.cpp
 * @author HC (sasu@saishukeji.com)
 * @brief 充电停车场
 * @version 0.1
 * @date 2025/03/04 20:29:04
 * @copyright  :Copyright (c) 2024
 * @note 具体功能模块:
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

class Charge
{
private:
    PredictResult resultObs;
    uint16_t counterSession = 0;  // 图像场次计数器
    uint16_t counterRec = 0;      // 加油站标志检测计数器
    bool garageFirst = true;      // 进入一号车库
    int carY = 0;                 //车壳的中心高度
    int LastL0 = 0;               //记录左侧第一行的x坐标
    int LastR0 = 0;               //记录右侧第一行的x坐标
    int stopTime = 40;                // 停车时间 40帧
    int Left_ChangeY;                //左侧纵向突变处纵坐标
    int Right_ChangeY;               //右侧纵向突变处纵坐标
    int track_out_time;
    bool last_Lpt1_found = true;
    bool last_Lpt0_found = true;
public:
    bool startTurning = false;    // 开始转弯
    bool BatteryLeft = true;         // 充电区在左侧
    bool Battery_stopEnable = false;
    bool Battery_trackout = false;
    /**
     * @brief 停车步骤
     *
     */
    enum ChargeStep
    {
        none = 0, // 未知状态
        enable,   // 停车场使能
        turning,  // 入库转向
        stop,     // 停车
        trackout,  // 出库
        finish    // 正常巡线
    };

    ChargeStep step = ChargeStep::none; // 停车步骤

    bool process(Track *track, vector<PredictResult> predict)
    {
        switch (step)
        {
            case ChargeStep::none: // AI未识别
            for (size_t i = 0; i < predict.size(); i++)
            {
                if (((predict[i].type == LABEL_BATTERY)  && predict[i].score > 0.7)  && (predict[i].y + predict[i].height) > ROWSIMAGE * 0.2)
                {
                    counterRec++;
                    if (predict[i].x < COLSIMAGE / 2)   // 标识牌在左侧
                    {
                        BatteryLeft = true;
                        cout<<"Left Bettery"<<endl;
                    }
                    else{
                        BatteryLeft = false;
                        cout<<"Right Bettery"<<endl;
                    }
                    break;
                }
            }
            if (counterRec)
            {
                counterSession++;
                if (counterRec >= 3 && counterSession < 8)
                {
                    counterRec = 0;
                    counterSession = 0;
                    step = ChargeStep::enable;
                }
                else if (counterSession >= 8)
                {
                    counterRec = 0;
                    counterSession = 0;
                }
            }
            break;
            case ChargeStep::enable: // 停车场使能
                    for (size_t i = 0; i < predict.size(); i++)
                    {
                        if (predict[i].type == LABEL_CAR)//看到车壳
                        {
                            cout<<"find car"<<endl;
                            resultObs = predict[i];
                            carY = predict[i].y + predict[i].height;   // 计算车壳的中心高度
                            break;
                        }
                    }
                    if(BatteryLeft){
                        if(carY == 0)
                        {
                            for(size_t j = 0; j < track-> lefts.size() - 8; j++)
                            {
                                if(track->lefts[j].y< track->lefts[j+4].y && track->lefts[j+4].y < track->lefts[j+8].y){
                                    Left_ChangeY = track->lefts[j+4].y;
                                    cout<<Left_ChangeY<<endl;
                                    cout<<"左侧点到车壳距离"<<abs(Left_ChangeY - carY )<<endl;
                                    break;
                                    }
                            }
                        }
                            if(abs(Left_ChangeY - carY ) <= 35 && carY != 0) //有车壳且车壳在一号库
                            {
                                garageFirst = false;
                                cout<<Left_ChangeY<<endl;
                                cout<<carY<<endl;
                                cout<<"左二号库"<<endl;
                                cout<<"此时距离"<<abs(Left_ChangeY - carY )<<endl;
                                step = ChargeStep::turning; // 入库转向预备
                            }
                            else if(Left_ChangeY >80)   //二号库
                            {
                                garageFirst = true;
                                step = ChargeStep::turning; // 入库转向预备
                            }
                        }
                    else{
                        for(size_t j = 0; j < track-> rights.size() - 8; j++){
                            if(track->rights[j].y< track->rights[j+4].y && track->rights[j+4].y < track->rights[j+8].y){
                                Right_ChangeY = track->rights[j+4].y;
                                cout<<Right_ChangeY<<endl;
                                cout<<"右侧点到车壳距离"<<abs(Right_ChangeY - carY )<<endl;
                                break;
                                }
                        }
                        if(Right_ChangeY >= 70){//纵向突变点和一号车库中的车壳距离会比较近
                            if(abs(Right_ChangeY - carY ) <= 35 && carY != 0)
                            {
                                garageFirst = false;
                                cout<<Right_ChangeY<<endl;
                                cout<<carY<<endl;
                                cout<<"右二号库"<<endl;
                                cout<<"此时距离"<<abs(Right_ChangeY - carY )<<endl;
                            }
                            else
                                garageFirst = true;
                                step = ChargeStep::turning; // 入库转向预备
                        }
                        }
                break;
            case ChargeStep::turning: // 入库转向
                if(BatteryLeft)       //左车库
                {
                  if(garageFirst) //入第一个库
                    {
                        cout<<"左一号库"<<endl;
                        for(size_t j = 0; j < track-> lefts.size() - 8; j++)
                        {
                            if(track->lefts[j].y< track->lefts[j+4].y && track->lefts[j+4].y < track->lefts[j+8].y)
                            {
                                Left_ChangeY = track->lefts[j+4].y;
                                break;
                            }
                        }
                        if(Left_ChangeY>110)
                        {
                            startTurning = true;
                            step = ChargeStep::stop;
                        }
                    }
                    else           //入第二个库
                    {
                        int jump_times = 0;
                        int charge_X0 = 0;
                        int charge_Y0 = 0;
                            for(size_t j = 0; j < track-> lefts.size() - 30; j++)
                            {
                                if(track->lefts[j].y< track->lefts[j+4].y && track->lefts[j+4].y > track->lefts[j+8].y )
                                {
                                    charge_X0 = track->lefts[j+30].x;
                                    charge_Y0 = track->lefts[j+30].y;
                                    track->charge_Point = track->lefts[j+30];
                                    break;
                                }
                            }
                            if(charge_X0!=0 && charge_Y0!=0)
                            {
                                if(!(track->binaryImg.at<uchar>(charge_Y0-10,charge_X0)==0))
                                {
                                    for(int i = charge_Y0;i>(int)charge_Y0/5;i--)
                                    {
                                        if(track->binaryImg.at<uchar>(i,charge_X0)==255 && track->binaryImg.at<uchar>(i-5,charge_X0)==0)
                                        {
                                            jump_times = charge_Y0 - i;
                                            break;
                                        }
                                        jump_times = (int)charge_Y0*4/5;
                                    }
                                }
                                else{
                                    cout<<"dont enter"<<endl;
                                    jump_times = 0;
                                }
                            }
                            cout<<"charge right:"<<jump_times<<endl;
                            cout<<"chargeX0:"<<charge_X0<<"chargeY0:"<<charge_Y0<<endl;
                        if(jump_times!=0 && jump_times > 70 && charge_Y0 >130)
                        {
                            jump_times = 0;
                            startTurning = true;
                            step = ChargeStep::stop;
                        }
                    }
                }
                else                //右车库
                {
                    if(garageFirst) //入第一个库
                    {
                        cout<<"右一号库"<<endl;
                        for(size_t j = 0; j < track-> rights.size() - 8; j++)
                        {
                            if(track->rights[j].y< track->rights[j+4].y && track->rights[j+4].y < track->rights[j+8].y)
                            {
                                Right_ChangeY = track->rights[j+4].y;
                                break;
                            }
                        }
                        if(Right_ChangeY>110)
                        {
                            startTurning = true;
                            step = ChargeStep::stop;
                        }
                    }
                    else           //入第二个库
                    {
                        int jump_times = 0;
                        int charge_X0 = 0;
                        int charge_Y0 = 0;
                            for(size_t j = 0; j < track-> rights.size() - 30; j++)
                            {
                                if(track->rights[j].y< track->rights[j+4].y && track->rights[j+4].y > track->rights[j+8].y )
                                {
                                    charge_X0 = track->rights[j+30].x;
                                    charge_Y0 = track->rights[j+30].y;
                                    track->charge_Point = track->rights[j+30];
                                    break;
                                }
                            }
                            if(charge_X0!=0 && charge_Y0!=0)
                            {
                                if(!(track->binaryImg.at<uchar>(charge_Y0-10,charge_X0)==0))
                                {
                                    for(int i = charge_Y0;i>(int)charge_Y0/5;i--)
                                    {
                                        if(track->binaryImg.at<uchar>(i,charge_X0)==255 && track->binaryImg.at<uchar>(i-5,charge_X0)==0)
                                        {
                                            jump_times = charge_Y0 - i;
                                            break;
                                        }
                                        jump_times = (int)charge_Y0*4/5;
                                    }
                                }
                                else{
                                    cout<<"dont enter"<<endl;
                                    jump_times = 0;
                                }
                            }
                            cout<<"charge right:"<<jump_times<<endl;
                            cout<<"chargeX0:"<<charge_X0<<"chargeY0:"<<charge_Y0<<endl;
                            // cout<<"chargeY0:"<<charge_Y0<<endl;
                        if(jump_times!=0 && jump_times > 70 && charge_Y0 >130)
                        {
                            jump_times = 0;
                            startTurning = true;
                            step = ChargeStep::stop;
                        }
                    }
                }
                    // LastL0 = track->leftpoint.x;
                    // LastR0 = track->rightpoint.x;
                break;
            case ChargeStep::stop: // 停车
                if(Battery_stopEnable)
                {
                    stopTime -- ;
                    if(stopTime<=0)
                    {
                       Battery_stopEnable = false;
                       step = ChargeStep::trackout;
                       stopTime = 40;
                    }
                }
                break;
            case ChargeStep:: trackout: // 出库
                Battery_trackout = true;
                break;
            case ChargeStep:: finish: // 正常巡线
                 track_info.subtype = "charge finish";
                 if(BatteryLeft)
                 {
                    if(track->is_straight0)
                    {
                        step =  ChargeStep::none;
                    }
                 }
                 else
                 {
                    if(track->is_straight1)
                    {
                        step =  ChargeStep::none;
                    }
                 }
                break;
             }
                if(step == ChargeStep::none)
                {
                    return false;
                }
                else return true;
    }
    /**
     * @brief 识别结果图像绘制
     *
     */
    void drawImage(Track &track, Mat &image)
    {
        // // 赛道边缘
        // for (size_t i = 0; i < track.lefts.size(); i++)
        // {
        //     circle(image, Point(track.lefts[i].x, track.lefts[i].y), 1,
        //            Scalar(0, 255, 0), -1); // 绿色点
        // }
        // for (size_t i = 0; i < track.rights.size(); i++)
        // {
        //     circle(image, Point(track.rights[i].x, track.rights[i].y), 1,
        //            Scalar(0, 255, 255), -1); // 黄色点
        // }
        cv::Rect rect(resultObs.x, resultObs.y, resultObs.width, resultObs.height);
        cv::rectangle(image, rect, cv::Scalar(0, 0, 255), 1);

        // if (step != ParkStep::none)
        //     putText(image, "[1] BATTERY - ENABLE", Point(COLSIMAGE / 2 - 30, 10), cv::FONT_HERSHEY_TRIPLEX, 0.3, cv::Scalar(0, 255, 0), 1, CV_AA);

    }
    // if(BatteryLeft){
    //                     for(size_t j = 0; j < track-> lefts.size() - 8; j++)
    //                     {
    //                         if(track->lefts[j].y> track->lefts[j+4].y && track->lefts[j+8].y > track->lefts[j+4].y){
    //                             Left_ChangeY = track->lefts[j+4].y;
    //                             break;
    //                             }
    //                     }
    //                     if(Left_ChangeY != 0 && carY !=0)
    //                     {
    //                         if(abs(Left_ChangeY - carY) <= 80)
    //                         {
    //                             garageFirst = false;
    //                         }
    //                         else
    //                             garageFirst = true;
    //                             step = ChargeStep::turning; // 入库转向预备
    //                     }
    //                     }
    //                 else{
    //                     for(size_t j = 0; j < track-> rights.size() - 8; j++){
    //                         if(track->rights[j].y> track->rights[j+4].y && track->rights[j+8].y > track->rights[j+4].y){
    //                             Right_ChangeY = track->rights[j+4].y;
    //                             break;
    //                             }
    //                     }
    //                     if(Right_ChangeY != 0 && carY!= 0){//纵向突变点和一号车库中的车壳距离会比较近
    //                         if(abs(Right_ChangeY - carY )<80)
    //                         {
    //                             garageFirst = false;
    //                         }
    //                         else
    //                             garageFirst = true;
    //                             step = ChargeStep::turning; // 入库转向预备
    //                     }
    //                     }
};
