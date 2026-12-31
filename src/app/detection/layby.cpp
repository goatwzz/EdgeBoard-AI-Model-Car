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
 * @file layby.cpp
 * @author HC (sasu@saishukeji.com)
 * @brief 临时停车区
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

class Layby
{
private:
    uint16_t counterSession = 0;    // 图像场次计数器
    uint16_t counterRec = 0;        // 标识牌检测计数器
    int stopTime = 50;              // 停车时间 50帧
    Point Left_mutation;             // 左侧突变点
    Point Right_mutation;            // 右侧突变点
    bool Left_Stop_ready = false;   //左侧停车预备
    bool Right_Stop_ready = false;   //左侧停车预备
    uint8_t finish_time;
        enum Step
    {
        find_signboard = 0, // 找标识牌
        get_in,             // 进入停车区
        find_stop_point,     // 找停车点
        stop,                // 停车
        finish            // 区域结束
    };
    Step step = Step::find_signboard; // 场景状态
public:

    bool layby_stopEnable = false;        // 停车使能标志
    bool leftEnable = true;         // 标识牌在左侧
    bool process(Track *track, vector<PredictResult> predict)
    {
        static Point last_left_point(55,0);
        static Point last_right_point(260,0);
        switch (step)
        {
        case Step::find_signboard:   //找标识牌
            for (size_t i = 0; i < predict.size(); i++)
            {
                if (((predict[i].type == LABEL_SCHOOL || predict[i].type == LABEL_COMPANY)  && predict[i].score > 0.6)  && (predict[i].y + predict[i].height) > ROWSIMAGE * 0.3)
                {
                    counterRec++;
                    if (predict[i].x < COLSIMAGE / 2)   // 标识牌在左侧
                    {
                        leftEnable = true;
                    }
                    else
                    {
                        leftEnable = false;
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
                    step = Step::get_in;
                }
                else if (counterSession >= 8)
                {
                    counterRec = 0;
                    counterSession = 0;
                }
            }
            break;
        case Step::get_in:  // 进入停车区
            if(leftEnable == true)
            {
                if(last_right_point.x -track->rights[0].x < -50 && track->rights[0].x >= 280)
                {
                    Left_Stop_ready = true;
                }
                if(Left_Stop_ready && last_right_point.x -track->rights[0].x > 50)
                {
                    cout<<"Left Stop Ready!!"<<endl;
                    Left_Stop_ready = false;
                    last_right_point.x=180;
                    last_right_point.y=0;
                    step = Step::find_stop_point;
                }
                last_right_point = track->rights[0];
            }
            else
            {
                if(last_left_point.x - track->lefts[0].x>50 && track->lefts[0].x <= 40)
                {
                    Right_Stop_ready = true;
                }
                if(Right_Stop_ready && last_left_point.x - track->lefts[0].x < -50)
                {
                    cout<<"Right Stop Ready!!"<<endl;
                    Right_Stop_ready = false;
                    last_left_point.x=130;
                    last_left_point.y=0;
                    step = Step::find_stop_point;
                }
                last_left_point = track->lefts[0];
            }
            break;
        case Step::find_stop_point:  // 找停车点
        if(leftEnable == true)
        {
            for(int i = 0;i<track->lefts.size()-8;i++)
            {
                if(track->lefts[i].x>track->lefts[i+4].x && track->lefts[i+4].x<track->lefts[i+8].x)
                {
                    Left_mutation = track->lefts[i+4];
                    break;
                }
            }
            if(Left_mutation.y >90)
            {
                cout<<"Left stop!!!"<<endl;
                cout<<Left_mutation.y<<endl;
                layby_stopEnable = true;
                step = Step::stop;
            }
        }
        else
        {
            for(int i = 0;i<track->rights.size()-8;i++)
            {
                if(track->rights[i].x<track->rights[i+4].x && track->rights[i+4].x>track->rights[i+8].x)
                {
                    Right_mutation = track->rights[i+4];
                    break;
                }
            }
            if(Right_mutation.y >90)
            {
                cout<<"Right stop!!!"<<endl;
                cout<<Right_mutation.y<<endl;
                layby_stopEnable = true;
                step = Step::stop;
            }
        }
            break;
        case Step::stop:  // 停车
            stopTime--;
            if(stopTime<=0)
            {
              step = Step::finish;
              layby_stopEnable = false;
              stopTime = 50;
            }
            break;
        case Step::finish:  // 状态结束
        track_info.subtype = "laby_finish";
            finish_time++;
            if(finish_time >= 20)
            {
                finish_time = 0;
                step = Step::find_signboard;
            }
            break;
        }


         // 输出场景状态结果
        if (step == Step::find_signboard)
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

    //     // 绘制合并后的结果
    //     for(const Vec4i &line : mergedLines)
    //     {
    //         cv::line(image, Point(line[0], line[1]),Point(line[2], line[3]), Scalar(0, 0, 255), 2);
    //     }

    //     if (laybyEnable)
    //         putText(image, "[1] Layby - ENABLE", Point(COLSIMAGE / 2 - 30, 10), cv::FONT_HERSHEY_TRIPLEX, 0.3, cv::Scalar(0, 255, 0), 1, CV_AA);
    // }
        //     if(leftEnable == true)
        // {
        //     Point max_left_point = track->lefts[0];
        //     for(int i = 0;i<track->lefts.size();i++)
        //     {
        //         if(track->lefts[i].x>max_left_point.x)
        //         {
        //             max_left_point = track->lefts[i];
        //         }
        //     }
        //     if(max_left_point.y >90)
        //     {
        //         layby_stopEnable = true;
        //         step = Step::stop;
        //     }
        // }
        // else
        // {
        //     Point min_right_point = track->rights[0];
        //     for(int i = 0;i<track->rights.size();i++)
        //     {
        //         if(track->rights[i].x>min_right_point.x)
        //         {
        //             min_right_point = track->rights[i];
        //         }
        //     }
        //     if(min_right_point.y >90)
        //     {
        //         layby_stopEnable = true;
        //         step = Step::stop;
        //     }
        // }
};
