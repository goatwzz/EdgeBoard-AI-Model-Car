#pragma once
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

class Bridge
{
private:
    uint16_t counterSession = 0;    // 图像场次计数器
    uint16_t counterRec = 0;        // 标识牌检测计数器
public:
        enum Step
    {
        find_bridge = 0, // 找拱桥标志
        pass_bridge,     // 通过拱桥
        finish           // 结束
    };
    Step step = Step::find_bridge; // 场景状态
    bool process(vector<PredictResult> predict)
    {
        switch(step)
        {
            case Step::find_bridge:   //找标识牌
            for (size_t i = 0; i < predict.size(); i++)
            {
                if (predict[i].type == LABEL_BRIDGE && predict[i].score > 0.8 && (predict[i].y + predict[i].height) > ROWSIMAGE * 0.2 && predict[i].y < ROWSIMAGE * 0.6)
                {
                    counterRec++;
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
                    step = Step::pass_bridge; // 检测到桥标志
                    break;
                }
                else if (counterSession >= 8)
                {
                    counterRec = 0;
                    counterSession = 0;
                }
            }
            break;
            case Step::pass_bridge:
             track_info.subtype = "pass_bridge";
            break;
            case Step::finish:
             step = Step::find_bridge;
             break;
    }
         if (step == Step::find_bridge)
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

    //     if (bridgeEnable)
    //         putText(image, "[1] BRIDGE - ENABLE", Point(COLSIMAGE / 2 - 30, 10), cv::FONT_HERSHEY_TRIPLEX, 0.3, cv::Scalar(0, 255, 0), 1, CV_AA);
    // }

};
