#include <fstream>
#include <iostream>
#include <cmath>
#include <opencv2/highgui.hpp>
#include <opencv2/opencv.hpp>
#include "../../include/common.hpp"
#include "../../include/detection.hpp" // Ai模型预测

using namespace std;
using namespace cv;

/**
 * @brief 障碍区AI识别与路径规划类
 *
 */
class Obstacle
{

public:
    /**
     * @brief 障碍区AI识别与路径规划处理
     *
     * @param track 赛道识别结果
     * @param predict AI检测结果
     * @return true
     * @return false
     */
    bool process(Track *track, vector<PredictResult> predict)
    {
        enable = false; // 场景检测使能标志
        find_flag = false;
        vector<PredictResult> resultsObs; // 锥桶AI检测数据
        if(!obstacle_start)
        {
            for (size_t i = 0; i < predict.size(); i++)
            {
                if ((predict[i].type == LABEL_CONE||predict[i].type == LABEL_BLOCK || predict[i].type == LABEL_PEDESTRIAN) && predict[i].score >= 0.6) // AI标志距离计算
                {
                    counterRec++;
                }
            }
            if (counterRec)
            {
                counterSession++;
                if (counterRec >= 3 && counterSession < 8)
                {
                    counterRec = 0;
                    counterSession = 0;
                    obstacle_start = true;
                }
                else if (counterSession >= 8)
                {
                    counterRec = 0;
                    counterSession = 0;
                }
            }
            return enable;
        }
        else
        {
            for (size_t i = 0; i < predict.size(); i++)
            {
                if ((predict[i].type == LABEL_BLOCK || predict[i].type == LABEL_PEDESTRIAN) && predict[i].y> ROWSIMAGE * 0.1 && predict[i].y < 170 && predict[i].score >= 0.3) // AI标志距离计算
                {
                    resultsObs.push_back(predict[i]);
                }
                if(predict[i].type == LABEL_CONE && (predict[i].y + predict[i].height) > ROWSIMAGE * 0.3  && predict[i].y < 110){
                    resultsObs.push_back(predict[i]);
                    counterRec++;
                }
            }
            if(resultsObs.size() >0){
                obstacle_flag = true;//总的路障区标志位 检测到障碍就进入
            }
            if(!obstacle_flag){
                return enable;//不在障碍区状态内 直接退出
            }
            if(obstacle_flag){
                sum_count++;//进行图像场次计数
            }
            if(resultsObs.size() >0 && sum_count <= 30){//30帧内检测到了障碍物
                find_flag = true;
                sum_count = 0;
            }
            cout<<"start obstacle"<<endl;
            if(!find_flag && sum_count >30){//超时未找到 退出障碍区状态
                cout<<"exist obstacle!"<<endl;
                sum_count = 0;
                obstacle_start = false;
                obstacle_flag = false;
                return enable;
            }
            if (resultsObs.size() <= 0 && obstacle_flag){//仍在障碍区状态内 但是没检测到锥桶 需要普通赛道的推线
                cout<<"enter obstacle,but not find obstacle"<<endl;
                cout<<sum_count<<endl;
                enable = true;
                return enable;
            }
            // 选取距离最近的锥桶
            int areaMax = 0; // 框面积
            int index = 0;   // 目标序号
            for (size_t i = 0; i < resultsObs.size(); i++)
            {
                int area = resultsObs[i].width * resultsObs[i].height;
                if (area >= areaMax)
                {
                    index = i;
                    areaMax = area;
                }
            }
            resultObs = resultsObs[index];
            enable = true; // 场景检测使能标志

            // 障碍物方向判定（左/右）
            int row;
            row = track -> rights_now.size() - (resultsObs[index].y + resultsObs[index].height);
            row = track->limitToRange(row,20,200);
            int dis_Left = resultsObs[index].x+resultsObs[index].width - track->lefts[row].x;
            int dis_Right = track->rights[row].x -resultsObs[index].x;
            if (dis_Left > 0 && dis_Right > 0 && dis_Right > dis_Left) //[1] 障碍   物靠左
            {
                if(resultsObs[index].type == LABEL_CONE)//如果是锥桶
                {
                    vector<Point> points(4); // 三阶贝塞尔曲线s
                    points[0] = {track->lefts[row / 7].x+resultsObs[index].width/2, track->lefts[row / 7].y + resultsObs[index].height/4};
                    points[1] = {resultsObs[index].x + resultsObs[index].width * 1 / 8, resultsObs[index].y + resultsObs[index].height};
                    points[2] = {resultsObs[index].x + resultsObs[index].width * 1 / 8, resultsObs[index].y + resultsObs[index].height / 2};
                    points[3] = {resultsObs[index].x + resultsObs[index].width*1/4, resultsObs[index].y - resultsObs[index].height / 3};

                        track->obstacle_point = points;

                    track->lefts.resize((size_t)row / 7); // 删除错误路线
                    vector<Point> repair = Bezier(0.01, points);  // 重新规划车道线
                    for (size_t i = 0; i < repair.size(); i++)
                        track->lefts.push_back(repair[i]);

                    track -> use_right_for_center = false;
                    track -> use_left_for_center = true;
                    cout<<"left_cone"<<endl;
                }
                else if(resultsObs[index].type == LABEL_BLOCK)//如果是黑砖
                {
                    vector<Point> points(4);
                    points[0] = {track->lefts[row / 7].x- resultsObs[index].width *1 / 6, track->lefts[row / 7].y + resultsObs[index].height/4};
                    points[1] = {resultsObs[index].x + resultsObs[index].width * 3 / 8, resultsObs[index].y + resultsObs[index].height};
                    points[2] = {resultsObs[index].x + resultsObs[index].width * 4 / 8, resultsObs[index].y + resultsObs[index].height / 2};
                    points[3] = {resultsObs[index].x + resultsObs[index].width * 4 / 8, resultsObs[index].y - resultsObs[index].height / 3};

                    track->lefts.resize((size_t)row / 7);
                    vector<Point> repair = Bezier(0.01, points);
                    for (size_t i = 0; i < repair.size(); i++)
                        track->lefts.push_back(repair[i]);

                        track->obstacle_point = points;

                    track -> use_right_for_center = false;
                    track -> use_left_for_center = true;
                    cout<<"left_block"<<endl;
                }
                else if(resultsObs[index].type == LABEL_PEDESTRIAN)//如果是行人
                {
                    vector<Point> points(4);
                    points[0] = {track->lefts[row / 7].x+resultsObs[index].width/2, track->lefts[row / 7].y + resultsObs[index].height/8};
                    points[1] = {resultsObs[index].x + resultsObs[index].width * 1 / 3, resultsObs[index].y + resultsObs[index].height};
                    points[2] = {resultsObs[index].x + resultsObs[index].width * 1 / 3, resultsObs[index].y + resultsObs[index].height / 2};
                    points[3] = {resultsObs[index].x, resultsObs[index].y - resultsObs[index].height / 3};

                    track->lefts.resize((size_t)row / 7);
                    vector<Point> repair = Bezier(0.01, points);
                    for (size_t i = 0; i < repair.size(); i++)
                        track->lefts.push_back(repair[i]);

                        track->obstacle_point = points;

                    track -> use_right_for_center = false;
                    track -> use_left_for_center = true;
                    cout<<"left_pedestian"<<endl;
                }
            }
            else if (dis_Right > 0 && dis_Left > 0 && dis_Left > dis_Right) //[2] 障碍物靠右
            {
                if(resultsObs[index].type == LABEL_CONE)//如果是锥桶
                {
                    vector<Point> points(4); // 三阶贝塞尔曲线
                    points[0] = {track->rights[row / 7].x-resultsObs[index].width/2, track->rights[row / 7].y + resultsObs[index].height/4};
                    points[1] = {resultsObs[index].x + resultsObs[index].width *5/6, resultsObs[index].y + resultsObs[index].height};
                    points[2] = {resultsObs[index].x + resultsObs[index].width *5/6 , resultsObs[index].y + resultsObs[index].height / 2};
                    points[3] = {resultsObs[index].x + resultsObs[index].width*2/3, resultsObs[index].y - resultsObs[index].height / 3};

                        track->obstacle_point = points;

                    track->rights.resize((size_t)row / 7); // 删除错误路线
                    vector<Point> repair = Bezier(0.01, points);  // 重新规划车道线
                    for (size_t i = 0; i < repair.size(); i++)
                        track->rights.push_back(repair[i]);

                    track -> use_left_for_center = false;
                    track -> use_right_for_center = true;
                    cout<<"right_cone"<<endl;
                }
                else if(resultsObs[index].type == LABEL_BLOCK)//如果是黑砖
                {
                    vector<Point> points(4); // 三阶贝塞尔曲线
                    points[0] = {track->rights[row / 7].x + resultsObs[index].width *1 / 6, track->rights[row / 7].y + resultsObs[index].height/4};
                    points[1] = {resultsObs[index].x + resultsObs[index].width *4 / 8, resultsObs[index].y + resultsObs[index].height};
                    points[2] = {resultsObs[index].x + resultsObs[index].width *3 / 8, resultsObs[index].y + resultsObs[index].height / 2};
                    points[3] = {resultsObs[index].x + resultsObs[index].width *3 / 8, resultsObs[index].y - resultsObs[index].height / 3};

                        track->obstacle_point = points;

                    track->rights.resize((size_t)row / 7);
                    vector<Point> repair = Bezier(0.01, points);
                    for (size_t i = 0; i < repair.size(); i++)
                        track->rights.push_back(repair[i]);

                    track -> use_left_for_center = false;
                    track -> use_right_for_center = true;
                    cout<<"right_block"<<endl;
                }
                else if(resultsObs[index].type == LABEL_PEDESTRIAN)//如果是行人
                {
                    vector<Point> points(4); // 三阶贝塞尔曲线
                    points[0] = {track->rights[row / 7].x-resultsObs[index].width/2, track->rights[row / 7].y + resultsObs[index].height/8};
                    points[1] = {resultsObs[index].x + resultsObs[index].width *2/ 3, resultsObs[index].y + resultsObs[index].height};
                    points[2] = {resultsObs[index].x + resultsObs[index].width *2/ 3 , resultsObs[index].y + resultsObs[index].height / 2};
                    points[3] = {resultsObs[index].x , resultsObs[index].y - resultsObs[index].height / 3};

                        track->obstacle_point = points;

                    track->rights.resize((size_t)row / 7);
                    vector<Point> repair = Bezier(0.01, points);
                    for (size_t i = 0; i < repair.size(); i++)
                        track->rights.push_back(repair[i]);

                    track -> use_left_for_center = false;
                    track -> use_right_for_center = true;
                    cout<<"right_pedestrian"<<endl;
                }
        }

        return enable;
        }

    }

private:
    int sum_count = 0;
    int obstacle_count = 0;
    bool obstacle_flag  = false;
    bool obstacle_start = false;
    bool find_flag = false;
    bool enable = false;     // 场景检测使能标志
    uint16_t counterSession = 0;  // 图像场次计数器
    uint16_t counterRec = 0;      // 加油站标志检测计数器
    PredictResult resultObs; // 避障目标锥桶
};
