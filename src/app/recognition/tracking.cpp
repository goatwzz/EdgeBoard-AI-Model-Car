#pragma once
#include <iostream>            //输入输出流头文件：摄像头画面获取
#include <opencv2/highgui.hpp> //OpenCV终端部署:gui人机交互界面
#include <opencv2/opencv.hpp>  //OpenCV终端部署:cv处理内容
#include <vector>              //栈操作
#include <array>              // 引入STL的array容器，用于存储固定大小的数组
#include <numeric>
#include "../mapping.cpp"
#include <iomanip>
#include  "common.hpp"
#include "math.h"
using namespace std; //创建名称空间
using namespace cv;
#define PI               3.14159265358979f
class Track
{
    //公共类处理：外部调用
public:
vector<Point> obstacle_point; // 三阶贝塞尔曲线s
Point charge_Point;
//限幅函数（int、float)
int limitToRange(int value, int min_val, int max_val) {
    if (value < min_val) return min_val;
    if (value > max_val) return max_val;
    return value;
}
float FlimitToRange(float value, float min_val, float max_val) {
    if (value < min_val) return min_val;
    if (value > max_val) return max_val;
    return value;
}

    //初始化图像
    Mat gray,binaryImg,ipmbinary,ipmImg;
    //边线相关
    vector<Point> lefts;
    vector<Point> rights;
    vector<Point> lefts_now;
    vector<Point> rights_now;
    vector<Point> lefts_ipm;  // IPM坐标系下的左边线
    vector<Point> rights_ipm; // IPM坐标系下的右边线
    vector<Point> lefts_ipm_processed;
    vector<Point> rights_ipm_processed;
    vector<Point> left_lost_line;//左丢线
    vector<Point> right_lost_line;//右丢线
    //中线相关
    vector<Point> mids;
    vector<Point> ipm_mids;
    vector<Point2d> mid_ipm_new;//逆透视图像 拟合到的中线
    vector<Point2d> mid_sum;//中线融合
    vector<int> ipm_trackwidth; // IPM坐标系下的赛道宽度
    vector<int> ipm_trackwidth_zhidao; // IPM坐标系下一段直道的赛道宽度
    //角度点集
    vector<float> angle_out_left;  //左边线初角度点集
    vector<float> angle_out_right; //右边线初角度点集
    vector<float> angle_out_lefts; //左边线处理后角度点集（非极大抑制）
    vector<float> angle_out_rights;//右边线处理后角度点集（非极大抑制）
    //拐点和丢线点（原图像）
    Point LeftDownAnglePoint;//左下拐点
    Point RightDownAnglePoint;//右下拐点
    Point Left_LostLine_Bottom;//左下丢线点
    Point Right_LostLine_Bottom;//右下丢线点
    //十字相关
    Point left_supplementpoint;
    Point right_supplementpoint;
    vector<Point> left_supplement;//十字远线 左边线
    vector<Point> right_supplement;//十字远线 右边线
    vector<Point> left_ipm_supplement;//十字远线 左边线
    vector<Point> right_ipm_supplement;//十字远线 右边线
    uint8_t Cross_IN_state;
    //贝塞尔相关
    vector<int> trackwidth;//赛道宽度
    /*巡线参数*/
    int white = 0;
    int cut_up = 10;
    int cut_down = 110;
    int img_row = 240;
    int img_col = 320;
    int row_step = 1;
    int col_step = 1;
    int mid = (int)(img_col/2);
    int left_side = 5;
    int right_side = img_col-5;
    bool left_found;
    bool right_found;
    int left,right;
    int point_num=220;//扫点的数量
    int left_boundary=0;
    int right_boundary=0;//搜到边界线的点的下标
    int save_boundary_point=40;//需要保留的边界点数
    bool left_lose;     //左侧丢线截断标志位
    bool right_lose;    //右侧丢线截断标志位
    bool left_first;    //左侧丢线标志位
    bool right_first;  //右侧丢线标志位
    bool left_lose_complete; //左侧全丢线标志位
    bool right_lose_complete; //右侧全丢线标志位
    int left_lossline;  //左侧丢线点数
    int right_lossline; //右侧丢线点数
    int direction[8][2] = {{0,-1},{1,-1},{1,0},{1,1},{0,1},{-1,1},{-1,0},{-1,-1}};
    int Dirction_L,Dirction_R;
    int XL0, XL1, YL0, YL1,XR0, XR1, YR0, YR1;
    float track_error;
    uint16_t line_index_R= img_row-cut_down;
    uint16_t line_index_L= img_row-cut_down;
    uint16_t line_index_M= img_row-cut_down;
    Point leftpoint;                         //巡线点：左
    Point rightpoint;                        //巡线点：右
    uint8_t l_down_num,l_up_num;
    uint8_t r_down_num,r_up_num;

 // 决策相关参数
 float left_accum = 0;
 float right_accum = 0;
 bool use_left_for_center = false;  // 是否使用左边线生成中线
 bool use_right_for_center = true; // 是否使用右边线生成中线
 bool left_straight_accum = false; //计算左边线斜率判断左直线标志位
 bool right_straight_accum = false;//计算右边线斜率判断右直线标志位
 const int window_size_slopes = 30;     // 滑动窗口大小（采样点数）
 const float accum_threshold_left =-3.2f; // 累加阈值（需实测调整）
 const float accum_threshold_right =5.0f; // 累加阈值（需实测调整）
 //纯路径参数
 const float angle_dist = 0.2f;//计算角度距离（10个点）
 const float pixel_per_meter = 144.44444444f; // 根据IPM变换校准
 const float sample_dist = 0.02f; // 2cm物理距离采样
 float look_head=0.60;//预瞄距离
 int aim_idx_near;//预瞄点下标
 const float sample_dist_pixels = sample_dist * pixel_per_meter;  // 物理距离转像素
 const float avgWidth = 65.0f; //赛道宽度像素点
 //角点检测参数
bool Lpt0_found  = false;//0左L角点标志 1右L角点标志
bool Lpt1_found = false;//0左L角点标志 1右L角点标志
bool is_straight0 = false;//0左直道
bool is_straight1 = false;//1右侧直道
int Lpt0_rpts0s_id = 0; //左角点下标
int Lpt1_rpts1s_id = 0; //右角点下标


    //逆透视矩阵
    vector<Point2f> srcPoints = {
        Point2f(128, 5),     // 原始图像左上
        Point2f(192, 5),    // 原始图像右上
        Point2f(0, 220),   // 原始图像左下
        Point2f(319, 220),   // 原始图像右下
        // Point2f(160, 107)   // 新增中间地面点（可选）
    };

    Size dstSize = Size(320, 240);  // 保持与原始图像相同尺寸便于处理
    vector<Point2f> dstPoints = {
        Point2f(120, 5),      // 目标左上
        Point2f(200, 5),      // 目标右上
        Point2f(120, 220),     // 目标左下
        Point2f(200, 220), // 目标右下
        // Point2f(160, 110)   // 对应中间地面点
    };

    Mat M = getPerspectiveTransform(srcPoints, dstPoints);

    void imgprocess(Mat& img)
    {
        //5.图像处理操作:至关重要
        //5.1 图像rgb to gray,彩图转黑白
        Rect leftROI(5, 10, 2, 210);
        Rect rightROI(314, 10, 2, 210);

        cvtColor(img, gray, COLOR_BGR2GRAY);
        // medianBlur(gray, gray, 3);  // 中值滤波
        //5.2 图像二值化：只有白和黑（255，0）
        threshold(gray, binaryImg, 0,255, THRESH_BINARY | THRESH_OTSU);
        // adaptiveThreshold(gray, binaryImg, 255,ADAPTIVE_THRESH_MEAN_C,THRESH_BINARY, 13, 13);

        Mat kernel = getStructuringElement(MORPH_RECT, Size(3,3));
        morphologyEx(binaryImg, binaryImg, MORPH_CLOSE, kernel); // 先腐蚀后膨胀
        morphologyEx(binaryImg, binaryImg, MORPH_OPEN, kernel);  // 先膨胀后腐蚀
        // // 将左右两侧设为黑色（BGR格式）
        binaryImg(leftROI).setTo(Scalar(0, 0, 0));
        binaryImg(rightROI).setTo(Scalar(0, 0, 0));
    }

    void Track_line()
{
    //巡线初始化
    Track_init();
    //寻找两个边界的边界点作为八邻域循环的起始点
    Get_start_point(binaryImg);
    //八邻域爬线
    Search_line(binaryImg);
    //对原始的赛道信息进行处理
    Left_right_boundary_deal();
    // //拟合得到中线
    // Get_mid_line();
    //逆透视边线并作预处理
    transformToIPM(lefts, rights,lefts_ipm,rights_ipm);
    SingleSide_processed(lefts_ipm, lefts_ipm_processed, rights_ipm, rights_ipm_processed); //边线处理（三角滤波 等距采样）
    //计算边线点集的角度
    cal_angle();

}

/************************************************
函数名：track_init
功  能：赛道搜线初始化
参  数：无
返回值：void
******************************leftDownAnglePoint******************/
void Track_init()
{
    lefts.clear();
    rights.clear();
    lefts_now.clear();
    rights_now.clear();
    // mids.clear();
    // trackwidth.clear();
    left_ipm_supplement.clear();
    right_ipm_supplement.clear();
    left_supplement.clear();
    right_supplement.clear();
    lefts_ipm_processed.clear();
    rights_ipm_processed.clear();
    left_lossline = right_lossline = 0;
    Left_LostLine_Bottom = Point(0,0);
    Right_LostLine_Bottom = Point(0,0);
    Dirction_L = 6,Dirction_R=2;
}

/************************************************
函数名：Show_image
功  能：显示图像
参  数：Mat &img
返回值：void
************************************************/
void Show_image(Mat &img)
{
        namedWindow("smartcar_ipm", (320, 240));  //创建一个名为smartcar，大小为640*480的窗口
        // namedWindow("smartcar", (320, 240));  //创建一个名为smartcar，大小为640*480的窗口
        // namedWindow("smart", (320, 240));  //创建一个名为smartcar，大小为640*480的窗口

        // for (int i = 0; i < (int)(lefts.size()-1); i++) {
        //     circle(img, lefts[i], 1, Scalar(255, 255, 0), -1); // 画一个半径为3的红色圆
        // }
        // for (int i = 0; i < (int)(rights.size()-1); i++) {
        //     circle(img, rights[i], 1, Scalar(0, 255, 255), -1); // 画一个半径为3的红色圆
        // }
        // for (int i = 0; i < (int)(mids.size()-1); i++) {
        //     circle(img, mids[i],1, Scalar(0, 255, 0), -1); // 画一个半径为3的红色圆
        // }

        //     circle(img, Left_LostLine_Bottom, 5, Scalar(0, 255, 0), -1);
        //     circle(img, Right_LostLine_Bottom, 5, Scalar(0, 0, 255), -1);
        // // putText(img, formatDoble2String(track_error,1), Point(img_col / 2, img_row / 2+80 ),FONT_HERSHEY_PLAIN, 2, Scalar(255, 255, 255), 2);
        // // imshow("smart",binaryImg);


        //     circle(img, charge_Point,5, Scalar(0, 255, 0), -1); // 画一个半径为3的红色圆

        // if(obstacle_point.size() >= 4)
        // {
        //     circle(img, obstacle_point[0],5, Scalar(0, 255, 0), -1); // 画一个半径为3的红色圆
        //     circle(img, obstacle_point[1],5, Scalar(0, 255, 255), -1); // 画一个半径为3的红色圆
        //     circle(img, obstacle_point[2],5, Scalar(255, 0, 255), -1); // 画一个半径为3的红色圆
        //     circle(img, obstacle_point[3],5, Scalar(0, 0, 255), -1); // 画一个半径为3的红色圆
        // }



        // imshow("smartcar",img);


        // // 创建IPM显示图像
        // // 显示IPM图像和变换后的点
        // // 新增IPM变换
        warpPerspective(binaryImg, ipmImg, M, dstSize, INTER_LINEAR, BORDER_CONSTANT);
        Mat ipm_display;
        cvtColor(ipmImg, ipm_display, COLOR_GRAY2BGR);
        Mat blackImage = cv::Mat::zeros(240, 320, CV_8UC3);
        // 绘制IPM边线
        for (const auto& pt : lefts_ipm_processed)
            circle(ipm_display, pt, 1, Scalar(255, 255, 0), -1); // 黄色表示左线
        for (const auto& pt : rights_ipm_processed)
            circle(ipm_display, pt, 1, Scalar(0, 255, 255), -1); // 黄色表示右线
        for (const auto& pt : ipm_mids)
            circle(ipm_display, pt, 1, Scalar(255, 0, 255), -1); // 品红色显示IPM中线
        for(int i = 0; i<angle_out_right.size();i++)
        {
            if(fabs(angle_out_right[i]) >= (10. /180 *PI))
            {
               circle(ipm_display, rights_ipm_processed[i], 3, Scalar(0, 0, 255), -1);
            }
        }
            circle(ipm_display, ipm_mids[aim_idx_near], 3, Scalar(255, 0, 0), -1); // 显示预瞄点
            circle(ipm_display, LeftDownAnglePoint, 5, Scalar(0, 255, 0), -1);
            circle(ipm_display, RightDownAnglePoint, 5, Scalar(0, 0, 255), -1);
        imshow("smartcar_ipm", ipm_display);


}

/************************************************
函数名：Get_start_point
功  能：寻找爬线起始点
参  数： img_row, uint8_t cut_down
返回值：void
************************************************/
void Get_start_point(Mat &binaryImg)
{
    if(my_equal(track_info.subtype,"exiting")) //为了多看到一点内环线
    {
        cut_down = 60;
    }
    else if(my_equal(track_info.subtype,"inside")) //多一点底部切行不会判到边界角点
    {
        cut_down = 90;
    }
    else if(my_equal(track_info.maintype,"cater")) //防止找到入岔路的第一个角点
    {
        cut_down = 60;
    }
    else if(my_equal(track_info.subtype,"laby_finish")) //防止出临时停车区抖动
    {
        cut_down = 90;
    }
    else if(crosswalk_cutdown_enable) //经过斑马线进行切行，防止斑马线抖动
    {
        cut_down = 130;
    }
    else
        cut_down = 75;

    left_found = false;

    for(int i=mid;i>5;i--)//找左起始点
    {
        if(binaryImg.at<uchar>(img_row-cut_down,i)==0 && binaryImg.at<uchar>(img_row-cut_down,i+2)==255)
        {
            leftpoint = Point(i, img_row-cut_down);
            // cout<<"lefts:"<<leftpoint.x<<endl;
            left_found = true;
            break;
        }
    }
    right_found = false;
    for(int i=mid;i<315;i++)//找右起始点
    {
        if(binaryImg.at<uchar>(img_row-cut_down,i)==0 && binaryImg.at<uchar>(img_row-cut_down,i-2)==255)
        {
            rightpoint = Point(i, img_row-cut_down);
            // cout<<"rights:"<<rightpoint.x<<endl;
            right_found = true;
            break;
        }
    }
}

/************************************************
函数名：Search_line
功  能：八邻域搜线
参  数：M无
返回值：void
************************************************/
void Search_line(Mat &binaryImg)
{
    left_lose=false;
    right_lose=false;
    left_first = false;
    right_first = false;
    left_lose_complete = false;
    right_lose_complete = false;
    if(left_found)
    {
        for (int j = 0; j < point_num; j++)
        {
            left_found = false;
            for(int k=0;k<8;k++)
            {
                XL0=leftpoint.x+direction[(Dirction_L+4+k)%8][0];
                YL0=leftpoint.y+direction[(Dirction_L+4+k)%8][1];
                XL1=leftpoint.x+direction[(Dirction_L+4+k+1)%8][0];
                YL1=leftpoint.y+direction[(Dirction_L+4+k+1)%8][1];
                if(binaryImg.at<uchar>(YL0,XL0)==0 && binaryImg.at<uchar>(YL1,XL1)==255)
                {

                    Dirction_L=(Dirction_L+5+k)%8;//下一次生长方向
                    leftpoint = Point(XL1, YL1);
                    lefts.push_back(leftpoint);
                    break;
                }
            }
             if(leftpoint.x <= left_side +2)
             {
                if(!left_first)
                {
                    Left_LostLine_Bottom = leftpoint;
                    left_first = true;
                }
                left_lossline ++;
             }
             if(leftpoint.y<10)
             break;

        }
    }

        if(right_found)
        {
            for (int j = 0; j < point_num; j++)
            {
                right_found = false;
                for(int k=0;k<8;k++)
                {
                    XR0= rightpoint.x+direction[(Dirction_R+4+8-k)%8][0];
                    YR0= rightpoint.y+direction[(Dirction_R+4+8-k)%8][1];
                    XR1= rightpoint.x+direction[(Dirction_R+4+8-k+1)%8][0];
                    YR1= rightpoint.y+direction[(Dirction_R+4+8-k+1)%8][1];
                    if(binaryImg.at<uchar>(YR0,XR0)==255 && binaryImg.at<uchar>(YR1,XR1)==0)
                    {

                        Dirction_R=(Dirction_R+13-k)%8;//下一次生长方向
                        rightpoint = Point(XR1, YR1);
                        rights.push_back(rightpoint);
                        break;
                        }
                }
                if(rightpoint.x >= right_side -2)
                {
                    if(!right_first)
                    {
                        Right_LostLine_Bottom = rightpoint;
                        right_first = true; //起始点丢了为true
                    }
                    right_lossline ++;
                }
                if(rightpoint.y<10)
                 break;
             }
        }
        if(my_equal(track_info.maintype,"bridge"))
        {
            Bridge_boundary_deal(100);
        }

        if(my_equal(track_info.maintype,"Left Ring")||my_equal(track_info.maintype,"Right Ring")){
            save_boundary_point = 10;
        }
        else{
            save_boundary_point = 40;
        }
        for(int i=0;i<lefts.size();i++)
        {
            if(lefts[i].x<=10 && left_lose==false)
            {
                left_lose =true; //边界只要有丢线点就为ture
                if(lefts[i+10].x<=10 && lefts[i+20].x<=10 && lefts[i+30].x<=10 && lefts[i+40].x<=10 && lefts[i+60].x<=10){
                left_boundary =i;
                lefts.erase(lefts.begin()+left_boundary+save_boundary_point,lefts.end());
                break;
                }
            }
        }
        for(int i=0;i<rights.size();i++)
        {
            if(rights[i].x>=310&&right_lose==false)
            {
                right_lose =true;
                if(rights[i+10].x>=310 && rights[i+20].x>=310 && rights[i+30].x>=310 && rights[i+40].x>=310 && rights[i+60].x>=310){
                    right_boundary =i;
                    rights.erase(rights.begin()+right_boundary+save_boundary_point,rights.end());
                    break;
                }
            }

        }
                if(lefts[0].x<=10&&lefts[(int)lefts.size()/2].x<=10&&lefts[lefts.size()-1].x<=10)
                {
                    left_lose_complete = true;
                }
                if(rights[0].x>=310&&rights[(int)rights.size()/2].x>=310&&rights[rights.size()-1].x>=310)
                {
                    right_lose_complete = true;
                }
        // cout<<"右"<<rights[rights.size()-1].x - lefts[lefts.size()-1].x<<endl;
        // cout<<"左"<<lefts[lefts.size()-1].y<<endl;
}

 /************************************************
函数名：Left_right_boundary_deal
功  能：左右边线处理
参  数：无
返回值：void
************************************************/
void Left_right_boundary_deal()
{
    /* 对原始的赛道信息进行处理*/
    if(lefts.size()>0 && rights.size()>0)
    {
        for(int j=line_index_R; j>0; j--){  // 外层循环控制行索引j
            bool found = false;  // 标记是否已找到该行的点
            for(int i = 0; i<rights.size(); i++) {  // 内层循环遍历点
                if(rights[i].y == j-1 && !found) {  // 检查点是否在行j-1上，且未找到过
                    rights_now.push_back(Point(rights[i].x+1, rights[i].y));  // 添加点到新集合
                    found = true;  // 标记已找到
                    break;  // 终止内层循环，继续处理下一行
                }
            }
            if(j <= 10) {  // 终止条件（可根据需求调整）
                break;
            }
        }

        for(int j=line_index_L; j>0; j--){  // 外层循环控制行索引j
            bool found = false;  // 标记是否已找到该行的点
            for(int i = 0; i<lefts.size(); i++) // 内层循环遍历点
            {
                if(lefts[i].y == j-1 && !found) // 检查点是否在行j-1上，且未找到过
                {
                    lefts_now.push_back(Point(lefts[i].x+1, lefts[i].y));  // 添加点到新集合
                    found = true;  // 标记已找到
                    break;  // 终止内层循环，继续处理下一行
                }
            }
            if(j <= 10) {  // 终止条件（可根据需求调整）
                break;
            }
        }
    }
}
 /************************************************
函数名：Get_mid_line
功  能：得到中线数组
参  数：无
返回值：void
************************************************/
void Get_mid_line()
{
vector<Point> leftBezier = fitBezierCurve(lefts_now);
vector<Point> rightBezier = fitBezierCurve(rights_now);
     /* 生成中线 */
     mids.clear();
     int maxY = img_row - cut_down - 1;
     int minY = 0;
     int default_width = 120; // 根据实际赛道宽度调整

     for (int y = maxY; y >= minY; --y) {
         // 查找左右边线在该y位置的x坐标
         auto findX = [y](const vector<Point>& curve) -> int {
             for (size_t i = 1; i < curve.size(); ++i) {
                 if (curve[i].y == y) return curve[i].x;
                 if ((curve[i-1].y > y && curve[i].y < y) ||
                    (curve[i-1].y < y && curve[i].y > y)) {
                     // 线性插值
                     double t = (y - curve[i-1].y) / double(curve[i].y - curve[i-1].y);
                     return curve[i-1].x + t * (curve[i].x - curve[i-1].x);
                 }
             }
             return -1;
         };

         int x_left = findX(leftBezier);
         int x_right = findX(rightBezier);

         // 中线计算策略
         if (x_left != -1 && x_right != -1) {
             mids.emplace_back((x_left + x_right)/2, y);
         }
         else if (x_left != -1) {
             // 使用左侧边线推算中线
             int width = default_width;
             if (y < trackwidth.size()) width = trackwidth[y];
             mids.emplace_back(x_left + width/2, y);
         }
         else if (x_right != -1) {
             // 使用右侧边线推算中线
             int width = default_width;
             if (y < trackwidth.size()) width = trackwidth[y];
             mids.emplace_back(x_right - width/2, y);
         }
     }

     if(!mids.empty()){
        medianFilter(mids, 3); // 3点中值滤波
    }

    }


    void transformToIPM(vector<Point>& left, vector<Point>& right, vector<Point>& ipmleft, vector<Point>& ipmright)
    {
        // 转换坐标为Point2f格式
        vector<Point2f> lefts2f, rights2f;
        for (const auto& pt : left) {
            lefts2f.emplace_back(pt.x, pt.y);
        }
        for (const auto& pt : right) {
            rights2f.emplace_back(pt.x, pt.y);
        }

        // 执行透视变换
        if (!lefts2f.empty())
            perspectiveTransform(lefts2f, lefts2f, M);
        if (!rights2f.empty())
            perspectiveTransform(rights2f, rights2f, M);

        // 转换回整数坐标并过滤越界点
        ipmleft.clear();
        ipmright.clear();
        for (const auto& pt : lefts2f) {
            if (pt.x >= 0 && pt.x < dstSize.width && pt.y >= 0 && pt.y < dstSize.height)
                ipmleft.emplace_back(cvRound(pt.x), cvRound(pt.y));
        }
        for (const auto& pt : rights2f) {
            if (pt.x >= 0 && pt.x < dstSize.width && pt.y >= 0 && pt.y < dstSize.height)
                ipmright.emplace_back(cvRound(pt.x), cvRound(pt.y));
        }



        //计算IPM后的赛道宽度
        // ipm_trackwidth.clear();
        // size_t minSize = std::min(lefts_ipm.size(), rights_ipm.size());
        // for (size_t i = 0; i < minSize; ++i) {
        //     if (lefts_ipm[i].y == rights_ipm[i].y) {
        //         int width = rights_ipm[i].x - lefts_ipm[i].x;
        //         // cout<<"逆透视像素点：" << width<<endl;
        //         ipm_trackwidth.push_back(width);
        //     }
        // }
        // cout<<"右边点的数量："<<rights_ipm.size()<<endl;
        // cout<<"左边点的数量："<<lefts_ipm.size()<<endl;


    }

void SingleSide_processed(vector<Point>& LeftsideContour, vector<Point>& Leftprocessed, vector<Point>& RightsideContour, vector<Point>& Rightprocessed) {

    // 预处理流程
    Leftprocessed = smoothContour(LeftsideContour,3);
    Leftprocessed = resampleEquidistant(Leftprocessed, sample_dist_pixels);
    Rightprocessed = smoothContour(RightsideContour,3);
    Rightprocessed = resampleEquidistant(Rightprocessed, sample_dist_pixels);
}

void generateCenter(const vector<Point>& processed,bool useLeft, int approx_num,float Width)
{
        ipm_mids.clear();
        for (size_t i = 0; i < processed.size(); ++i)
        {
                int prev = max(0, (int)i - approx_num);
                int next = min((int)processed.size()-1, (int)i + approx_num);

                Point2f tangent(
                    processed[next].x - processed[prev].x,
                    processed[next].y - processed[prev].y
                );
                // 归一化和法线计算
                float length = norm(tangent);
                if (length < 1e-5) tangent = Point2f(1, 0);
                else tangent /= length;

                Point2f normal = useLeft ? Point2f(-tangent.y, tangent.x)
                                    : Point2f(tangent.y, -tangent.x);
                Point midPt(
                    processed[i].x + normal.x * Width * 0.5f,
                    processed[i].y + normal.y * Width * 0.5f
                );
                if(my_equal(track_info.subtype,"CROSS_BEGIN"))
                {
                    if(Lpt0_found&&Lpt1_found)
                    {
                        if(midPt.y < (LeftDownAnglePoint.y + RightDownAnglePoint.y)/2)//十字1截断
                        {
                            break;
                        }
                        else ipm_mids.push_back(midPt);
                    }
                    else if(Lpt0_found&&!Lpt1_found)
                    {
                        if(midPt.y < (LeftDownAnglePoint.y))//十字1截断
                        {
                            break;
                        }
                        else ipm_mids.push_back(midPt);
                    }
                    else if(!Lpt0_found&&Lpt1_found)
                    {
                        if(midPt.y < (RightDownAnglePoint.y))//十字1截断
                        {
                            break;
                        }
                        else ipm_mids.push_back(midPt);
                    }
                    else
                    {
                        if(midPt.y <(LeftDownAnglePoint.y + RightDownAnglePoint.y)/2)//十字1截断
                        {
                            break;
                        }
                        else ipm_mids.push_back(midPt);
                    }
                }
                else if(my_equal(track_info.subtype,"CROSS_IN"))
                {
                    if(Cross_IN_state == 1)
                    {
                        if((left_ipm_supplement[0].y + right_ipm_supplement[0].y)/2 - 4 >= midPt.y)//截掉不需要的逆透视点
                        {
                            ipm_mids.push_back(midPt);
                        }
                    }
                    else if(Cross_IN_state == 2)
                    {
                        if(right_ipm_supplement[0].y - 4 >= midPt.y)//截掉不需要的逆透视点
                        {
                            ipm_mids.push_back(midPt);
                        }
                    }
                    else if(Cross_IN_state == 3)
                    {
                        if(left_ipm_supplement[0].y - 4 >= midPt.y)//截掉不需要的逆透视点
                        {
                            ipm_mids.push_back(midPt);
                        }
                    }
                }
                else ipm_mids.push_back(midPt);
        }
    if(!ipm_mids.empty())
    {
        //三角滤波
        ipm_mids = smoothContour(ipm_mids,3);
    }
}

void generateIPMCenterLine(const vector<Point>&lefts_ipm_processed,const vector<Point>& rights_ipm_processed,float avgWidth)
{
    // 根据决策结果选择生成方式
    if (use_left_for_center)
    {
        generateCenter(lefts_ipm_processed,true,10,avgWidth);
    }
    else if (use_right_for_center)
    {
        generateCenter(rights_ipm_processed,false,10,avgWidth);
    }

}


/************************************************
函数名：cal_error
功  能：拟合中线并计算中线误差
参  数：void
返回值：void
************************************************/
void cal_error()
{
    //1.前轮轴心对应的坐标
    const Point fixed_start(158,220);
    //2. 找最近点(起始点中线归一化)
    int closest_idx = 0;
            double min_dist = numeric_limits<double>::max();//变量初始化最大化
            for (int i = 0; i < ipm_mids.size(); ++i) {
                float dx = ipm_mids[i].x - fixed_start.x;
            float dy = ipm_mids[i].y - fixed_start.y;
            float dist = sqrt(dx * dx + dy * dy);
                if (dist < min_dist) {
                    min_dist = dist;
                    closest_idx = i;
                }
            }
     // 中线有点，同时最近点不是最后几个点
    if(closest_idx>=0&&ipm_mids.size()-closest_idx>=3){
        ipm_mids[closest_idx].x=fixed_start.x;
        ipm_mids[closest_idx].y=fixed_start.y;
        //预处理
        ipm_mids.erase(ipm_mids.begin(), ipm_mids.begin() + closest_idx);
        // 后处理 等距采样（转换为物理距离）
        ipm_mids = resampleEquidistant(ipm_mids, sample_dist_pixels);
        // 近预锚点位置
        if(my_equal(track_info.subtype,"exiting"))
        {
            look_head = 0.25;
        }
        if(my_equal(track_info.subtype,"inside")||my_equal(track_info.subtype,"enter"))
        {
            look_head = 0.6;
        }
        else if(my_equal(track_info.maintype,"obstacle"))
        {
            look_head = 0.45;
        }
        else look_head = 0.6;
        aim_idx_near = limitToRange(round(look_head / sample_dist), 0, ipm_mids.size() - 1);
        float dx_near = (float)(ipm_mids[aim_idx_near].x - fixed_start.x);
        float dy_near = (float)(fixed_start.y - ipm_mids[aim_idx_near].y + 0.2 * pixel_per_meter);
        float dn_near = sqrt(dx_near * dx_near + dy_near * dy_near);
        float pure_angle = -atanf(pixel_per_meter * 2 * 0.2 * dx_near / dn_near / dn_near) / PI * 180;
        pure_angle = FlimitToRange(pure_angle,-33.0f,33.0f);
        // cout<<"转向角"<<pure_angle<<endl;
        track_error = pure_angle;
    }

}
/************************************************
函数名：cal_angle
功  能：计算边线各点角度
参  数：void
返回值：void
************************************************/
void cal_angle()
{
    angle_out_left  = local_angle_points(lefts_ipm_processed,  (int) round(angle_dist / sample_dist));
    angle_out_right = local_angle_points(rights_ipm_processed,  (int) round(angle_dist / sample_dist));
    angle_out_lefts  = nms_angle(angle_out_left, (int) round(angle_dist / sample_dist) * 2 + 1);
    angle_out_rights = nms_angle(angle_out_right, (int) round(angle_dist / sample_dist) * 2 + 1);
}
/************************************************
函数名：makeDecision
功  能：斜率变化决策
参  数：void
返回值：void
************************************************/
void makeDecision(const vector<Point>&lefts_ipm,const vector<Point>& rights_ipm)
{
    // 计算累积斜率变化
    left_accum = calculateAccumulatedSlope(lefts_ipm, true, 5);
    right_accum = calculateAccumulatedSlope(rights_ipm, false, 5);
    // cout<<"左边累加斜率"<<left_accum<<endl;
    // cout<<"右边累加斜率"<<right_accum<<endl;
    // 决策逻辑
    if (left_accum < accum_threshold_left) {
        use_left_for_center = true;
        use_right_for_center = false;
    }
    if (right_accum > accum_threshold_right) {
        use_right_for_center = true;
        use_left_for_center = false;
    }
}
/************************************************
函数名：fitBezierCurve
功  能：贝塞尔曲线拟合函数
参  数：const vector<Point>& points
返回值：void
************************************************/
vector<Point> fitBezierCurve(const vector<Point>& points) {
        vector<Point> bezierPoints;
        if (points.size() < 4) return points;

        // 控制点选取策略：首尾点 + 中间特征点
        Point P0 = points.front();
        Point P3 = points.back();

        // 找中间两个控制点（可根据实际情况调整选取策略）
        int n = points.size();
        Point P1 = points[n/3];
        Point P2 = points[2*n/3];

        // 生成贝塞尔曲线点
        for (double t = 0.0; t <= 1.0; t += 0.02) {
            double x = pow(1-t,3)*P0.x + 3*pow(1-t,2)*t*P1.x + 3*(1-t)*pow(t,2)*P2.x + pow(t,3)*P3.x;
            double y = pow(1-t,3)*P0.y + 3*pow(1-t,2)*t*P1.y + 3*(1-t)*pow(t,2)*P2.y + pow(t,3)*P3.y;
            bezierPoints.emplace_back(round(x), round(y));
        }

        // 按y坐标降序排序
        sort(bezierPoints.begin(), bezierPoints.end(),
            [](const Point& a, const Point& b){ return a.y > b.y; });

        return bezierPoints;
    }
/************************************************
函数名：medianFilter
功  能：中值滤波函数
参  数：vector<Point>& points, int window_size
返回值：void
************************************************/
void medianFilter(vector<Point>& points, int window_size) {
    vector<Point> filtered;
    for(size_t i=1; i<points.size()-1; i++) {
        vector<int> xs, ys;
        for(int j=-window_size/2; j<=window_size/2; j++) {
            int idx = i + j;
            if(idx >=0 && idx<points.size()){
                xs.push_back(points[idx].x);
                ys.push_back(points[idx].y);
            }
        }
        sort(xs.begin(), xs.end());
        sort(ys.begin(), ys.end());
        filtered.emplace_back(xs[xs.size()/2], ys[ys.size()/2]);
    }
    points = filtered;
}
/************************************************
函数名：smoothContour
功  能：三角平滑滤波
参  数：const vector<Point>& contour, int kernel_size
返回值：vector<Point>
************************************************/
vector<Point> smoothContour(const vector<Point>& contour, int kernel_size) {
    vector<Point> smoothed;
    if (contour.empty()) return smoothed;

    // 验证奇数核
    assert(kernel_size % 2 == 1);
    const int half_k = kernel_size / 2;
    const int total_weight = (half_k + 1) * (half_k + 1); // 权重归一化系数

    for (int i = 0; i < contour.size(); ++i) {
        double x_sum = 0, y_sum = 0;

        // 三角加权累加
        for (int j = -half_k; j <= half_k; ++j) {
            const int idx = limitToRange(i + j, 0, static_cast<int>(contour.size()) - 1);
            const int weight = half_k + 1 - abs(j); // 三角权重计算

            x_sum += contour[idx].x * weight;
            y_sum += contour[idx].y * weight;
        }

        // 精确归一化
        smoothed.emplace_back(
            static_cast<int>(round(x_sum / total_weight)),
            static_cast<int>(round(y_sum / total_weight))
        );
    }
    return smoothed;
}

/************************************************
函数名：resampleEquidistant
功  能：等距采样
参  数：const vector<Point>& contour, float dist（非距离，而是像素点）
返回值：vector<Point>
************************************************/
vector<Point> resampleEquidistant(const vector<Point>& contour, float dist) {
    vector<Point> resampled;
    // 边界检查：空轮廓或无效距离直接返回原数据
    if (contour.empty() || dist <= 0.001f) return contour;

    float remain = 0.0f;  // 从上一段线段剩余的待采样距离
    resampled.push_back(contour[0]);  // 始终保留原始起点

    // 遍历原始轮廓的每一段线段
    for (size_t i = 0; i < contour.size() - 1; i++) {
        const Point& p0 = contour[i];    // 当前线段起点
        const Point& p1 = contour[i+1];  // 当前线段终点

        // 计算线段长度和方向向量
        float dx = p1.x - p0.x;
        float dy = p1.y - p0.y;
        float seg_len = sqrt(dx*dx + dy*dy);  // 线段欧氏长度

        // 处理退化线段（防止除零错误）
        if (seg_len < 1e-5f) continue;

        // 单位化方向向量，用于后续插值计算
        dx /= seg_len;
        dy /= seg_len;

        float to_process = seg_len;  // 当前线段待处理的总长度
        float pos = remain;          // 从剩余距离开始处理

        // 在当前线段上生成等距点
        while (pos <= to_process) {
            // 计算当前位置在线段上的比例(0~1)
            float ratio = pos / seg_len;
            // 线性插值生成新点
            float nx = p0.x + ratio * dx * seg_len;  // 等价于p0.x + ratio * (p1.x - p0.x)
            float ny = p0.y + ratio * dy * seg_len;  // 等价于p0.y + ratio * (p1.y - p0.y)

            resampled.emplace_back(nx, ny);  // 添加新采样点
            pos += dist;  // 移动到下一个采样位置
        }

        // 计算剩余距离，用于下一段线段的起始偏移
        remain = pos - to_process;  // 可能为正（有剩余）或负（不足一个完整步长）
    }

    // 确保包含原始终点（处理最后一段可能不足dist的情况）
    const Point& last = contour.back();
    if (resampled.back().x != last.x || resampled.back().y != last.y) {
        resampled.push_back(last);
    }

    return resampled;
}
/************************************************
函数名：calculateAccumulatedSlope
功  能：计算边线的累加斜率
参  数：const vector<Point>& contour, bool isLeft
返回值：float
************************************************/
//计算边线的累加斜率
float calculateAccumulatedSlope(const vector<Point>& contour, bool isLeft, int approx_num) {
    if (contour.size() < window_size_slopes) return 0.0f;
    vector<float> slopes;
    // 计算原始斜率序列
    limitToRange(approx_num, 0, contour.size());
    for (size_t i = window_size_slopes+1; i < contour.size(); i++) {
        float dx = contour[i].x - contour[i-approx_num].x;
        float dy = contour[i].y - contour[i-approx_num].y;
        slopes.push_back((abs(dx) > 1e-5) ? (dy / dx) : 0.0f);
    }
    // 计算滑动窗口累积变化
    float max_accum = 0.0f;
    float current_accum = 0.0f;
    for (size_t i = 1; i < slopes.size(); ++i) {
        // float delta = slopes[i] - slopes[i-1];
        float delta = slopes[i] ;
        // 根据边线类型和位置调整差分值
        float adjusted_delta = delta;
          // 根据边线位置调整方向判断
          if (isLeft) {
            // 左边线应关注右侧转折（x递增加速）
            adjusted_delta += (contour[i].x > mid) ? delta : -delta;
        } else {
            // 右边线应关注左侧转折（x递减加速）
            adjusted_delta += (contour[i].x < mid) ? delta : -delta;
        }
        // 累积调整后的变化量
        current_accum += adjusted_delta;
        // 记录最大累积值
        if (abs(current_accum) > abs(max_accum)) {
            max_accum = current_accum;
        }
    }
    return max_accum;
}

/************************************************
函数名：local_angle_points
功  能：计算点集局部角度变化率
参  数：const vector<Point>& contour, bool isLeft
返回值：vector<float>
************************************************/
// 点集局部角度变化率
// local_angle_points 用于计算二维点集 pts_in 中每个点的局部角度变化率（即当前点与其前后相邻点的方向变化角度）
// 结果存储在 angle_out 数组中
// 正值表示逆时针旋转，负值表示顺时针旋转
vector<float> local_angle_points(const vector<Point>& pts_in, int dist) {
    int num = pts_in.size();
    vector<float> angle_out(num, 0.0f); // 初始化输出数组，边界点默认为0
    for (int i = 0; i < num ; i++) { // 跳过边界点（i=0 和 i=num-1）
        // 前向向量（从 i-dist 指向 i）
        if (i <= 10 || i >= num - 2) {
            angle_out[i] = 0;
            continue;
        }
        int prev_idx = limitToRange(i - dist, 10, num - 1);
        float dx1 = pts_in[i].x - pts_in[prev_idx].x;
        float dy1 = pts_in[i].y - pts_in[prev_idx].y;
        float dn1 = sqrtf(dx1 * dx1 + dy1 * dy1);

        // 后向向量（从 i 指向 i+dist）
        int next_idx = limitToRange(i + dist, 0,num - 1);
        float dx2 = pts_in[next_idx].x - pts_in[i].x;
        float dy2 = pts_in[next_idx].y - pts_in[i].y;
        float dn2 = sqrtf(dx2 * dx2 + dy2 * dy2);
        // 归一化方向向量（避免除以零）
            float c1 = dx1 / dn1;
            float s1 = dy1 / dn1;
            float c2 = dx2 / dn2;
            float s2 = dy2 / dn2;

            // 计算两向量的夹角（叉积和点积的atan2）
            angle_out[i] = atan2f(c1 * s2 - c2 * s1, c2 * c1 + s2 * s1);
        // 如果 dn1 或 dn2 为0，angle_out[i] 保持默认值0
    }

    return angle_out;
}
/************************************************
函数名：nms_angle
功  能：计算点集局部角度变化率
参  数：const vector<float>& angle_in, int kernel
返回值：vector<float>
************************************************/
// 角度变化率非极大抑制
// 实现了对角度变化率数组 angle_in 的非极大抑制（Non-Maximum Suppression, NMS），
// 目的是保留局部极值点（角度变化最显著的点），抑制非极大值点。
vector<float> nms_angle(const vector<float>& angle_in, int kernel) {
    assert(kernel % 2 == 1);  // 确保 kernel 是奇数
    int num = angle_in.size();
    int half = kernel / 2;    // 计算半宽（如 kernel=5 → half=2）
    vector<float> angle_out(num, 0.0f); // 初始化输出

    for (int i = 0; i < num; i++) {
        angle_out[i] = angle_in[i];  // 默认保留原值
        // 遍历邻域内的所有点
        for (int j = -half; j <= half; j++) {
            int neighbor_idx = limitToRange(i + j, 0, num - 1);
            // 如果邻域内存在比当前点更大的绝对值，则抑制当前点
            if (fabs(angle_in[neighbor_idx]) > fabs(angle_out[i])) {
                angle_out[i] = 0;
                break;  // 一旦发现更大值，立即退出循环
            }
        }
    }
    return angle_out;
}
/************************************************
函数名：find_corners
功  能：寻找角点
参  数：void
返回值：void
************************************************/
void find_corners() {
    // 识别L拐点
    Lpt0_found = Lpt1_found = false;
    is_straight0 = is_straight1 = false;
    int leftsize = ipm_boundary_num_get(true);
    int rightsize = ipm_boundary_num_get(false);
    left_straight_accum = straight_accum_get(lefts_ipm_processed,10);
    right_straight_accum = straight_accum_get(rights_ipm_processed,10);
    is_straight0 = lefts_ipm_processed.size() > 1. / sample_dist; // 边线点数超过1米采样距离视为直道
    is_straight1 = rights_ipm_processed.size()  > 1. / sample_dist; // 直道条件：边线点数需覆盖至少1米（1.0/sample_dist）
    // straight_angle_out_left_size = angle_out_lefts.size()*0.8;
    // straight_angle_out_right_size = angle_out_rights.size()*0.8;
    if(left_straight_accum && right_straight_accum)
    {
        left_straight_accum =false;
        right_straight_accum = false;
        straight_speedup = true;
    }
    if(my_equal(track_info.maintype,"charge")||my_equal(track_info.maintype,"cater"))
    {
        is_straight0 = lefts_ipm_processed.size() > 0.8/sample_dist; // 边线点数超过1米采样距离视为直道
        is_straight1 = rights_ipm_processed.size()  > 0.8/ sample_dist; // 直道条件：边线点数需覆盖至少1米（1.0/sample_dist）
        straight_angle_out_left_size = angle_out_lefts.size()*0.6;
        straight_angle_out_right_size = angle_out_rights.size()*0.6;
    }
    //左边线没发生截断 且 左边线斜率 满足近似直线
    if(is_straight0){
        for(int i = 0; i < angle_out_left.size(); i++){
            //只要边界内有点的角度大于10度则认为不是直道
            if(fabs(angle_out_left[i]) >= (10. /180 *PI)){
                is_straight0 = false;
                break;
            }
            else{
                is_straight0 = true;
            }
        }
    }
    if(is_straight1)
    {
        for(int i = 0; i<angle_out_right.size();i++)
        {
            if(fabs(angle_out_right[i]) >= (10. /180 *PI))
            {
                is_straight1 = false;
                break;
            }
            else
            {
                is_straight1 = true;
            }
        }
    }
    // if(is_straight0){
    //     cout<<"左直道"<<endl;
    // }
    // 处理左边线（leftsize）
    for (int i = 5; i < leftsize; i++) {
        if (angle_out_lefts[i] == 0) continue; // 跳过无效角度点（边界点）

        int im1 = limitToRange(i - (int)round(angle_dist / sample_dist), 0, (int)lefts_ipm_processed.size() - 1);
        int ip1 = limitToRange(i + (int)round(angle_dist / sample_dist), 0, (int)lefts_ipm_processed.size() - 1);

        // 计算当前点的角度置信度（与邻近点对比）
        float conf = fabs(angle_out_left[i]) - (fabs(angle_out_left[im1]) + fabs(angle_out_left[ip1])) / 2;

        // L角点阈值（60°~115°）环岛（50°~130°）
        if(my_equal(track_info.maintype,"Left Ring")||my_equal(track_info.maintype,"Right Ring"))
        {
            if (!Lpt0_found && 50. / 180. * PI < conf && conf < 130. / 180. * PI && i < 0.8 / sample_dist) { //80cm以内的点 度数在70-140之间
                Lpt0_rpts0s_id = i;
                Lpt0_found = true;
            }
        }
        else if(my_equal(track_info.maintype,"cater"))
        {
            if (!Lpt0_found && 60. / 180. * PI < conf && conf < 140. / 180. * PI && i < 0.8 / sample_dist) { //80cm以内的点 度数在70-140之间
                Lpt0_rpts0s_id = i;
                Lpt0_found = true;
            }

        }
        else
        {
            // cout<<conf/ PI*180.<<endl;
           if (!Lpt0_found && 60. / 180. * PI < conf && conf < 115. / 180. * PI && i < 0.8 / sample_dist) { //80cm以内的点 度数在70-140之间
            Lpt0_rpts0s_id = i;
            Lpt0_found = true;
           }
        }

        // 如果已找到关键点且非直道，提前退出循环
        if (Lpt0_found && !is_straight0) break;
    }

    // 处理右边线（rightsize）
    for (int i = 5; i < rightsize; i++) {
        if (angle_out_rights[i] == 0) continue; // 跳过无效角度点（边界点）
        // cout<<angle_out_right[i]*180./PI<<endl;
        int im1 = limitToRange(i - (int)round(angle_dist / sample_dist), 0, (int)rights_ipm_processed.size() - 1);
        int ip1 = limitToRange(i + (int)round(angle_dist / sample_dist), 0, (int)rights_ipm_processed.size() - 1);

        float conf = fabs(angle_out_right[i]) - (fabs(angle_out_right[im1]) + fabs(angle_out_right[ip1])) / 2;
         // L角点阈值（60°~115°）环岛（50°~130°）
         if(my_equal(track_info.maintype,"Left Ring")||my_equal(track_info.maintype,"Right Ring"))
         {
             if (!Lpt1_found && 50. / 180. * PI < conf && conf < 130. / 180. * PI && i < 0.8 / sample_dist) {
                 Lpt1_rpts1s_id = i;
                 Lpt1_found = true;
             }
         }
         else if(my_equal(track_info.maintype,"cater"))
         {
             if (!Lpt1_found && 60. / 180. * PI < conf && conf < 140. / 180. * PI && i < 0.8 / sample_dist) {
                 Lpt1_rpts1s_id = i;
                 Lpt1_found = true;
             }
         }
         else
         {
             if (!Lpt1_found && 60. / 180. * PI < conf && conf < 140. / 180. * PI && i < 0.8 / sample_dist) {
             Lpt1_rpts1s_id = i;
             Lpt1_found = true;
             }
         }
        if (Lpt1_found && !is_straight1) break;
    }
    //如果是普通赛道状态
    if(my_equal(track_info.maintype,"base"))
    {
        if(lefts[0].x <= left_side + 2 && Lpt0_found)
        {
            Lpt0_found = false;
        }
        if(rights[0].x >= right_side - 2 && Lpt1_found)
        {
            Lpt1_found = false;
        }
    }
    // L点二次检查（验证拐点间距和路径张开特性）
    if (Lpt0_found && Lpt1_found) {
        // 计算左右拐点间距
        float dx = lefts_ipm_processed[Lpt0_rpts0s_id].x - rights_ipm_processed[Lpt1_rpts1s_id].x;
        float dy = lefts_ipm_processed[Lpt0_rpts0s_id].y - rights_ipm_processed[Lpt1_rpts1s_id].y;
        float dn = sqrtf(dx * dx + dy * dy);

        // 检查是否在标准赛道宽度范围内（0.45±0.15米）
        if (fabs(dn - 0.45 * pixel_per_meter) < 0.15 * pixel_per_meter) {
            // 检查拐点后50个点的路径张开情况
            int next0 = limitToRange(Lpt0_rpts0s_id + 50, 0, (int)lefts_ipm_processed.size() - 1);
            int next1 = limitToRange(Lpt1_rpts1s_id + 50, 0, (int)rights_ipm_processed.size() - 1);

            float dwx = lefts_ipm_processed[next0].x - rights_ipm_processed[next1].x;
            float dwy = lefts_ipm_processed[next0].y - rights_ipm_processed[next1].y;
            float dwn = sqrtf(dwx * dwx + dwy * dwy);

            // 验证路径张开方向（左线向左，右线向右）且间距扩大
            bool is_valid_L_corner = (
                dwn > 0.7 * pixel_per_meter &&
                lefts_ipm_processed[next0].x < lefts_ipm_processed[Lpt0_rpts0s_id].x &&
                rights_ipm_processed[next1].x > rights_ipm_processed[Lpt1_rpts1s_id].x
            );

            if (!is_valid_L_corner) {
                Lpt0_found = Lpt1_found = false;
            }
        } else {
            Lpt0_found = Lpt1_found = false;
        }
    }
    if(Lpt0_found){
        LeftDownAnglePoint = lefts_ipm_processed[Lpt0_rpts0s_id];
    }
    if(Lpt1_found){
        RightDownAnglePoint = rights_ipm_processed[Lpt1_rpts1s_id];
    }
}
/************************************************
函数名：ipm_boundary_num_get
功  能：获取边界在中线偏向内侧的一个点集数量
参  数：void
返回值：void
************************************************/
int ipm_boundary_num_get(bool isleft){
    int k = 0;
    if(isleft){
        k = lefts_ipm_processed.size();
        if(my_equal(track_info.maintype,"base") && lefts[lefts.size()-1].x >310){
            for(int i = 0; i < lefts_ipm_processed.size(); i++){
                if(lefts_ipm_processed[i].x >= img_col/2){
                    k = i;
                    break;
                }
            }
        }
    }
    else{
        k = rights_ipm_processed.size();
        if(my_equal(track_info.maintype,"base") && rights[rights.size()-1].x < 10){
            for(int i = 0; i < rights_ipm_processed.size(); i++){
                if(rights_ipm_processed[i].x <= img_col/2){
                    k = i;
                    break;
                }
            }
        }
    }
    return k;
}
/************************************************
函数名：straight_accum_get
功  能：计算边线数组的累加斜率（大于140则退出）
参  数：void
返回值：void
************************************************/
bool straight_accum_get(const vector<Point>& contour, int approx_num)
{
    bool straight_accum  = false;
    vector<float> slopes;
    // 计算原始斜率序列
    for (size_t i = 1+approx_num; i < contour.size(); i++) {
        float dx = contour[i].x - contour[i-approx_num].x;
        float dy = contour[i].y - contour[i-approx_num].y;
        slopes.push_back((abs(dx) > 1e-5) ? (dy / dx) : 0.0f);
    }
    // 计算滑动窗口累积变化
    float max_accum = 0.0f;
    float current_accum = 0.0f;
    for (size_t i = 1; i < slopes.size(); ++i) {
        current_accum += slopes[i];
        // 记录最大累积值
        if (fabs(current_accum) > fabs(max_accum)) {
            max_accum = current_accum;
        }
            if(fabs(max_accum)>=100){
            straight_accum  = true;
            break;
             }

    }
    return straight_accum;
}
 /************************************************
函数名：Bridge_boundary_deal
功  能：坡道左右搜线原始边线处理
参  数：无
返回值：void
************************************************/
void Bridge_boundary_deal(uint8_t Bridge_cut_y)
{
    uint8_t Bridge_cut_point;
    /* 对原始的赛道信息进行处理*/
    if(lefts.size()>0 && rights.size()>0)
    {
            for(int i = 0; i<lefts.size(); i++) {  // 内层循环遍历点
                if(lefts[i].y <= Bridge_cut_y ) {
                    Bridge_cut_point = i;
                    lefts.erase(lefts.begin()+Bridge_cut_point,lefts.end());
                    break;  // 终止内层循环，继续处理下一行
                }
            }
            for(int i = 0; i<rights.size(); i++) {  // 内层循环遍历点
                if(rights[i].y <= Bridge_cut_y ) {
                    Bridge_cut_point = i;
                    rights.erase(rights.begin()+Bridge_cut_point,rights.end());
                    break;  // 终止内层循环，继续处理下一行
                }
            }
    }
}
/************************************************
函数名：bridge_generateCenter
功  能：生成中线（左右边线拟合）
参  数：无
返回值：vector<Point>& LeftsideContour, vector<Point>& Leftprocessed, vector<Point>& RightsideContour, vector<Point>& Rightprocessed
************************************************/
void bridge_generateCenter(const vector<Point>& left_processed,const vector<Point>& right_processed)
{
        ipm_mids.clear();
        uint16_t mid_size ;
        mid_size  = get_min(left_processed.size(),right_processed.size());
        for (size_t i = 0; i <mid_size; ++i)
        {
            ipm_mids[i].x = (left_processed[i].x + right_processed[i].x )/2;
            ipm_mids[i].y = (left_processed[i].y + right_processed[i].y )/2;
            ipm_mids.push_back(Point(ipm_mids[i].x, ipm_mids[i].y));
        }
        if(!ipm_mids.empty())
        {
            //三角滤波
            ipm_mids = smoothContour(ipm_mids,3);
        }
}
//私有成分：class内部消耗
private:
    int straight_angle_out_left_size;
    int straight_angle_out_right_size;
};
