// #pragma once
#include "tracking.cpp"
#include "../../include/common.hpp"

using namespace std; //创建名称空间
using namespace cv;

class Cross
{
    //公共类：
public:
    bool supplementleftfound = false;//找到左侧远端线
    bool supplementrightfound = false;//找到右侧远端线
    int dir_L,dir_R;
    int last_lostbottom_Left = 0;
    int last_lostbottom_Right = 0;
    int CrossLastL0 = 0;
    int CrossLastR0 = 0;
    bool findleftenable = true;
    bool findrightenable = true;
    bool crosszero = false;
    bool FarflagL = false;
    bool FarflagR = false;
  enum CrossStep
    {
        None = 0, //非十字状态
        CROSS_BEGIN,//十字起始 近端巡线
        CROSS_IN,//十字中 远端巡线
    };

    CrossStep crossstep = CrossStep::None;
/************************************************
函数名：tell_cross_step
功  能：得到十字状态
参  数：void
返回值：void
************************************************/
  string tell_cross_step()
  {
      string res;
      switch (crossstep)
      {
        case CrossStep::CROSS_BEGIN:
        res = "CROSS_BEGIN";
        break;

        case CrossStep::CROSS_IN:
        res= "CROSS_IN";
        break;

        default:
        res = "None";
        break;
      }
      return res;
  }

/************************************************
函数名：cross_recognise
功  能：十字识别
参  数：void
返回值：void
************************************************/
  bool cross_recognise(Track *track)
  {
    dir_L = 6;
    dir_R = 2;
    if(crossstep==CrossStep::None)
    {
      //十字识别
      if((track -> Lpt0_found && track -> Lpt1_found ) || (track -> Lpt0_found && !track -> Lpt1_found && track -> right_lossline > 50) || (track -> Lpt1_found && !track -> Lpt0_found && track -> left_lossline>50))
      { //两个拐点都检测到 或单角点且另一侧有超级多的丢线
            crossstep=CrossStep::CROSS_BEGIN;//入十字  此时仅用近线搜线 ，并搜出远端线预备拉线
            print("cross begin");
      }
    }
    else if(crossstep==CrossStep::CROSS_BEGIN)
    {
        Farway_Get_Crossing(track);
      if((supplementleftfound || supplementrightfound) && ((track -> LeftDownAnglePoint.y>165 && track -> Lpt0_found) || (track -> RightDownAnglePoint.y > 165 && track -> Lpt1_found)))
      {
        crossstep=CrossStep::CROSS_IN;
        print("cross in");
      }
    }
    else if(crossstep=CrossStep::CROSS_IN)
    {
        Farway_Get_Crossing(track);
        //1. 处于状态2  2.左右丢线点都不在图像底端 3.有任意一端已经经历了先丢后有 不能直接判丢线为空！如果后面又来个十字你不炸了吗
        if(!crosszero && ((CrossLastL0 < track -> left_side +2 && track -> lefts[0].x >= track -> left_side +2)
            || (CrossLastR0 > track -> right_side -2 && track -> rights[0].x <= track -> right_side -2))){
            crosszero = true;
        }
        if(crosszero && (track -> lefts[0].x > track -> left_side +5) && (track -> rights[0].y < track -> right_side -5) )
        {
            crosszero = false;
            crossstep=CrossStep::None;//出十字 切回正常巡线
            print("cross none");
            findleftenable = true;
            findrightenable = true;
        }
    }
    CrossLastL0 = track -> lefts[0].x;
    CrossLastR0 = track -> rights[0].x;
    if(crossstep)
    {
      return true;
    }
    return false;
  }

/************************************************
函数名：cross_deal
功  能：十字处理
参  数：void
返回值：void
************************************************/
  void cross_deal(Track *track)
  {
    track -> use_left_for_center = false;
    track -> use_right_for_center = false;
    switch (crossstep)
    {
      case CrossStep::CROSS_BEGIN:
        track -> use_right_for_center = true;
        break;
      case CrossStep::CROSS_IN:{
        if(supplementleftfound == true && supplementrightfound == true)
        {//进入十字状态2 且左右远端线均找到
            track->Cross_IN_state = 1;
            track -> use_left_for_center = true;
            track->makeDecision(track -> left_ipm_supplement,track -> right_ipm_supplement);
        }
        else if(supplementleftfound == false && supplementrightfound == true)
        {//十字状态2 仅找到右侧远端线
            track-> Cross_IN_state = 2;
            track -> use_right_for_center = true;
        }
        else if(supplementleftfound == true && supplementrightfound == false)
        {//这个情况与上一情况相反
            track-> Cross_IN_state = 3;
            track -> use_left_for_center = true;
        }
        break;
      }
      default:
        crossstep = CrossStep::None;
        break;
    }
  }

    ///////////////////////////////////远近线处理///////////////////////////////////
//-------------------------------------------------------------------------------------------------------------------
//  @brief      检测到下两拐点后向两边移动30格后向上爬取赛道
//  @return     void
//  @since      v2.0
//  Sample usage:
//-------------------------------------------------------------------------------------------------------------------
    void Farway_Get_Crossing(Track *track)
    {
        int LX0,LY0,LX1,LY1,RX0,RY0,RX1,RY1;
        supplementrightfound = false;
        supplementleftfound = false;
        bool findL = false;//找到左起始点
        bool findR = false;//找到右起始点
                if((track -> Left_LostLine_Bottom.y - last_lostbottom_Left) < -30 && findleftenable
                    && last_lostbottom_Left != 0 && track -> Left_LostLine_Bottom.y != 0)//左下丢线点产生跳变 且和右下丢线点有较大距离时
                {//该特征出现于出十字时若上方有丢线 此时左边不能再搜线 这是为了防止丢线点到上方后还推线导致出现错误的推线决策
                cout<<(last_lostbottom_Left)<<endl;
                    findleftenable = false;
                }
                if((track -> Right_LostLine_Bottom.y - last_lostbottom_Right) < -30 && findrightenable
                    && last_lostbottom_Right != 0 && track -> Right_LostLine_Bottom.y != 0)
                {
                    findrightenable = false;
                }
                if(!findL && findleftenable){
                    for(int i = track -> Left_LostLine_Bottom.y - 3; i >= track -> Left_LostLine_Bottom.y - 123; i--)
                    {
                        if(track -> binaryImg.at<uchar>(i,track -> LeftDownAnglePoint.x - 10) == 255 && track -> binaryImg.at<uchar>(i-1,track -> LeftDownAnglePoint.x - 10) == 0)
                        {
                            track -> left_supplementpoint = Point(track -> LeftDownAnglePoint.x - 10, i);
                            findL = true;
                            break;
                        }

                    }
                }
                if(!findR && findrightenable){
                    for(int i = track -> Right_LostLine_Bottom.y - 3; i >=track -> RightDownAnglePoint.y - 123; i--)
                    {
                        if(track -> binaryImg.at<uchar>(i,track -> RightDownAnglePoint.x + 10) == 255 &&
                            track -> binaryImg.at<uchar>(i-1,track -> RightDownAnglePoint.x + 10) == 0)
                        {
                            track -> right_supplementpoint = Point(track ->RightDownAnglePoint.x + 10, i);
                            findR = true;
                            break;
                        }
                    }
                }
        if(findL)
        {
            for(int j = 0; j < 200; j++)//顺时针
            {
                for(int k = 0; k < 8; k++)
                {
                    LX0 = track -> left_supplementpoint.x + track -> direction[(dir_L+4+k)%8][0];
                    LY0 = track -> left_supplementpoint.y + track -> direction[(dir_L+4+k)%8][1];
                    LX1 = track -> left_supplementpoint.x + track -> direction[(dir_L+4+1+k)%8][0];
                    LY1 = track -> left_supplementpoint.y + track -> direction[(dir_L+4+1+k)%8][1];
                    if(track -> binaryImg.at<uchar>(LY0, LX0) == 0 && track -> binaryImg.at<uchar>(LY1, LX1) == 255)
                    {
                        track -> left_supplement.push_back(track -> left_supplementpoint);
                        track -> Dirction_L = (track -> Dirction_L + 5 + k)%8;
                        track -> left_supplementpoint = Point(LX1, LY1);
                        break;
                    }
                }
            }
        }
        if(findR)
        {
            for(int j = 0; j < 200 ; j++)
            {
                for(int k = 0; k < 8; k++)
                {
                    RX0 = track -> right_supplementpoint.x + track -> direction[(dir_R+4+k)%8][0];
                    RY0 = track -> right_supplementpoint.y + track -> direction[(dir_R+4+k)%8][1];
                    RX1 = track -> right_supplementpoint.x + track -> direction[(dir_R+4+1+k)%8][0];
                    RY1 = track -> right_supplementpoint.y + track -> direction[(dir_R+4+1+k)%8][1];
                    if(track -> binaryImg.at<uchar>(RY0, RX0) == 255 && track -> binaryImg.at<uchar>(RY1, RX1) == 0)
                    {
                    track -> right_supplement.push_back(track -> right_supplementpoint);
                    track -> Dirction_R = (track -> Dirction_R + 5 + k)%8;
                    track -> right_supplementpoint = Point(RX1, RY1);
                    break;
                    }
                }
            }
        }
        if(track -> left_supplement.size()>100){//必须数组足够长才能判为找到远端线 不然如果发生卡线导致数组过短 推线绝对会炸
            supplementleftfound = true;
        }
        if(track -> right_supplement.size()>100){//同时 若发生短暂的两边都没有找到 直接利用上一帧的中线即可 找不到一般只会发生在
            supplementrightfound = true;//离十字上部较远的时候 因为此时远端会比较模糊 容易产生毛刺 故上面提到的情况直接利用上一帧寻直线即可
        }
        last_lostbottom_Left = track -> Left_LostLine_Bottom.y;
        last_lostbottom_Right = track -> Right_LostLine_Bottom.y;
        track -> transformToIPM(track -> left_supplement, track-> right_supplement, track -> left_ipm_supplement, track-> right_ipm_supplement);
        track -> SingleSide_processed(track -> left_ipm_supplement, track -> left_ipm_supplement, track-> right_ipm_supplement, track-> right_ipm_supplement);
    }
};
