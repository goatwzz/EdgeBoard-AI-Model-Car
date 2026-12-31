#include "tracking.cpp"
#include "../../include/common.hpp"

class Ring
{
private:
bool flagL = false;//上一次的左丢线标志
bool flagR = false;//上一次的右丢线标志
bool sideLflag = false;//左边界第一行是否经历了先丢线后有线
bool sideRflag = false;//右边界第一行是否经历了先丢线后有线
bool sideLnum_Enough = false;//左边线数组数量足够多 此后才进行先丢后有的判定
bool sideRnum_Enough = false;//右边线数组数量足够多 此后才进行先丢后有的判定
int LastL0 = 0;//记录上一帧图像的左边界第一行x坐标
int LastR0 = 0;//记录上一帧图像的右边界第一行x坐标
int LastLsize = 0;//记录上一帧图像中左边线的数组长度
int LastRsize = 0;//记录上一帧图像中右边线的数组长度
int LastRightbottomlost = 0;//记录上一次右丢线底部的坐标
int LastLeftbottomlost = 0;//记录上一次左丢线底部的坐标
int L4num = 0;//在状态3时对拐点出现次数进行计数 三次后才认为有效
int R4num = 0;//在状态3时对拐点出现次数进行计数 三次后才认为有效
bool ring_exit_lose  = false;
bool ring_none_start  = false;
public:
    //环岛状态（无、找环、进环、环内、出环、结束）
    enum RingStep
    {
        None = 0,
        Find,
        Entering,
        Inside,
        Exiting,
        Finish
    };
    //环岛类型（左环、右环）
    enum RingType
    {
        No = 0,
        Right,
        Left
    };
    RingStep ringstep = RingStep::None;
    RingType ringtype = RingType::No;
/************************************************
函数名：tell_ring_step
功  能：得到环岛状态
参  数：void
返回值：void
************************************************/
  string tell_ring_step(void)
  {
    string res;
    switch (ringstep)
    {
      case RingStep::Find:
      res = "find";
      break;

      case RingStep::Entering:
      res = "enter";
      break;

      case RingStep::Inside:
      res = "inside";
      break;

      case RingStep::Exiting:
      res = "exiting";
      break;

      case RingStep::Finish:
      res = "finish";
      break;

      default:
      res = "none";
      break;
    }
    return res;
  }
/************************************************
函数名：tell_ring_type
功  能：得到环岛类型
参  数：void
返回值：void
************************************************/
  string tell_ring_type(void)
  {
    string res;
    switch (ringtype)
    {
      case RingType::Left:
      res = "Left Ring";
      break;

      case RingType::Right:
      res = "Right Ring";
      break;

      default:
      res = "Right None";
      break;
    }
    return res;
  }
/************************************************
函数名：ring_recognise
功  能：根据搜线情况判断环岛状态及类型
参  数：TrackRecognition *tracker
返回值：void
************************************************/
  bool ring_recognise(Track *track)
{
    //1找环
    if(ringstep == RingStep::None && ringtype == RingType::No)   //开始没识别到圆环，默认为None
    {
          if((track-> right_lossline > 0) && track ->is_straight0)
          //找到圆环的判断条件（右环）
          {
            if(!track ->Lpt0_found && track ->Lpt1_found) //检测到右下点
            {
            ringtype = RingType::Right;
            ringstep = RingStep::Find;
            print("start find right ring");
            }
            else if(track-> right_lossline > 60 && track -> lefts[track -> lefts.size()-1].x <= track ->img_col/2+20)
            //1.右丢线且有一定丢线数量 2.左边线最后一个点不在右边的1/2区域内
            {
            ringtype = RingType::Right;
            ringstep = RingStep::Find;
            print("start find right ring");
            }
          }
          else if((track ->left_lossline > 0) && track ->is_straight1)
          //找到圆环的判断条件（左环）
          {
            if(track ->Lpt0_found && !track ->Lpt1_found) //检测到左下点
            {
              ringtype = RingType::Left;
              ringstep = RingStep::Find;
              print("start find left ring");
            }
            else  if(track-> left_lossline > 60 && track -> rights[track -> rights.size()-1].x >= track ->img_col/2-20)
            //1.左丢线且有一定丢线数量 2.右边线最后一个点不在左边的1/2区域内
            {
              ringtype = RingType::Left;
              ringstep = RingStep::Find;
              print("start find left ring");
            }
          }
          //找到圆环的判断条件（没找到圆环）
    }
    //2找进环
    else if(ringstep==RingStep::Find )
    {
      if(ringtype==RingType::Left)
      {
        if(ringtype==RingType::Left)
        {
          if(!sideLnum_Enough && track -> lefts.size()>150 && track -> lefts.size() < 300 && LastLsize <= track -> save_boundary_point +20){
              sideLnum_Enough = true;
          }
          if(LastL0 <= track -> left_side + 2 && track-> lefts[0].x > track -> left_side + 2 && sideLnum_Enough)
          {
              ringstep = RingStep::Entering;
              sideLnum_Enough = false;
              print("start entering");
          }
        }
      }
      else if(ringtype==RingType::Right)
      {
        if(!sideRnum_Enough && track -> rights.size()>150 && track -> rights.size() < 300 && LastRsize <= track -> save_boundary_point +20){
            sideRnum_Enough = true;
        }
        if(LastR0 <= track -> right_side - 2 && track-> rights[0].x < track -> right_side - 2 && sideRnum_Enough)
        {
            ringstep = RingStep::Entering;
            //环岛状态二 入环
            sideRnum_Enough = false;
            print("start entering");
        }
      }
    }
    //3找环内
    else if(ringstep==RingStep::Entering)
    {
        if(ringtype==RingType::Left)
        {
            if(flagR && !track -> right_lose_complete)
            {
                ringstep=RingStep::Inside;
                print("start inside");
            }
        }
        else if(ringtype==RingType::Right)
        {
            if(flagL && !track -> left_lose_complete)
            {
                ringstep=RingStep::Inside;
                print("start inside");
            }
        }
    }
    //4找出环
    else if(ringstep == RingStep::Inside)
    {
        if(ringtype==RingType::Left)
        {
            if(track -> Lpt1_found&&track->rights[track->rights.size()-1].x>160){//存在横向突变 或检测到右下点
                L4num ++;
            }
            if(L4num >= 3){
                ringstep=RingStep::Exiting;
                //环岛状态四 出环
                print("start exiting");
            }
        }
        else if(ringtype==RingType::Right)
        {
            if(track -> Lpt0_found&&track->lefts[track->lefts.size()-1].x<160)
            {//存在横向突变
                R4num ++;
            }
            if(R4num >= 3){
                ringstep=RingStep::Exiting;
                //环岛状态四 出环
                print("start exiting");
            }
        }
    }
    //5找圆环结束
     else if(ringstep == RingStep::Exiting)
    {
      if(ringtype == RingType::Left)
      {
        if(track->right_lose_complete)
        {
          ring_exit_lose = true;
        }
        if(ring_exit_lose == true && track -> rights.size()>150)
        {//右侧全丢 然后右侧线又变多
            ring_exit_lose = false;
            ringstep =RingStep::Finish;
            //环岛状态五 强制出环
            print("start finish");
        }
      }
      else if(ringtype == RingType::Right)
      {
       //右环找圆环结束
       if(track->left_lose_complete)
       {
           ring_exit_lose = true;
       }
        if(ring_exit_lose == true && track -> lefts.size()>150)
        {//左侧全丢 然后左边线又变多
            ring_exit_lose = false;
            ringstep =RingStep::Finish;
            //环岛状态五 强制出环
            print("start finish");
        }
      }
    }
    //6找正常巡线
    else if(ringstep == RingStep::Finish)
    {
      if(ringtype == RingType::Left)
      {
        if(flagL){
          ring_none_start = true;
        }
        //左环找正常巡线
        if(ring_none_start && track-> lefts[0].x > track -> left_side + 2)
        {
            ring_none_start = false;
            L4num = 0;
            LastL0 = 0;
            sideRflag = false;
            ringstep = RingStep::None;
            ringtype = RingType::No;//退出环岛状态 初始化环岛参数
            print("ring none");
        }
      }
      else if(ringtype == RingType::Right)
      {
        // cout<<track->is_straight1<<endl;
       //右环找正常巡线
        if(flagR){
          ring_none_start = true;
        }
        if(ring_none_start && track-> rights[0].x < track -> right_side - 2)
        {
            ring_none_start = false;
            R4num = 0;
            LastR0 = 0;
            sideLflag = false;
            ringstep = RingStep::None;
            ringtype = RingType::No;//退出环岛状态 初始化环岛参数
            print("ring none");
        }
      }
    }
    LastL0 = track -> lefts[0].x;
    LastR0 = track -> rights[0].x;
    LastLsize = track -> lefts.size();
    LastRsize = track -> rights.size();
    LastLeftbottomlost = track -> Right_LostLine_Bottom.y;
    LastRightbottomlost = track -> Left_LostLine_Bottom.y;
    flagR = track -> right_lose_complete;//记录当前右丢线标志
    flagL = track -> left_lose_complete;//记录当前左丢线标志
    if(ringstep)
    {
      return true;
    }
      return false;

}
/************************************************
函数名：ring_deal
功  能：对不同环岛状态进行相应处理
参  数：TrackRecognition *tracker
返回值：void
************************************************/
  void ring_deal(Track *track)
  {
    track -> use_left_for_center = false;
    track ->use_right_for_center = false;
    if(ringtype == RingType::Left){
        switch (ringstep)
        {
        case RingStep::Find :
            track ->use_right_for_center = true;
            break;

        case RingStep::Entering :
            track -> use_left_for_center = true;
            break;

        case RingStep::Inside :
            track ->use_right_for_center = true;
            break;

        case RingStep::Exiting :
            track -> use_left_for_center = true;
            break;

        case RingStep::Finish :
            track ->use_right_for_center = true;
            break;

        default :
            ringstep =  RingStep::None;
            break;
        }
    }
    else if(ringtype == RingType::Right){
        switch (ringstep)
        {
        case RingStep::Find :
            track -> use_left_for_center = true;
            break;

        case RingStep::Entering :
            track ->use_right_for_center = true;
            break;

        case RingStep::Inside :
            track -> use_left_for_center = true;
            break;

        case RingStep::Exiting :
            track ->use_right_for_center = true;
            break;

        case RingStep::Finish :
            track -> use_left_for_center = true;
            break;

        default :
            ringstep =  RingStep::None;
            break;
        }
    }
  }
};
